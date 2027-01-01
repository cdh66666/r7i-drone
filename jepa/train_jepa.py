"""
R7i-JEPA 世界模型 GPU 端到端训练与全图探索闭环评估脚本
在 RTX 4060 上：
1. 采集 24,000 条多房间/多障碍物/随机光照的视觉-动作转移样本 (I_t, a_t, I_{t+1}, coll, clr_cur, clr_next)
2. 联合优化：
   - JEPA 潜空间预测损失 SmoothL1(z_pred, stopgrad(z_target)) + Cosine 损失
   - VICReg 方差-协方差抗坍塌正则
   - 动作碰撞风险预测 BCE + 左右中安全净空 MSE
3. 保存最优权重至 jepa/checkpoints/r7i_jepa_v1.pt
4. 运行 5 局未见过的随机多房间迷宫闭环探索测试（统计房间覆盖率、零碰撞率、单帧推理延迟）
"""
import math
import os
import time

import numpy as np
import torch
import torch.nn.functional as F
from torch.utils.data import DataLoader, TensorDataset

from model import R7iJEPA, vicreg_variance_cov_loss
from sim_env import IndoorDroneSim

CKPT_DIR = r"D:\AI_Workspace\apps\r7i-hover\jepa\checkpoints"
CKPT_PATH = os.path.join(CKPT_DIR, "r7i_jepa_v1.pt")


def collect_dataset(n_episodes=300, steps_per_ep=80, seed=42):
    """快速采集 24,000 条多样化室内飞行转移样本"""
    t0 = time.time()
    sim = IndoorDroneSim(img_size=64, seed=seed)
    N = n_episodes * steps_per_ep
    imgs_t = np.zeros((N, 3, 64, 64), dtype=np.float32)
    imgs_n = np.zeros((N, 3, 64, 64), dtype=np.float32)
    actions = np.zeros((N, 3), dtype=np.float32)
    colls = np.zeros((N,), dtype=np.float32)
    clr_cur = np.zeros((N, 3), dtype=np.float32)
    clr_nxt = np.zeros((N, 3), dtype=np.float32)

    idx = 0
    coll_cnt = 0
    for ep in range(n_episodes):
        obs = sim.reset()
        c_cur = sim.get_clearances()
        for st in range(steps_per_ep):
            # 采样多样化机体系动作：前进/后退/侧移/偏航（覆盖正常飞行与边界碰撞）
            mode = sim.rng.random()
            if mode < 0.45:
                df = float(sim.rng.uniform(0.08, 0.28))
                dr = float(sim.rng.uniform(-0.10, 0.10))
                dyaw = float(sim.rng.uniform(-0.45, 0.45))
            elif mode < 0.75:
                df = float(sim.rng.uniform(-0.12, 0.20))
                dr = float(sim.rng.uniform(-0.22, 0.22))
                dyaw = float(sim.rng.uniform(-0.65, 0.65))
            else:
                # 原地旋转扫描
                df = 0.0
                dr = 0.0
                dyaw = float(sim.rng.choice([-1.0, 1.0]) * sim.rng.uniform(0.35, 0.75))

            nxt, coll, c_nxt = sim.step(df, dr, dyaw)
            imgs_t[idx] = np.transpose(obs, (2, 0, 1))
            imgs_n[idx] = np.transpose(nxt, (2, 0, 1))
            # 归一化动作量级到约 [-1, 1]
            actions[idx] = [df / 0.25, dr / 0.25, dyaw / 0.75]
            colls[idx] = 1.0 if coll else 0.0
            clr_cur[idx] = c_cur
            clr_nxt[idx] = c_nxt
            if coll:
                coll_cnt += 1
            idx += 1
            obs = nxt
            c_cur = c_nxt

    print(
        f"[DATA] Collected {N} transitions ({n_episodes} rooms) in {time.time()-t0:.1f}s | "
        f"collision_ratio={coll_cnt/N*100:.1f}%",
        flush=True,
    )
    return imgs_t, actions, imgs_n, colls, clr_cur, clr_nxt


def evaluate_exploration(model, device, n_rooms=5, max_steps=180):
    """在全新的随机多房间里用 JEPA 潜空间 MPC + 探索记忆做闭环自主探索测试"""
    model.eval()
    # 9 条候选探索动作（归一化前：df(m), dr(m), dyaw(rad)）
    cand_raw = np.array([
        [ 0.22,  0.00,  0.00],  # 直线前进
        [ 0.20,  0.00,  0.28],  # 左前弧线
        [ 0.20,  0.00, -0.28],  # 右前弧线
        [ 0.14,  0.14,  0.18],  # 左斜前
        [ 0.14, -0.14, -0.18],  # 右斜前
        [ 0.00,  0.16,  0.00],  # 纯左移
        [ 0.00, -0.16,  0.00],  # 纯右移
        [ 0.00,  0.00,  0.55],  # 原地左转扫描
        [ 0.00,  0.00, -0.55],  # 原地右转扫描
    ], dtype=np.float32)
    cand_norm = np.stack([cand_raw[:, 0] / 0.25, cand_raw[:, 1] / 0.25, cand_raw[:, 2] / 0.75], axis=-1)
    # 构造 2 步重复想象序列 (K=9, H=2, 3)
    act_seqs = torch.from_numpy(np.repeat(cand_norm[:, None, :], 2, axis=1)).to(device)

    covs, colls, infer_ms = [], [], []
    for r in range(n_rooms):
        sim = IndoorDroneSim(img_size=64, seed=1000 + r)
        obs = sim.reset()
        visited = np.zeros_like(sim.grid, dtype=np.bool_)
        z_mem = []
        ep_coll = 0
        free_cells = int(np.sum(sim.grid == 0))

        for step in range(max_steps):
            # 标记当前周边 0.45m 半径为已探索
            gx, gy = int(sim.x / sim.grid_res), int(sim.y / sim.grid_res)
            y0, y1 = max(0, gy - 4), min(sim.map_h, gy + 5)
            x0, x1 = max(0, gx - 4), min(sim.map_w, gx + 5)
            visited[y0:y1, x0:x1] = True

            t_s = time.perf_counter()
            img_t = torch.from_numpy(np.transpose(obs, (2, 0, 1))[None]).to(device)
            with torch.no_grad():
                z0 = model.encode(img_t)
                z_fin, max_c, min_clr = model.imagine_rollout(z0, act_seqs)
            infer_ms.append((time.perf_counter() - t_s) * 1000.0)

            max_c_np = max_c.cpu().numpy()
            min_clr_np = min_clr.cpu().numpy()
            z_fin_np = F.normalize(z_fin, dim=-1).cpu().numpy()
            z0_norm = F.normalize(z0, dim=-1).cpu().numpy()[0]
            if len(z_mem) < 120:
                z_mem.append(z0_norm)
            else:
                z_mem[step % 120] = z0_norm
            mem_mat = np.stack(z_mem, axis=0)

            # 综合评分：避障安全 + 未知前沿探索增益 + JEPA 潜空间视觉新奇度
            best_i = 7
            best_score = -1e9
            for i in range(len(cand_raw)):
                df, dr, dyaw = cand_raw[i]
                # 预测 2 步后落点
                c, sn = math.cos(sim.yaw), math.sin(sim.yaw)
                nx = sim.x + (c * df - sn * dr) * 2.0
                ny = sim.y + (sn * df + c * dr) * 2.0
                ngx = int(np.clip(nx / sim.grid_res, 0, sim.map_w - 1))
                ngy = int(np.clip(ny / sim.grid_res, 0, sim.map_h - 1))
                # 前沿未探索奖励（检查落点周边 0.5m 内未访问格比例）
                fy0, fy1 = max(0, ngy - 5), min(sim.map_h, ngy + 6)
                fx0, fx1 = max(0, ngx - 5), min(sim.map_w, ngx + 6)
                unvisited_frac = float(np.mean(~visited[fy0:fy1, fx0:fx1]))

                # 潜空间视觉新奇度（1 - 与历史记忆库最大余弦相似度）
                max_sim = float(np.max(mem_mat @ z_fin_np[i]))
                novelty = 1.0 - max_sim

                # 强避障惩罚：JEPA 预测碰撞概率高则重罚
                safety_pen = -8.0 * max_c_np[i] - (2.5 if max_c_np[i] > 0.28 else 0.0)
                move_bonus = 0.35 if df > 0.05 else 0.0
                score = 2.2 * unvisited_frac + 0.9 * novelty + 0.7 * min_clr_np[i] + move_bonus + safety_pen
                if score > best_score:
                    best_score = score
                    best_i = i

            df, dr, dyaw = cand_raw[best_i]
            obs, coll, _ = sim.step(float(df), float(dr), float(dyaw))
            if coll:
                ep_coll += 1

        explored = int(np.sum(visited & (sim.grid == 0)))
        cov = explored / max(1, free_cells) * 100.0
        covs.append(cov)
        colls.append(ep_coll)
    print(
        f"[EVAL {n_rooms} unseen rooms x {max_steps} steps] "
        f"mean_coverage={np.mean(covs):.1f}% (max {np.max(covs):.1f}%) | "
        f"mean_collisions={np.mean(colls):.1f} | avg_infer={np.mean(infer_ms):.2f}ms/step",
        flush=True,
    )


def main():
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"[TRAIN] Starting R7i-JEPA training on {device}", flush=True)
    os.makedirs(CKPT_DIR, exist_ok=True)

    imgs_t, actions, imgs_n, colls, clr_cur, clr_nxt = collect_dataset(n_episodes=300, steps_per_ep=80, seed=42)
    N = len(imgs_t)
    split = int(N * 0.92)

    train_ds = TensorDataset(
        torch.from_numpy(imgs_t[:split]),
        torch.from_numpy(actions[:split]),
        torch.from_numpy(imgs_n[:split]),
        torch.from_numpy(colls[:split]),
        torch.from_numpy(clr_cur[:split]),
        torch.from_numpy(clr_nxt[:split]),
    )
    val_ds = TensorDataset(
        torch.from_numpy(imgs_t[split:]),
        torch.from_numpy(actions[split:]),
        torch.from_numpy(imgs_n[split:]),
        torch.from_numpy(colls[split:]),
        torch.from_numpy(clr_cur[split:]),
        torch.from_numpy(clr_nxt[split:]),
    )
    train_loader = DataLoader(train_ds, batch_size=256, shuffle=True, drop_last=True, pin_memory=True)
    val_loader = DataLoader(val_ds, batch_size=256, shuffle=False, pin_memory=True)

    model = R7iJEPA(latent_dim=128, action_dim=3).to(device)
    n_params = sum(p.numel() for p in model.parameters() if p.requires_grad)
    print(f"[MODEL] R7iJEPA trainable params: {n_params/1e6:.2f}M", flush=True)

    opt = torch.optim.AdamW(model.parameters(), lr=1.5e-3, weight_decay=1e-4)
    epochs = 22
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=epochs, eta_min=5e-5)

    best_val = 1e9
    t_start = time.time()
    for ep in range(1, epochs + 1):
        model.train()
        tr_jepa = tr_coll = tr_clr = 0.0
        n_b = 0
        for it, act, inx, col, cc, cn in train_loader:
            it = it.to(device, non_blocking=True)
            act = act.to(device, non_blocking=True)
            inx = inx.to(device, non_blocking=True)
            col = col.to(device, non_blocking=True)
            cc = cc.to(device, non_blocking=True)
            cn = cn.to(device, non_blocking=True)

            z_t, z_pred, z_tgt, c_logit, clr_n, clr_c = model(it, act, inx)
            # 1. JEPA 潜空间预测损失 (SmoothL1 + Cosine)
            loss_jepa = F.smooth_l1_loss(z_pred, z_tgt) + (1.0 - F.cosine_similarity(z_pred, z_tgt, dim=-1).mean())
            # 2. VICReg 抗坍塌
            loss_reg = 0.12 * vicreg_variance_cov_loss(z_t)
            # 3. 物理避障与净空头
            loss_coll = F.binary_cross_entropy_with_logits(c_logit, col)
            loss_clr = F.mse_loss(clr_n, cn) + F.mse_loss(clr_c, cc)

            loss = loss_jepa + loss_reg + 0.8 * loss_coll + 1.5 * loss_clr
            opt.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 2.0)
            opt.step()
            model.update_target_ema(momentum=0.992)

            tr_jepa += loss_jepa.item()
            tr_coll += loss_coll.item()
            tr_clr += loss_clr.item()
            n_b += 1
        sched.step()

        # 验证集评估
        model.eval()
        val_jepa = val_acc = val_clr_mae = 0.0
        vn = 0
        with torch.no_grad():
            for it, act, inx, col, cc, cn in val_loader:
                it, act, inx, col, cc, cn = it.to(device), act.to(device), inx.to(device), col.to(device), cc.to(device), cn.to(device)
                _, z_pred, z_tgt, c_logit, clr_n, clr_c = model(it, act, inx)
                vj = F.smooth_l1_loss(z_pred, z_tgt).item()
                pred_c = (torch.sigmoid(c_logit) > 0.5).float()
                acc = (pred_c == col).float().mean().item()
                mae = torch.abs(clr_c - cc).mean().item() * 2.0  # 米
                val_jepa += vj
                val_acc += acc
                val_clr_mae += mae
                vn += 1
        val_jepa /= vn
        val_acc /= vn
        val_clr_mae /= vn

        if val_jepa < best_val:
            best_val = val_jepa
            torch.save({"model": model.state_dict(), "epoch": ep, "val_jepa": val_jepa, "val_coll_acc": val_acc}, CKPT_PATH)

        if ep in (1, 5, 10, 15, 22):
            print(
                f"  Epoch {ep:2d}/{epochs} ({time.time()-t_start:4.1f}s) | "
                f"train_jepa={tr_jepa/n_b:.4f} | val_jepa={val_jepa:.4f} | "
                f"coll_acc={val_acc*100:.1f}% | clear_mae={val_clr_mae*100:.1f}cm",
                flush=True,
            )

    print(f"[SAVED] Best R7i-JEPA checkpoint -> {CKPT_PATH}", flush=True)
    ckpt = torch.load(CKPT_PATH, map_location=device, weights_only=True)
    model.load_state_dict(ckpt["model"])
    evaluate_exploration(model, device, n_rooms=5, max_steps=180)


if __name__ == "__main__":
    main()
