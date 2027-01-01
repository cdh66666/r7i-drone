"""
R7i-JEPA v2 Sim-to-Real 域适配微调脚本（RTX 4060）
目标：消除仿真渲染图与真实 OV2640 机载前摄图（低码率 JPEG、偏色、运动模糊、真实房间纹理）之间的域鸿沟：
1. 仿真数据增强：叠加真实 OV2640 统计色彩偏移 + 低质 JPEG 压缩伪影 + 高斯模糊 + 对比度抖动
2. 真实图自监督 JEPA 一致性：对真实前摄/室内图施加可控缩放（模拟前进/后退）与水平平移（模拟偏航转向），
   联合训练 Context Encoder + Predictor 在真实图像上的潜空间预测一致性！
3. 输出域适配后的实机权重：jepa/checkpoints/r7i_jepa_v2_real.pt
"""
import glob
import os
import time

import cv2
import numpy as np
import torch
import torch.nn.functional as F
from torch.utils.data import DataLoader, TensorDataset

from model import R7iJEPA, vicreg_variance_cov_loss
from sim_env import IndoorDroneSim

V1_CKPT = r"D:\AI_Workspace\apps\r7i-hover\jepa\checkpoints\r7i_jepa_v1.pt"
V2_CKPT = r"D:\AI_Workspace\apps\r7i-hover\jepa\checkpoints\r7i_jepa_v2_real.pt"
SCRATCH_DIR = r"C:\Users\admin\.gemini\antigravity\brain\0d5b5518-3612-47d1-aded-d76e2ddbad03\scratch"


def load_real_images():
    """加载所有可用的真实机载前摄与室内画面"""
    paths = sorted(glob.glob(os.path.join(SCRATCH_DIR, "cam_*.jpg")))
    imgs = []
    for p in paths:
        bgr = cv2.imread(p)
        if bgr is not None:
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            imgs.append(rgb)
    print(f"[REAL] Loaded {len(imgs)} real indoor/onboard frames for Sim-to-Real adaptation", flush=True)
    return imgs


def augment_ov2640(img_rgb_01, rng):
    """给 64x64 仿真图注入真实 OV2640 摄像头特征（低码率 JPEG 伪影 + 白平衡偏色 + 轻微运动模糊）"""
    x = img_rgb_01.copy()
    # 随机白平衡与对比度
    wb = rng.uniform(0.82, 1.18, size=(1, 1, 3)).astype(np.float32)
    contrast = float(rng.uniform(0.75, 1.25))
    bright = float(rng.uniform(-0.08, 0.08))
    x = np.clip((x - 0.5) * contrast + 0.5, 0.0, 1.0)
    x = np.clip(x * wb + bright, 0.0, 1.0)

    # 随机运动模糊（模拟飞行抖动）
    if rng.random() < 0.45:
        x = cv2.GaussianBlur(x, (3, 3), sigmaX=float(rng.uniform(0.4, 1.0)))

    # 模拟 OV2640 低码率 JPEG 压缩块伪影
    if rng.random() < 0.65:
        u8 = (np.clip(x, 0.0, 1.0) * 255).astype(np.uint8)
        q = int(rng.integers(22, 60))
        ok, enc = cv2.imencode(".jpg", u8, [int(cv2.IMWRITE_JPEG_QUALITY), q])
        if ok:
            dec = cv2.imdecode(enc, cv2.IMREAD_COLOR)
            if dec is not None:
                x = dec.astype(np.float32) / 255.0
    return x


def sample_real_self_sup_batch(real_imgs, batch_size, rng):
    """
    在真实室内/前摄图像上构造自监督 JEPA 视觉-动作对：
    - 水平平移窗口 -> 模拟偏航旋转 dyaw
    - 中心放大/缩小窗口 -> 模拟前进/后退 df
    """
    it = np.zeros((batch_size, 3, 64, 64), dtype=np.float32)
    inx = np.zeros((batch_size, 3, 64, 64), dtype=np.float32)
    act = np.zeros((batch_size, 3), dtype=np.float32)

    for i in range(batch_size):
        src = real_imgs[int(rng.integers(0, len(real_imgs)))]
        H, W = src.shape[:2]
        # 随机裁一个基础视野窗
        win = int(min(H, W) * float(rng.uniform(0.55, 0.85)))
        cx = int(rng.integers(win // 2 + 4, max(win // 2 + 5, W - win // 2 - 4)))
        cy = int(rng.integers(win // 2 + 4, max(win // 2 + 5, H - win // 2 - 4)))

        # 模拟小动作：前进缩放 + 偏航平移
        df_norm = float(rng.uniform(-0.3, 0.8))
        dyaw_norm = float(rng.uniform(-0.8, 0.8))
        win2 = max(32, min(min(H, W) - 4, int(win * (1.0 - 0.14 * df_norm))))
        cx2 = int(np.clip(cx + int(dyaw_norm * win * 0.18), win2 // 2 + 1, W - win2 // 2 - 1))
        cy2 = int(np.clip(cy + int(rng.integers(-3, 4)), win2 // 2 + 1, H - win2 // 2 - 1))

        c1 = cv2.resize(src[cy - win // 2 : cy + win // 2, cx - win // 2 : cx + win // 2], (64, 64)).astype(np.float32) / 255.0
        c2 = cv2.resize(src[cy2 - win2 // 2 : cy2 + win2 // 2, cx2 - win2 // 2 : cx2 + win2 // 2], (64, 64)).astype(np.float32) / 255.0
        it[i] = np.transpose(c1, (2, 0, 1))
        inx[i] = np.transpose(c2, (2, 0, 1))
        act[i] = [df_norm, 0.0, dyaw_norm]
    return torch.from_numpy(it), torch.from_numpy(act), torch.from_numpy(inx)


def main():
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    rng = np.random.default_rng(2027)
    real_imgs = load_real_images()

    # 采集 12,000 条带 OV2640 域随机化增强的仿真转移样本
    t0 = time.time()
    sim = IndoorDroneSim(img_size=64, seed=777)
    N = 12000
    imgs_t = np.zeros((N, 3, 64, 64), dtype=np.float32)
    imgs_n = np.zeros((N, 3, 64, 64), dtype=np.float32)
    actions = np.zeros((N, 3), dtype=np.float32)
    colls = np.zeros((N,), dtype=np.float32)
    clr_cur = np.zeros((N, 3), dtype=np.float32)
    clr_nxt = np.zeros((N, 3), dtype=np.float32)

    idx = 0
    for ep in range(150):
        obs = sim.reset()
        c_cur = sim.get_clearances()
        obs_aug = augment_ov2640(obs, rng)
        for _ in range(80):
            df = float(rng.uniform(-0.08, 0.25))
            dr = float(rng.uniform(-0.18, 0.18))
            dyaw = float(rng.uniform(-0.65, 0.65))
            nxt, coll, c_nxt = sim.step(df, dr, dyaw)
            nxt_aug = augment_ov2640(nxt, rng)
            imgs_t[idx] = np.transpose(obs_aug, (2, 0, 1))
            imgs_n[idx] = np.transpose(nxt_aug, (2, 0, 1))
            actions[idx] = [df / 0.25, dr / 0.25, dyaw / 0.75]
            colls[idx] = 1.0 if coll else 0.0
            clr_cur[idx] = c_cur
            clr_nxt[idx] = c_nxt
            idx += 1
            obs_aug = nxt_aug
            c_cur = c_nxt

    print(f"[DATA] Generated {N} OV2640-domain-augmented transitions in {time.time()-t0:.1f}s", flush=True)

    ds = TensorDataset(
        torch.from_numpy(imgs_t),
        torch.from_numpy(actions),
        torch.from_numpy(imgs_n),
        torch.from_numpy(colls),
        torch.from_numpy(clr_cur),
        torch.from_numpy(clr_nxt),
    )
    loader = DataLoader(ds, batch_size=256, shuffle=True, drop_last=True, pin_memory=True)

    model = R7iJEPA(latent_dim=128, action_dim=3).to(device)
    if os.path.exists(V1_CKPT):
        ckpt = torch.load(V1_CKPT, map_location=device, weights_only=True)
        model.load_state_dict(ckpt["model"])
        print(f"[INIT] Loaded v1 weights from {V1_CKPT}", flush=True)

    opt = torch.optim.AdamW(model.parameters(), lr=4e-4, weight_decay=1e-4)
    epochs = 12
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=epochs, eta_min=3e-5)

    t_tr = time.time()
    for ep in range(1, epochs + 1):
        model.train()
        tot_sim = tot_real = tot_acc = tot_mae = 0.0
        nb = 0
        for it, act, inx, col, cc, cn in loader:
            it, act, inx = it.to(device, non_blocking=True), act.to(device, non_blocking=True), inx.to(device, non_blocking=True)
            col, cc, cn = col.to(device, non_blocking=True), cc.to(device, non_blocking=True), cn.to(device, non_blocking=True)

            # 1. OV2640 增强仿真域损失
            z_t, z_pred, z_tgt, c_logit, clr_n, clr_c = model(it, act, inx)
            l_jepa = F.smooth_l1_loss(z_pred, z_tgt) + (1.0 - F.cosine_similarity(z_pred, z_tgt, dim=-1).mean())
            l_reg = 0.10 * vicreg_variance_cov_loss(z_t)
            l_coll = F.binary_cross_entropy_with_logits(c_logit, col)
            l_clr = F.mse_loss(clr_n, cn) + F.mse_loss(clr_c, cc)

            # 2. 真实机载/室内图像自监督 JEPA 运动一致性损失
            l_real = torch.tensor(0.0, device=device)
            if real_imgs:
                rit, ract, rinx = sample_real_self_sup_batch(real_imgs, 64, rng)
                rit, ract, rinx = rit.to(device), ract.to(device), rinx.to(device)
                rz_t, rz_pred, rz_tgt, _, _, _ = model(rit, ract, rinx)
                l_real = F.smooth_l1_loss(rz_pred, rz_tgt) + 0.5 * (1.0 - F.cosine_similarity(rz_pred, rz_tgt, dim=-1).mean()) + 0.05 * vicreg_variance_cov_loss(rz_t)

            loss = l_jepa + l_reg + 0.8 * l_coll + 1.6 * l_clr + 0.45 * l_real
            opt.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 2.0)
            opt.step()
            model.update_target_ema(momentum=0.992)

            tot_sim += l_jepa.item()
            tot_real += l_real.item()
            tot_acc += ((torch.sigmoid(c_logit) > 0.5).float() == col).float().mean().item()
            tot_mae += torch.abs(clr_c - cc).mean().item() * 2.0
            nb += 1
        sched.step()
        if ep in (1, 4, 8, 12):
            print(
                f"  Epoch {ep:2d}/{epochs} ({time.time()-t_tr:4.1f}s) | "
                f"sim_jepa={tot_sim/nb:.4f} | real_jepa={tot_real/nb:.4f} | "
                f"coll_acc={tot_acc/nb*100:.1f}% | clear_mae={tot_mae/nb*100:.1f}cm",
                flush=True,
            )

    torch.save({"model": model.state_dict(), "version": "v2_real_domain"}, V2_CKPT)
    print(f"[SAVED] Domain-adapted R7i-JEPA v2 -> {V2_CKPT}", flush=True)

    # 在真实机载前摄帧上做一次推理速度与净空实测
    model.eval()
    test_p = os.path.join(SCRATCH_DIR, "cam_v29_air.jpg")
    if os.path.exists(test_p):
        bgr = cv2.imread(test_p)
        rgb = cv2.cvtColor(cv2.resize(bgr, (64, 64)), cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
        x = torch.from_numpy(np.transpose(rgb, (2, 0, 1))[None]).to(device)
        t_s = time.perf_counter()
        with torch.no_grad():
            z = model.encode(x)
            clr = torch.sigmoid(model.cur_clear_head(z))[0].cpu().numpy() * 2.0
        ms = (time.perf_counter() - t_s) * 1000.0
        print(f"[REAL_CAM_TEST] cam_v29_air.jpg -> L={clr[0]:.2f}m, C={clr[1]:.2f}m, R={clr[2]:.2f}m in {ms:.2f}ms", flush=True)


if __name__ == "__main__":
    main()
