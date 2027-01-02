"""在公司仿真轨迹和训练段光流、视窗动作上微调世界模型。盲测帧永不进入本程序。"""
import hashlib
import json
from pathlib import Path
import time

import numpy as np
import torch
from torch.nn import functional as F

from model import R7iJEPA, vicreg_variance_cov_loss
from office_frames import DATA

CKPT = Path(__file__).resolve().parent / "checkpoints"
V2 = CKPT / "r7i_jepa_v2_real.pt"
V3 = CKPT / "r7i_jepa_v3_office.pt"
BATCH, EPOCHS, SEED = 192, 14, 70103


def load(names, device):
    packs = [np.load(DATA / ("world_" + n + ".npz")) for n in names]
    tensors = tuple(torch.from_numpy(np.concatenate([p[k] for p in packs])).to(device)
                    for k in ("x", "y", "targets"))
    for p in packs:
        p.close()
    return tensors


def batch(ds, idx, train):
    x, y, t = (v[idx] for v in ds)
    if train:
        mirror = torch.rand(len(t), device=x.device) < .5
        # 镜像必须同时改变前后观测、侧移、偏航及两组扇区顺序。
        x, y = (torch.where(mirror[:, None, None, None], a.flip(2), a) for a in (x, y))
        mirrored = t[:, [0, 1, 2, 3, 6, 5, 4, 9, 8, 7]]
        mirrored[:, 1:3] *= -1
        t = torch.where(mirror[:, None], mirrored, t)
    x, y = (a.permute(0, 3, 1, 2).float() / 255 for a in (x, y))
    return x, t[:, :3], y, t[:, 3], t[:, 4:7], t[:, 7:10]


@torch.inference_mode()
def validate(model, ds):
    model.eval()
    totals = torch.zeros(6, device=ds[0].device)
    for i in range(0, len(ds[0]), BATCH):
        x, a, y, hit, cur, nxt = batch(ds, slice(i, i+BATCH), False)
        _, zp, zt, logit, cn, cc = model(x, a, y)
        totals += torch.stack(((cc-cur).abs().mean()*200, (cn-nxt).abs().mean()*200,
                               F.cosine_similarity(zp, zt).mean(), F.binary_cross_entropy_with_logits(logit, hit),
                               ((logit > 0) == hit.bool()).float().mean(),
                               ((logit > 0) & hit.bool()).float().mean())) * len(hit)
    m = (totals / len(ds[0])).tolist()
    m[5] /= float(ds[2][:, 3].mean())
    return dict(zip(("current_cm", "next_cm", "cosine", "bce", "accuracy", "recall"), m))


def main():
    torch.manual_seed(SEED)
    torch.set_num_threads(4)
    start = time.monotonic()
    device = "cuda" if torch.cuda.is_available() else "cpu"
    torch.set_float32_matmul_precision("high")
    train = load(["sim", "real"], device)
    val = load(["val"], device)
    model = R7iJEPA(latent_dim=128, action_dim=3)
    if V2.is_file():
        model.load_state_dict(torch.load(V2, map_location="cpu", weights_only=True)["model"])
    model = model.to(device, memory_format=torch.channels_last)
    base = validate(model, val)
    print("初始仿真验证", base, flush=True)
    opt = torch.optim.AdamW(model.parameters(), lr=3e-4, weight_decay=1e-4)
    lr = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=EPOCHS, eta_min=2e-5)
    use_bf16 = device == "cuda" and torch.cuda.is_bf16_supported()
    hist = []
    best, chosen = float("inf"), None
    for epoch in range(1, EPOCHS+1):
        model.train()
        running = torch.zeros(3, device=device)
        for idx in torch.randperm(len(train[0]), device=device).split(BATCH):
            x, a, y, hit, cur, nxt = batch(train, idx, True)
            opt.zero_grad(set_to_none=True)
            with torch.autocast("cuda", dtype=torch.bfloat16, enabled=use_bf16):
                outputs = model(x, a, y)
            z, zp, zt, logit, cn, cc = (v.float() for v in outputs)
            latent = F.smooth_l1_loss(zp, zt) + 1 - F.cosine_similarity(zp, zt).mean()
            # 实拍只能提供视觉和伪净空，物理碰撞头只接受仿真 step 的命中真值。
            valid = (hit >= 0).float()
            coll = F.binary_cross_entropy_with_logits(logit, hit.clamp_min(0), reduction="none")
            coll = (coll * valid).sum() / valid.sum().clamp_min(1)
            geo = F.smooth_l1_loss(cc, cur, beta=.15) + F.smooth_l1_loss(cn, nxt, beta=.15)
            loss = latent + .07*vicreg_variance_cov_loss(z) + .65*coll + 1.8*geo
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 2.)
            opt.step()
            model.update_target_ema(.992)
            running += torch.stack([loss, latent, geo]).detach() * len(idx)
        lr.step()
        metrics = validate(model, val)
        metrics.update(epoch=epoch, train=(running/len(train[0])).tolist())
        hist.append(metrics)
        score = (metrics["current_cm"] + metrics["next_cm"])/200 + metrics["bce"] + 1-metrics["cosine"]
        if score < best:
            best, chosen = score, epoch
            # 不在训练过程中切换探索器的默认权重，完成选择后再发布。
            winner = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}
        print(epoch, {k: round(v, 5) for k, v in metrics.items() if k != "train"},
              round(time.monotonic()-start, 1), flush=True)
    if chosen is None or not np.isfinite(best):
        raise ArithmeticError("训练未产生有效检查点")
    CKPT.mkdir(exist_ok=True)
    tmp = DATA / "world_selected.pt"
    torch.save(dict(model=winner, version="v3_office", epoch=chosen, action_scale=[.25, .25, .75]), tmp)
    tmp.replace(V3)
    report = dict(device=device, bf16=use_bf16, seed=SEED, epochs=EPOCHS, batch=BATCH, n=len(train[0]),
                  val_n=len(val[0]), init=V2.name if V2.exists() else None, before=base, history=hist,
                  selected=chosen, seconds=time.monotonic()-start, sha256=hashlib.sha256(V3.read_bytes()).hexdigest())
    (DATA / "world_metrics.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print("选中轮次", chosen, report["sha256"])


if __name__ == "__main__":
    main()
