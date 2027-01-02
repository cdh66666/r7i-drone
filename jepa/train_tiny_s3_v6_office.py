"""离线训练、冻结和验收 TinyJEPA-S3 v6。训练入口仅打开训练文件。"""

import argparse
import hashlib
import json
import time

import cv2
import numpy as np
import torch
from torch import nn
from torch.nn import functional as F
from torch.nn.utils import parametrize

if __package__:
    from .office_tiny_data import DATA, HERE, SEEN, UNSEEN, EXAMS, simulate, shrink
    from .office_tiny_export import export, verify_msvc, LAYERS, quantized
    from .office_tiny_reference import ordered_reference
else:
    from office_tiny_data import DATA, HERE, SEEN, UNSEEN, EXAMS, simulate, shrink
    from office_tiny_export import export, verify_msvc, LAYERS, quantized
    from office_tiny_reference import ordered_reference
from train_tiny_s3_v5_zeroshot import TinyJEPAS3V5

V5 = HERE / "checkpoints" / "tiny_jepa_s3_v5_zeroshot.pt"
V6 = V5.with_name("tiny_jepa_s3_v6_office.pt")
HEADER = V6.with_suffix(".h")
FREEZE = DATA / "tiny_frozen.json"
SEED = 70102
EPOCHS = 32
BATCH = 384
REPEATS = 10


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def load_model(path):
    ckpt = torch.load(path, map_location="cpu", weights_only=True)
    net = TinyJEPAS3V5()
    net.load_state_dict(ckpt["model"], strict=True)
    if path == V6:
        for name in LAYERS:
            q = ckpt["int8"][name]
            ref = q.float() * ckpt["scales"][name]
            if q.dtype != torch.int8 or not torch.equal(ref, getattr(net, name).weight):
                raise ValueError(f"检查点 {name} 的整数权重不能还原状态字典")
    return net.eval()


def phone_data(part):
    with np.load(DATA / f"{part}.npz") as src:
        rgb, frame = src["rgb"], src["frame"]
        y = np.column_stack([src["clear"], src["risk"]]).astype(np.float32)
    if rgb.shape != (len(y), 144, 192, 3) or rgb.dtype != np.uint8:
        raise ValueError(f"公司帧尺寸或类型异常 {rgb.shape} {rgb.dtype}")
    if not (np.all((0 <= y) & (y <= 1)) and np.array_equal(
            y[:, 3], (y[:, 1] < 0.21) | (y[:, :3].min(axis=1) < 0.15))):
        raise ValueError("净空标签范围或风险阈值异常")
    return rgb, y, frame


def camera_batch(rgb, rng):
    """在高分辨率图像上模拟白平衡、增益、运动模糊和低码率 JPEG，再下采样。"""
    out = np.empty((len(rgb), 3, 18, 24), dtype=np.float32)
    for i, im in enumerate(rgb):
        gain = rng.uniform(0.84, 1.16) * rng.uniform(0.9, 1.1, 3)
        frame = cv2.transform(im, np.diag(gain.astype(np.float32)))
        if rng.random() < 0.4:
            k = int(rng.choice([5, 9, 13, 17]))
            frame = cv2.blur(frame, (k, 1) if rng.random() < 0.75 else (1, k))
        ok, encoded = cv2.imencode(".jpg", frame[:, :, ::-1],
                                   [cv2.IMWRITE_JPEG_QUALITY, int(rng.integers(12, 48))])
        if not ok:
            raise ValueError("JPEG 编码失败")
        out[i] = shrink(cv2.imdecode(encoded, cv2.IMREAD_COLOR)[:, :, ::-1])
    return out / 255.


def trainset():
    xs, ys, counts = [], [], {}
    for domain, repeat in (("indoor", 1), ("office", 1), ("history", 3)):
        with np.load(DATA / f"tiny_{domain}.npz") as src:
            x, y = src["x"], src["y"]
            counts[domain] = {"n": len(x), "repeat": repeat, "positive": int(y[:, 3].sum())}
            if domain == "history":
                counts[domain]["videos"] = src["videos"].tolist()
            else:
                labels = src["kinds"]
                counts[domain]["overlay"] = {name: int((labels == k).sum()) for k, name in enumerate(SEEN)}
            xs.extend([x] * repeat)
            ys.extend([y] * repeat)
    rgb, y, frames = phone_data("train")
    if not np.all(np.unique(frames, return_counts=True)[1] == 3):
        raise ValueError("每个训练时刻应有三个尺度")
    counts["phone"] = {"n": len(rgb), "repeat": REPEATS, "positive": int(y[:, 3].sum()),
                       "last_frame": int(frames.max()), "sha256": digest(DATA / "train.npz")}
    rng = np.random.default_rng(SEED)
    xs.append(np.stack([shrink(im) for im in rgb]).astype(np.float32) / 255)
    for _ in range(REPEATS - 1):
        xs.append(camera_batch(rgb, rng))
    ys.extend([y] * REPEATS)
    return torch.from_numpy(np.concatenate(xs)), torch.from_numpy(np.concatenate(ys)), counts


class FakeInt8(nn.Module):
    """量化感知微调。前向使用反量化的整数权重，反向用直通梯度。"""

    def forward(self, weight):
        q, scale = quantized(weight.detach())
        return weight + (q * scale - weight).detach()


def train():
    torch.manual_seed(SEED)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    start = time.monotonic()
    x, y, counts = trainset()
    print(json.dumps(counts, ensure_ascii=False), flush=True)
    x, y = x.to(device), y.to(device)
    net = load_model(V5).to(device).train()
    opt = torch.optim.AdamW(net.parameters(), lr=1.6e-3, weight_decay=1e-4)
    lr = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=EPOCHS, eta_min=1e-4)
    losses = []
    for epoch in range(EPOCHS):
        if epoch == EPOCHS - 10:
            for name in LAYERS:
                parametrize.register_parametrization(getattr(net, name), "weight", FakeInt8())
        total = torch.zeros((), device=device)
        for idx in torch.randperm(len(x), device=device).split(BATCH):
            xb, yb = x[idx], y[idx]
            mirror = torch.rand(len(idx), 1, device=device) < 0.5
            xb = torch.where(mirror[:, :, None, None], xb.flip(3), xb)
            yb = torch.where(mirror, torch.cat([yb[:, :3].flip(1), yb[:, 3:]], dim=1), yb)
            gain = torch.rand(len(idx), 1, 1, 1, device=device) * 0.18 + 0.91
            pred = net((xb * gain).clamp(0, 1))
            reg = F.smooth_l1_loss(pred[:, :3], yb[:, :3], beta=0.10)
            loss = reg + 0.23 * F.binary_cross_entropy(pred[:, 3], yb[:, 3])
            opt.zero_grad(set_to_none=True)
            loss.backward()
            opt.step()
            total += loss.detach() * len(idx)
        lr.step()
        losses.append(float(total) / len(x))
        if epoch == 0 or (epoch + 1) % 4 == 0:
            print(f"第 {epoch + 1} 轮，训练损失 {losses[-1]:.5f}", flush=True)
    if not np.isfinite(losses).all():
        raise ValueError("训练损失异常，不导出权重")
    for name in LAYERS:
        parametrize.remove_parametrizations(getattr(net, name), "weight", leave_parametrized=False)
    export(net, V6)
    frozen = {"epochs": len(losses), "losses": losses, "n": len(y), "device": device,
              "seed": SEED, "batch": BATCH, "data": counts, "seconds": time.monotonic() - start,
              "sha256": {p.name: digest(p) for p in (V5, V6, HEADER)}}
    FREEZE.write_text(json.dumps(frozen, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"已冻结 {V6.name}，训练用时 {frozen['seconds']:.1f} 秒", flush=True)


def scores(pred, target):
    positive = pred[:, 3] > 0.5
    actual = target[:, 3] > 0.5
    err = np.abs(pred[:, :3] - target[:, :3]) * 200
    return {"n": len(target), "mae_cm": float(err.mean()), "mae_lcr_cm": err.mean(axis=0).tolist(),
            "accuracy_pct": float((positive == actual).mean() * 100),
            "tp": int((positive & actual).sum()), "fp": int((positive & ~actual).sum()),
            "tn": int((~positive & ~actual).sum()), "fn": int((~positive & actual).sum())}


@torch.inference_mode()
def evaluate():
    frozen = json.loads(FREEZE.read_text(encoding="utf-8"))
    for path in (V5, V6, HEADER):
        if digest(path) != frozen["sha256"][path.name]:
            raise ValueError(f"{path} 与冻结版本不一致")
    nets = {"v5": load_model(V5), "v6": load_model(V6)}
    rgb, target, frames = phone_data("blind")
    if frames.min() <= frozen["data"]["phone"]["last_frame"] or len(np.unique(frames)) != len(rgb):
        raise ValueError("训练与盲测时间有交叠，或同一盲测帧被多次计分")
    x = np.stack([shrink(im) for im in rgb]).astype(np.float32) / 255
    unseen, ut, kinds = simulate("unseen", 1600)
    with np.load(DATA / "tiny_history.npz") as hist:
        exams, ids = hist["exams"], hist["ids"]
    all_x = np.concatenate([x, unseen, exams])
    result = {"frozen": frozen, "blind_sha256": digest(DATA / "blind.npz")}
    saved = {"phone_frame": frames, "phone_target": target, "unseen_kind": kinds, "unseen_target": ut}
    for version, net in nets.items():
        outputs = net(torch.from_numpy(all_x)).numpy()
        phone, unknown, history = np.split(outputs, [len(x), len(x) + len(unseen)])
        metric = {"blind": scores(phone, target), "unseen": scores(unknown, ut)}
        metric["by_kind"] = {name: scores(unknown[kinds == k], ut[kinds == k])
                             for k, name in enumerate(UNSEEN)}
        metric["exams"] = {}
        for k, (code, (_, name)) in enumerate(EXAMS.items()):
            metric["exams"][name] = {"source": code, "frame": int(ids[k]),
                                      "lcr_m": (history[k, :3] * 2).tolist(),
                                      "risk": float(history[k, 3])}
        result[version], saved[version] = metric, outputs
    reference = saved["v6"].copy()
    reference[:, :3] *= 2
    ordered = ordered_reference(V6, all_x)
    result["msvc"] = verify_msvc(HEADER, all_x, reference, ordered)
    np.savez(DATA / "tiny_predictions.npz", **saved)
    (DATA / "tiny_metrics.json").write_text(json.dumps(result, indent=2, ensure_ascii=False),
                                             encoding="utf-8")
    print(json.dumps({k: v for k, v in result.items() if k != "frozen"}, ensure_ascii=False, indent=2))
    if result["msvc"]["ordered_identical_bits"] != reference.size:
        raise ValueError("顺序参考与头文件未逐位一致，请检查 tiny_metrics.json")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["train", "evaluate"])
    cv2.setNumThreads(1)
    torch.set_num_threads(4)
    if parser.parse_args().mode == "train":
        train()
    else:
        evaluate()
