"""冻结后离线审计。读取既有预测和轨迹，禁止选模、更新权重或重算 Tiny 阈值。"""
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
import torch

from model import R7iJEPA
from office_frames import DATA, SOURCE
from office_sim import OfficeCompanySim

HERE, ROOT = DATA.parent, DATA.parent.parent
CKPT = HERE / "checkpoints"
VIDEO = ROOT / "records/videos/jepa_office_v3_sim_demo.mp4"


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def read(name):
    return json.loads((DATA / (name + ".json")).read_text(encoding="utf-8"))


def check_seals():
    a, b, demo = read("world_metrics"), read("tiny_metrics"), read("demo_metrics")
    assert a["sha256"] == demo["weights_sha256"] == digest(CKPT / "r7i_jepa_v3_office.pt")
    for name, value in b["frozen"]["sha256"].items():
        assert value == digest(CKPT / name)
    assert b["frozen"]["data"]["phone"]["sha256"] == digest(DATA / "train.npz")
    assert b["blind_sha256"] == digest(DATA / "blind.npz")
    assert demo["video_sha256"] == digest(VIDEO)
    assert not list(DATA.rglob("*.obj")) and not list(DATA.rglob("probe.exe"))


@torch.inference_mode()
def check_frames():
    train = np.load(DATA / "train.npz")
    blind = np.load(DATA / "blind.npz")
    cutoff = read("split")["cut"]
    assert train["time"].max() < cutoff <= blind["time"].min()
    a = {hashlib.sha256(im).digest() for im in train["rgb"]}
    b = {hashlib.sha256(im).digest() for im in blind["rgb"]}
    assert a.isdisjoint(b)
    clear = blind["clear"]
    results = {"rgb_overlap": len(a & b), "scale_sensitivity": {}}
    for scale in (.8, 1, 1.2):
        meters = 2*clear*scale
        mask = (meters[:, 1] < .42) | (meters.min(axis=1) < .30)
        results["scale_sensitivity"][str(scale)] = int(mask.sum())
    # 真实动作和碰撞没有真值。仅评估世界模型当前帧几何头，不给动作头虚构标签。
    x = np.stack([cv2.resize(img, (64, 64), interpolation=cv2.INTER_AREA) for img in blind["rgb"]])
    x = torch.from_numpy(x).permute(0, 3, 1, 2).float()/255
    for key in ("r7i_jepa_v2_real", "r7i_jepa_v3_office"):
        m = R7iJEPA(latent_dim=128, action_dim=3).eval()
        m.load_state_dict(torch.load(CKPT / (key + ".pt"), weights_only=True, map_location="cpu")["model"])
        pred = torch.sigmoid(m.cur_clear_head(m.encode(x))).numpy()
        err = np.abs(pred - clear) * 200
        results[key] = dict(mae_cm=float(err.mean()), lcr_cm=err.mean(0).tolist())
    return results


def replay():
    meta = read("demo_metrics")
    data = np.load(DATA / "demo_trace.npz")
    states = data["states"]
    sim = OfficeCompanySim(seed=meta["seed"])
    sim.reset(home=True)
    np.testing.assert_array_equal(data["grid"], sim.grid)
    assert len(states) == meta["sim_steps"] + 1
    assert np.isfinite(states).all()
    for row in states[1:]:
        _, hit, _ = sim.step(*row[3:6])
        assert not hit
        assert np.max(abs(np.array([sim.x, sim.y, sim.yaw])-row[:3])) < 1e-7
    lengths = np.linalg.norm(np.diff(states[:, :2], axis=0), axis=1)
    np.testing.assert_allclose(np.cumsum(lengths), states[1:, 6])
    fields = np.unpackbits(data["visible"], axis=-1, count=sim.map_w)
    seen = fields.any(axis=0)
    assert not (seen & (sim.grid > 0)).any()
    assert int((seen & data["reachable"]).sum()) == meta["reachable_cells"]
    assert int(seen.sum()) == meta["seen_free_cells"]
    assert np.linalg.norm(states[-1, :2]-states[0, :2]) < 1e-6
    return dict(steps=len(states)-1, distance_m=float(lengths.sum()),
                return_m=float(lengths[meta["return_start"]-1:].sum()),
                free_pct=100*float(seen.sum())/int((sim.grid == 0).sum()))


def manifest():
    files = [SOURCE, ROOT / ".gitignore", HERE / "jepa_explorer.py", ROOT / "tests/test_office_model.py",
             HERE / "model.py", HERE / "sim_env.py", HERE / "train_tiny_s3_v5_zeroshot.py", VIDEO]
    files += [VIDEO.parent / v for v in read("tiny_frozen")["data"]["history"]["videos"]]
    files += list(HERE.glob("*office*.py"))
    files += list(CKPT.glob("*office.*")) + [CKPT / "r7i_jepa_v2_real.pt", CKPT / "tiny_jepa_s3_v5_zeroshot.pt"]
    files += [p for p in DATA.iterdir() if p.suffix in {".npz", ".json", ".jpg", ".png"}]
    files += list((DATA / "indoor").glob("*.*"))
    lines = []
    for path in sorted(set(files)):
        name = path.relative_to(ROOT).as_posix() if path.is_relative_to(ROOT) else str(path)
        lines.append(f"{digest(path)}  {name}")
    (DATA / "sha256.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    check_seals()
    report = dict(blind=check_frames(), replay=replay())
    (DATA / "audit.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    manifest()
    print(report)
