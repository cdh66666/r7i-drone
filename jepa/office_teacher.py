"""离线运行室内米制深度教师。每个时刻只推理一个覆盖三个裁切视窗的正方形。"""
import argparse
import hashlib
import json
import os
import sys

import cv2
import numpy as np

from office_frames import DATA

MODEL = DATA / "indoor"
WEIGHT_HASH = "e990eb82fbf11b05b7813261196a2b841bdcf5a05f64396724a8987fa90504a3"
TOP = 248


def predict(part):
    os.environ["HF_HUB_OFFLINE"] = "1"
    os.environ["HF_HUB_DISABLE_TELEMETRY"] = "1"
    os.environ["HF_HOME"] = str(DATA / "hf")
    sys.path.insert(0, str(DATA / "vendor"))
    import torch
    from transformers import DepthAnythingForDepthEstimation

    if hashlib.sha256((MODEL / "model.safetensors").read_bytes()).hexdigest() != WEIGHT_HASH:
        raise ValueError("请核对官方室内米制权重版本")
    torch.set_num_threads(3)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    cfg = json.loads((MODEL / "preprocessor_config.json").read_text())
    net = DepthAnythingForDepthEstimation.from_pretrained(MODEL, local_files_only=True).eval().to(device)
    assert net.config.depth_estimation_type == "metric"
    mean = torch.tensor(cfg["image_mean"], device=device).view(1, 3, 1, 1)
    std = torch.tensor(cfg["image_std"], device=device).view(1, 3, 1, 1)
    src = np.load(DATA / f"{part}_frames.npz")
    views = src["portrait"][:, TOP:TOP+432]
    results = []
    with torch.inference_mode():
        for i in range(0, len(views), 4):
            batch = np.stack([cv2.resize(x, (518, 518), interpolation=cv2.INTER_CUBIC) for x in views[i:i+4]])
            x = torch.from_numpy(batch).to(device).permute(0, 3, 1, 2)
            x = (x * cfg["rescale_factor"] - mean) / std
            # 水平翻转后再翻回，保留两次预测以度量视角一致性。
            with torch.autocast("cuda", dtype=torch.float16, enabled=device == "cuda"):
                y = net(torch.cat([x, x.flip(-1)])).predicted_depth
            y = torch.nn.functional.interpolate(y[:, None].float(), (432, 432), mode="bilinear",
                                                align_corners=False)[:, 0]
            left, right = y.chunk(2)
            pair = torch.stack((left, right.flip(-1)), dim=1)
            results.append((pair.clamp(0, 20) * 1000).round().cpu().numpy().astype(np.uint16))
            if i % 80 == 0:
                print(part, i, "/", len(views), flush=True)
    np.savez(DATA / f"{part}_teacher.npz", frame=src["frame"], mm=np.concatenate(results))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("part", choices=["train", "blind"])
    predict(parser.parse_args().part)
