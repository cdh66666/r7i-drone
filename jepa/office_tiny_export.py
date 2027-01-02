"""导出与 v5 相同的推理接口。权重 INT8，激活、尺度和偏置 FP32。"""

import os
from pathlib import Path
import subprocess
import tempfile

import numpy as np
import torch

if __package__:
    from .office_tiny_data import DATA
else:
    from office_tiny_data import DATA

LAYERS = {"conv1": "C1", "conv2": "C2", "fc1": "F1", "fc2": "F2"}

PRELUDE = """#pragma once
// TinyJEPA-S3 v6 公司环境版，由 train_tiny_s3_v6_office.py 生成。
// 输入顺序为红、绿、蓝，值域 0..1。权重为有符号八位整数，偏置和计算使用单精度。
// 静态工作区不可重入，调用方须串行推理。
#include <stdint.h>
#include <math.h>

namespace tiny_jepa {
static constexpr int IN_W = 24;
static constexpr int IN_H = 18;

"""

KERNEL = """
struct Pred {
  float clr_l, clr_c, clr_r;  // 米
  float coll;                 // 碰撞风险概率
};

template<int C, int H, int W, int N>
inline void conv(const float in[][H][W], const int8_t* weight, float scale,
                 const float* bias, float out[][ (H+1)/2 ][ (W+1)/2 ]) {
  for (int o = 0; o < N; ++o) {
    for (int y = 0; y < (H+1)/2; ++y) {
      for (int x = 0; x < (W+1)/2; ++x) {
        float sum = 0.f;
        for (int c = 0; c < C; ++c) {
          const int8_t* w = weight + (o*C+c)*9;
          for (int j = 0; j < 3; ++j) {
            const int iy = y*2+j-1;
            if (iy < 0 || iy >= H) continue;
            for (int k = 0; k < 3; ++k) {
              const int ix = x*2+k-1;
              if (ix >= 0 && ix < W) sum += in[c][iy][ix] * w[j*3+k];
            }
          }
        }
        float v = sum * scale + bias[o];
        out[o][y][x] = v > 0.f ? v : 0.f;
      }
    }
  }
}

inline Pred infer(const float rgb[3][18][24]) {
  static float h1[12][9][12], h2[20][5][6];
  conv<3,18,24,12>(rgb, C1_W, C1_S, C1_B, h1);
  conv<12,9,12,20>(h1, C2_W, C2_S, C2_B, h2);
  float feat[60], hidden[36], out[4];
  for (int s = 0; s < 3; ++s) {
    for (int c = 0; c < 20; ++c) {
      float sum = 0.f;
      for (int y = 0; y < 5; ++y)
        sum += h2[c][y][2*s] + h2[c][y][2*s+1];
      feat[20*s+c] = sum * 0.1f;
    }
  }
  for (int o = 0; o < 36; ++o) {
    float sum = 0.f;
    for (int i = 0; i < 60; ++i) sum += feat[i] * F1_W[60*o+i];
    float v = sum * F1_S + F1_B[o];
    hidden[o] = v > 0.f ? v : 0.f;
  }
  for (int o = 0; o < 4; ++o) {
    float sum = 0.f;
    for (int i = 0; i < 36; ++i) sum += hidden[i] * F2_W[36*o+i];
    out[o] = 1.f / (1.f + expf(-(sum * F2_S + F2_B[o])));
  }
  return Pred{2.f * out[0], 2.f * out[1], 2.f * out[2], out[3]};
}
}  // 命名空间 tiny_jepa
"""


def quantized(weight):
    """逐层对称量化，零点为零。"""
    scale = weight.abs().amax().clamp_min(1e-8) / 127
    return torch.round(weight / scale).clamp(-127, 127).to(torch.int8), scale


@torch.no_grad()
def export(model, dest):
    """将相同的整数权重和尺度写入头文件及检查点，保留普通状态字典供离线复查。"""
    model.cpu().eval()
    code, ints, scales = PRELUDE, {}, {}
    for key, name in LAYERS.items():
        layer = getattr(model, key)
        q, scale = quantized(layer.weight)
        ints[key], scales[key] = q, scale
        layer.weight.copy_(q.float() * scale)
        code += f"static constexpr float {name}_S = {float(scale):.9e}f;\n"
        code += f"static const int8_t {name}_W[{q.numel()}] = {{\n"
        flat = q.flatten().tolist()
        for i in range(0, len(flat), 24):
            code += "  " + ", ".join(map(str, flat[i:i+24])) + ",\n"
        code += "};\n"
        code += f"static const float {name}_B[{layer.bias.numel()}] = {{"
        code += ", ".join(f"{v:.9e}f" for v in layer.bias.tolist()) + "};\n\n"
    dest.with_suffix(".h").write_text(code + KERNEL, encoding="utf-8")
    torch.save({"model": model.state_dict(), "int8": ints, "scales": scales}, dest)


PROBE = """
#include <stdio.h>
#include <fcntl.h>
#include <io.h>
#include "candidate.h"

int main() {
  _setmode(_fileno(stdin), _O_BINARY);
  _setmode(_fileno(stdout), _O_BINARY);
  float x[3][18][24];
  while (fread(x, sizeof(x), 1, stdin) == 1) {
    const auto p = tiny_jepa::infer(x);
    const float y[4] = {p.clr_l, p.clr_c, p.clr_r, p.coll};
    if (fwrite(y, sizeof(y), 1, stdout) != 1) return 2;
  }
  return ferror(stdin) ? 1 : 0;
}
"""


def verify_msvc(header, images, reference, ordered):
    """以二进制交换每个 FP32 元素，避免十进制输出舍入掩盖误差。"""
    vswhere = Path(os.environ["ProgramFiles(x86)"]) / "Microsoft Visual Studio/Installer/vswhere.exe"
    vs = subprocess.check_output([str(vswhere), "-latest", "-products", "*", "-requires",
                                  "Microsoft.VisualStudio.Component.VC.Tools.x86.x64", "-property",
                                  "installationPath", "-utf8"]).decode("utf-8").strip()
    vcvars = Path(vs) / "VC/Auxiliary/Build/vcvars64.bat"
    flags = "cl /nologo /utf-8 /O2 /EHsc"
    with tempfile.TemporaryDirectory(dir=DATA, prefix="tiny_msvc_") as td:
        folder = Path(td)
        (folder / "probe.cpp").write_text(PROBE, encoding="utf-8")
        (folder / "candidate.h").write_bytes(header.read_bytes())
        subprocess.run(f'call "{vcvars}" >nul && {flags} probe.cpp', shell=True, check=True,
                       cwd=td, env=dict(os.environ, TMP=td, TEMP=td))
        raw = subprocess.check_output([str(folder / "probe.exe")], cwd=td,
                                      input=np.ascontiguousarray(images, np.float32).tobytes())
        cpp = np.frombuffer(raw, dtype=np.float32).reshape(reference.shape)
        err = np.abs(cpp - reference)
        if not np.isfinite(err).all() or err.max() >= 1e-4:
            raise ValueError(f"头文件与参考结果不一致，最大绝对误差 {err.max()}")
        ordered_err = np.abs(cpp - ordered)
        same = cpp.view(np.uint32) == ordered.view(np.uint32)
        return {"compiler": flags, "n": len(images), "max_abs": float(err.max()),
                "per_output_max_abs": err.max(axis=0).tolist(),
                "identical_bits": int(np.sum(cpp.view(np.uint32) == reference.view(np.uint32))),
                "values": int(err.size), "threshold_mismatches": int(np.sum(
                    (cpp[:, 3] > 0.5) != (reference[:, 3] > 0.5))),
                "ordered_max_abs": float(ordered_err.max()),
                "ordered_per_output_max_abs": ordered_err.max(axis=0).tolist(),
                "ordered_identical_bits": int(same.sum()),
                "ordered_per_output_mismatch": np.sum(~same, axis=0).tolist()}
