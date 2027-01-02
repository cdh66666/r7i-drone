"""按导出头文件顺序逐项计算的独立 PyTorch 参考，专供 Windows 离线核验。"""

import ctypes

import torch
import torch.nn.functional as F


def _conv(x, q, scale, bias):
    n, inputs, h, w = x.shape
    padded = F.pad(x, (1, 1, 1, 1))
    acc = x.new_zeros((n, len(bias), (h + 1) // 2, (w + 1) // 2))
    for c in range(inputs):
        for j in range(3):
            for k in range(3):
                plane = padded[:, c:c+1, j:j+h:2, k:k+w:2]
                # 只沿样本、输出通道和空间位置并行，内积始终逐项乘、逐项加。
                acc.add_(plane * q[None, :, c, j, k, None, None])
    return (acc * scale + bias[None, :, None, None]).relu()


def _dense(x, q, scale, bias):
    acc = x.new_zeros((len(x), len(bias)))
    for i in range(x.shape[1]):
        acc.add_(x[:, i:i+1] * q[None, :, i])
    return acc * scale + bias


@torch.inference_mode()
def ordered_reference(checkpoint, images):
    """读取实际 INT8 检查点，独立计算全部输出，不读取 C++ 推理结果。"""
    ck = torch.load(checkpoint, map_location="cpu", weights_only=True)

    def layer(key):
        return ck["int8"][key].float(), ck["scales"][key], ck["model"][key + ".bias"]

    x = torch.from_numpy(images)
    h1 = _conv(x, *layer("conv1"))
    h2 = _conv(h1, *layer("conv2"))
    sums = x.new_zeros((len(x), 20, 3))
    for row in range(5):
        sums.add_(h2[:, :, row, 0::2] + h2[:, :, row, 1::2])
    feat = (sums * 0.1).transpose(1, 2).reshape(len(x), 60)
    hidden = _dense(feat, *layer("fc1")).relu()
    logits = _dense(hidden, *layer("fc2"))
    # C++ 调用单精度 expf。固定同一运行库，避免向量指数近似造成末位差异。
    expf = ctypes.CDLL("ucrtbase.dll").expf
    expf.restype, expf.argtypes = ctypes.c_float, [ctypes.c_float]
    values = torch.tensor([expf(v) for v in (-logits).flatten().tolist()],
                          dtype=torch.float32).view_as(logits)
    output = torch.ones_like(values) / (values + 1)
    output[:, :3] *= 2
    return output.numpy()
