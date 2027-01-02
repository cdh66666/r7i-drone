"""只运行指定的主机离线回归，所有原生中间产物都留在临时目录。"""
from pathlib import Path
import os
import subprocess
import sys
import tempfile

from run import ROOT, VC

NAMES = ("vertical vertical_extra horizontal horizontal_extra v7_takeoff controller control_filters "
         "guard mission landing_replay spl06 terrain_landing").split()


def host(names):
    failures = []
    with tempfile.TemporaryDirectory(prefix="r7i-regression-") as directory:
        for name in names:
            assert name in NAMES
            file = Path(directory)/name
            command = (f'call "{VC}" >nul && cl /nologo /utf-8 /O2 /std:c++17 /EHsc '
                       f'tests\\{name}.cpp /Fe"{file}.exe" /Fo"{file}.obj"')
            subprocess.run(command, shell=True, cwd=ROOT, check=True)
            test = subprocess.run([str(file)+".exe"], cwd=ROOT, capture_output=True)
            print(name, test.returncode, test.stderr.decode(errors="replace")[-2000:],
                  test.stdout.decode(errors="replace")[-500:], flush=True)
            if test.returncode:
                failures.append(name)
    return failures


def python_tests():
    # 拦截真实网络操作，保留原有模拟对象和断言。
    block = """import sys, unittest
def offline(event, args):
    if event in ('socket.connect','socket.bind','socket.sendto','socket.getaddrinfo','socket.gethostbyname'):
        raise RuntimeError(event)
sys.addaudithook(offline)
unittest.main(module=None)
"""
    for test in ("gcs", "link", "video_lease", "sysid_v8", "v81_terrain_video"):
        subprocess.run([sys.executable, "-B", "-X", "utf8", "-c", block, "discover",
                        "-s", "tests", "-p", f"test_{test}.py"], cwd=ROOT, check=True)
    with tempfile.TemporaryDirectory(prefix="r7i-jepa-") as directory:
        s = subprocess.check_output([sys.executable, "-B", "-X", "utf8",
                                     str(ROOT/"tests/test_tiny_jepa_bitexact.py")],
                                    cwd=directory, env=dict(os.environ, PYTHONDONTWRITEBYTECODE="1"))
        print(s.decode(errors="replace"))
        if b"[SKIP]" in s or b"Max abs diff" not in s:
            raise RuntimeError("未完成原生推理比较")


if __name__ == "__main__":
    names = sys.argv[1:] or NAMES
    failed = host([name for name in names if name != "python"])
    if not sys.argv[1:] or "python" in names:
        python_tests()
    if failed:
        sys.exit("未通过 " + ", ".join(failed))
