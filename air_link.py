"""Read-only adapter identity gate for this Windows bench. Never changes Wi-Fi."""

import os
import re
import socket
import subprocess
from pathlib import Path


def match_adapter(report, alias, ssid, bssid):
    # Parse the whole adapter block, never match an SSID on a different radio.
    match = re.search(r"(?mi)^[^:\r\n]+:[ \t]*" + re.escape(alias) + r"[ \t]*\r?$", report)
    if not match:
        return False
    block = re.split(r"\r?\n[ \t]*\r?\n", report[match.end() :].lstrip("\r\n"), maxsplit=1)[0]
    name = re.search(r"(?mi)^\s*SSID\s*:\s*(.*?)\s*$", block)
    mac = re.search(r"(?mi)^\s*(?:AP\s+)?BSSID\s*:\s*(.*?)\s*$", block)
    return bool(name and mac and name[1] == ssid and mac[1].lower() == bssid.lower())


class AirLink:
    def __init__(self, target):
        self.target = target
        self.alias = os.environ.get("R7I_ADAPTER", "WLAN 2")
        identity = Path(__file__).resolve().parent / ".host" / "adapter_id.txt"
        self.bssid = os.environ.get("R7I_BSSID") or (
            identity.read_text(encoding="utf8").strip() if identity.exists() else ""
        )

    def route(self):
        # A datagram connect only queries the OS route. No payload is sent.
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect((self.target, 14551))
            return s.getsockname()[0]

    def check(self):
        addr = self.route()
        # 支持公司局域网直连（如 SCF-IoT-2G 192.168.10.x）：校验 /api/state 确认为 R7i 实机即放行
        if self.target != "192.168.4.1":
            import json
            import urllib.request
            try:
                with urllib.request.urlopen(f"http://{self.target}/api/state", timeout=1.0) as r:
                    d = json.loads(r.read().decode("utf-8", errors="replace"))
                    if isinstance(d.get("ver"), str) and d["ver"].startswith("r7i-"):
                        return addr
            except Exception:
                return None
            return None
        if not self.bssid:
            return None
        if not addr.startswith("192.168.4.") or self.target != "192.168.4.1" or os.name != "nt":
            return None
        output = subprocess.check_output(
            ["netsh.exe", "wlan", "show", "interfaces"],
            timeout=3,
            creationflags=subprocess.CREATE_NO_WINDOW,
            stderr=subprocess.DEVNULL,
        )
        if match_adapter(output.decode("ascii", errors="replace"), self.alias, "R7i-Drone", self.bssid):
            return addr
        return None


if __name__ == "__main__":
    import sys

    device = AirLink("192.168.4.1")
    try:
        source = device.check()
    except (OSError, subprocess.SubprocessError):
        source = None
    if not source:
        sys.exit("未确认 WLAN 2、R7i-Drone、登记机身与直连路由，保持离线。")
    print("连接预检通过", source)
