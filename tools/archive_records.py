#!/usr/bin/env python3
"""#102 历史录像与黑匣子日志自动归档清理工具

保持 records/ 磁盘占用在配额以内（默认 2048 MB），自动保留最新重要视频与 CSV，
清理过期临时文件，防止长时间测试塞满硬盘。
"""

from __future__ import annotations

import argparse
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
RECORDS = ROOT / "records"


def cleanup(max_mb: float, dry_run: bool) -> dict:
    if not RECORDS.exists():
        return {"total_mb": 0.0, "removed": 0}
    files = [p for p in RECORDS.rglob("*") if p.is_file() and p.name != "battery_stats.json"]
    files.sort(key=lambda p: p.stat().st_mtime)  # 最旧的优先
    total = sum(p.stat().st_size for p in files)
    limit = int(max_mb * 1024 * 1024)
    removed = []
    for p in files:
        if total <= limit:
            break
        sz = p.stat().st_size
        if not dry_run:
            p.unlink(missing_ok=True)
        total -= sz
        removed.append(str(p.relative_to(ROOT)))
    return {"total_mb": round(total / (1024 * 1024), 2), "removed": len(removed), "files": removed}


def main():
    ap = argparse.ArgumentParser(description="R7i records 自动归档与磁盘限额清理")
    ap.add_argument("--max-mb", type=float, default=2048.0)
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()
    res = cleanup(args.max_mb, args.dry_run)
    print(f"[OK] records 当前体积: {res['total_mb']} MB | 清理文件数: {res['removed']} (dry_run={args.dry_run})")


if __name__ == "__main__":
    main()
