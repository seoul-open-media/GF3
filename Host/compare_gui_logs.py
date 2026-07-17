#!/usr/bin/env python3
import argparse
import os
import re
from glob import glob


def parse_metrics(path: str) -> dict:
    metrics = {
        "path": path,
        "fault97": 0,
        "fault102": 0,
        "m23_skip": 0,
        "io_error": 0,
        "reader_exception": 0,
        "rx_stat": 0,
        "rx_other": 0,
    }

    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            if "[RX_STAT]" in line:
                metrics["rx_stat"] += 1
            if "[RX_OTHER]" in line:
                metrics["rx_other"] += 1
            if "[M2] Fault 97" in line:
                metrics["fault97"] += 1
            if "[M2] Fault 102" in line:
                metrics["fault102"] += 1
            if "[M23-SKIP]" in line:
                metrics["m23_skip"] += 1
            if "Input/output error" in line:
                metrics["io_error"] += 1
            if "reader_loop_exception" in line:
                metrics["reader_exception"] += 1

    return metrics


def load_baseline(log_dir: str) -> str | None:
    baseline_file = os.path.join(log_dir, "baseline_log.txt")
    if not os.path.exists(baseline_file):
        return None
    with open(baseline_file, "r", encoding="utf-8", errors="replace") as f:
        val = f.read().strip()
    if not val:
        return None
    if os.path.isabs(val):
        return val
    return os.path.normpath(os.path.join(os.getcwd(), val))


def latest_log(log_dir: str) -> str | None:
    files = sorted(glob(os.path.join(log_dir, "gui_session_*.log")))
    return files[-1] if files else None


def print_compare(base: dict, cur: dict) -> None:
    print("Baseline:")
    print(f"  {base['path']}")
    print("Current:")
    print(f"  {cur['path']}")
    print("")

    keys = ["fault97", "fault102", "m23_skip", "io_error", "reader_exception", "rx_stat", "rx_other"]
    for k in keys:
        b = base[k]
        c = cur[k]
        delta = c - b
        sign = "+" if delta >= 0 else ""
        print(f"{k:16s} base={b:4d}  current={c:4d}  delta={sign}{delta}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Compare baseline and current GUI logs")
    parser.add_argument("--baseline", help="Path to baseline log")
    parser.add_argument("--current", help="Path to current log")
    parser.add_argument("--log-dir", default=os.path.join("Host", "logs"), help="Log directory")
    args = parser.parse_args()

    base = args.baseline or load_baseline(args.log_dir)
    cur = args.current or latest_log(args.log_dir)

    if not base or not os.path.exists(base):
        print("Baseline log not found. Set Host/logs/baseline_log.txt or pass --baseline.")
        return
    if not cur or not os.path.exists(cur):
        print("Current log not found.")
        return

    base_m = parse_metrics(base)
    cur_m = parse_metrics(cur)
    print_compare(base_m, cur_m)


if __name__ == "__main__":
    main()
