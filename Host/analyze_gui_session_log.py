#!/usr/bin/env python3
import argparse
import os
import re
from collections import Counter
from glob import glob


RUNAWAY_MARKERS = ("[DIFF-RUNAWAY]", "ERR M23 RUNAWAY", "ERR DIFF RUNAWAY")


def find_latest_log(log_dir: str) -> str | None:
    files = sorted(glob(os.path.join(log_dir, "gui_session_*.log")))
    return files[-1] if files else None


def parse_log(path: str) -> dict:
    stats = {
        "path": path,
        "lines": 0,
        "tags": Counter(),
        "tx_usbctrl": 0,
        "runaway_events": [],
        "m23_skip_fault": 0,
        "fault_counts": Counter(),
        "last_rx_stat": None,
    }

    rx_stat_re = re.compile(r"m2_fault=(\d+)\s+m3_fault=(\d+)")

    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for raw in f:
            line = raw.rstrip("\n")
            stats["lines"] += 1

            tag_m = re.search(r"\[(SESSION|CONN|TX|RX_STAT|RX_OTHER|ERR)\]", line)
            if tag_m:
                stats["tags"][tag_m.group(1)] += 1

            if "[TX] USBCTRL" in line:
                stats["tx_usbctrl"] += 1

            if "[RX_STAT]" in line:
                stats["last_rx_stat"] = line
                m = rx_stat_re.search(line)
                if m:
                    stats["fault_counts"]["m2"] += int(m.group(1) != "0")
                    stats["fault_counts"]["m3"] += int(m.group(2) != "0")

            if "[RX_OTHER]" in line and "[M23-SKIP]" in line:
                stats["m23_skip_fault"] += 1

            for marker in RUNAWAY_MARKERS:
                if marker in line:
                    stats["runaway_events"].append(line)
                    break

    return stats


def print_report(stats: dict) -> None:
    print(f"Log: {stats['path']}")
    print(f"Total lines: {stats['lines']}")
    print("Tag counts:")
    for tag in ("SESSION", "CONN", "TX", "RX_STAT", "RX_OTHER", "ERR"):
        print(f"  {tag}: {stats['tags'].get(tag, 0)}")

    print(f"USBCTRL samples logged: {stats['tx_usbctrl']}")
    print(f"M23 fault-skip messages: {stats['m23_skip_fault']}")

    if stats["last_rx_stat"]:
        print("Last RX_STAT:")
        print(f"  {stats['last_rx_stat']}")

    if stats["runaway_events"]:
        print("Runaway markers detected:")
        for line in stats["runaway_events"][-10:]:
            print(f"  {line}")
    else:
        print("Runaway markers detected: none")

    if stats["fault_counts"]:
        print("RX_STAT non-zero fault appearances:")
        print(f"  m2: {stats['fault_counts'].get('m2', 0)}")
        print(f"  m3: {stats['fault_counts'].get('m3', 0)}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Analyze GF3 GUI session logs")
    parser.add_argument("--log", help="Path to gui_session_*.log file")
    parser.add_argument(
        "--log-dir",
        default=os.path.join(os.path.dirname(__file__), "logs"),
        help="Directory containing gui_session_*.log files",
    )
    args = parser.parse_args()

    log_path = args.log
    if not log_path:
        log_path = find_latest_log(args.log_dir)

    if not log_path or not os.path.exists(log_path):
        print("No GUI session log found.")
        return

    stats = parse_log(log_path)
    print_report(stats)


if __name__ == "__main__":
    main()
