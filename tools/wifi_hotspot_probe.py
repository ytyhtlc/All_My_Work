#!/usr/bin/env python3
"""Track one Wi-Fi hotspot with a NetworkManager-managed Ubuntu adapter.

This intentionally uses tools already provided by Ubuntu. It scans without
joining the hotspot; if the adapter is already joined, it uses `iw link` to
sample the real RSSI in dBm.
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import re
import statistics
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Iterable


SCAN_FIELDS = "IN-USE,SSID,BSSID,SIGNAL,FREQ"
DEFAULT_ROLLING_SAMPLES = 5


def run(command: list[str], timeout: float = 15.0) -> str:
    result = subprocess.run(
        command,
        check=False,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        timeout=timeout,
    )
    if result.returncode != 0:
        message = result.stderr.strip() or result.stdout.strip()
        raise RuntimeError(f"{' '.join(command)} failed: {message}")
    return result.stdout


def parse_multiline_nmcli(output: str) -> list[dict[str, str]]:
    access_points: list[dict[str, str]] = []
    current: dict[str, str] = {}

    for line in output.splitlines():
        if ":" not in line:
            continue
        key, value = line.split(":", 1)
        key = key.strip()
        value = value.strip()
        if key == "IN-USE" and current:
            access_points.append(current)
            current = {}
        current[key] = value

    if current:
        access_points.append(current)
    return access_points


def scan_access_points(interface: str) -> list[dict[str, str]]:
    output = run(
        [
            "nmcli",
            "--mode",
            "multiline",
            "--fields",
            SCAN_FIELDS,
            "device",
            "wifi",
            "list",
            "--rescan",
            "yes",
        ]
    )
    return parse_multiline_nmcli(output)


def connected_access_point(interface: str) -> dict[str, str | int] | None:
    result = subprocess.run(
        ["iw", "dev", interface, "link"],
        check=False,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        timeout=3.0,
    )
    if result.returncode != 0 or "Connected to " not in result.stdout:
        return None

    output = result.stdout
    bssid_match = re.search(r"Connected to ([0-9a-f:]{17})", output, re.IGNORECASE)
    signal_match = re.search(r"signal:\s*(-?\d+)\s*dBm", output)
    freq_match = re.search(r"freq:\s*([\d.]+)", output)
    ssid_match = re.search(r"\bSSID:\s*(.+)", output)
    if not bssid_match or not signal_match:
        return None

    return {
        "BSSID": bssid_match.group(1).upper(),
        "SSID": ssid_match.group(1).strip() if ssid_match else "",
        "SIGNAL_DBM": int(signal_match.group(1)),
        "FREQ": int(float(freq_match.group(1))) if freq_match else 0,
        "IN-USE": "*",
    }


def signal_percent(access_point: dict[str, str]) -> int | None:
    try:
        return int(access_point.get("SIGNAL", ""))
    except ValueError:
        return None


def signal_dbm(access_point: dict[str, str | int]) -> int | None:
    value = access_point.get("SIGNAL_DBM")
    return int(value) if isinstance(value, int) else None


def frequency(access_point: dict[str, str | int]) -> int | None:
    match = re.search(r"\d+", str(access_point.get("FREQ", "")))
    return int(match.group(0)) if match else None


def matches(access_point: dict[str, str | int], ssid: str | None, bssid: str | None) -> bool:
    if bssid:
        return str(access_point.get("BSSID", "")).lower() == bssid.lower()
    return str(access_point.get("SSID", "")) == ssid


def find_strongest(
    access_points: Iterable[dict[str, str]], ssid: str | None, bssid: str | None
) -> dict[str, str] | None:
    candidates = [ap for ap in access_points if matches(ap, ssid, bssid)]
    if not candidates:
        return None
    return max(candidates, key=lambda ap: signal_percent(ap) or -1)


def print_access_points(access_points: list[dict[str, str]]) -> None:
    rows = sorted(
        access_points,
        key=lambda ap: (-(signal_percent(ap) or -1), ap.get("SSID", "")),
    )
    print(f"{'SIGNAL':>7}  {'FREQ MHz':>9}  {'BSSID':17}  SSID")
    for ap in rows:
        percent = signal_percent(ap)
        signal = f"{percent:3d}%" if percent is not None else "   ?%"
        freq = frequency(ap) or 0
        ssid = ap.get("SSID", "") or "(hidden)"
        print(f"{signal:>7}  {freq:9d}  {ap.get('BSSID', ''):17}  {ssid}")


def signal_label(percent: int | None, dbm: int | None) -> str:
    if dbm is not None:
        if dbm >= -45:
            return "very-close"
        if dbm >= -55:
            return "close"
        if dbm >= -65:
            return "near"
        if dbm >= -75:
            return "far"
        return "edge"

    if percent is None:
        return "missing"
    if percent >= 80:
        return "very-close"
    if percent >= 65:
        return "close"
    if percent >= 50:
        return "near"
    if percent >= 30:
        return "far"
    return "edge"


def median_or_none(values: list[int]) -> float | None:
    return statistics.median(values) if values else None


class LabelReader(threading.Thread):
    def __init__(self) -> None:
        super().__init__(daemon=True)
        self.label = ""

    def run(self) -> None:
        while True:
            line = sys.stdin.readline()
            if not line:
                return
            value = line.strip()
            if value:
                self.label = value
                print(f"\n当前位置标签: {self.label}")


def open_log(path: Path | None) -> tuple[csv.writer | None, object | None]:
    if path is None:
        return None, None
    path.parent.mkdir(parents=True, exist_ok=True)
    handle = path.open("w", newline="", encoding="utf-8")
    writer = csv.writer(handle)
    writer.writerow(
        [
            "timestamp",
            "label",
            "run",
            "ssid",
            "bssid",
            "signal_percent",
            "signal_dbm",
            "freq_mhz",
            "rolling_median",
            "rolling_min",
            "rolling_max",
            "source",
        ]
    )
    handle.flush()
    return writer, handle


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Track one hotspot by SSID/BSSID using Ubuntu NetworkManager."
    )
    parser.add_argument("--interface", default="wlp0s20f3", help="Wi-Fi interface")
    parser.add_argument("--ssid", help="Exact hotspot SSID")
    parser.add_argument("--bssid", help="Exact hotspot BSSID (preferred)")
    parser.add_argument("--list", action="store_true", help="List nearby APs and exit")
    parser.add_argument("--interval", type=float, default=2.0, help="Seconds between samples")
    parser.add_argument("--samples", type=int, default=0, help="0 means run until Ctrl+C")
    parser.add_argument(
        "--rolling-samples",
        type=int,
        default=DEFAULT_ROLLING_SAMPLES,
        help="Samples used for the rolling median",
    )
    parser.add_argument("--label", default="", help="Initial location label")
    parser.add_argument("--csv", type=Path, help="CSV log path")
    parser.add_argument(
        "--no-interactive-labels",
        action="store_true",
        help="Do not read new location labels from stdin",
    )
    args = parser.parse_args()

    if args.list or (not args.ssid and not args.bssid):
        try:
            print_access_points(scan_access_points(args.interface))
        except (RuntimeError, subprocess.TimeoutExpired) as error:
            print(f"扫描失败: {error}", file=sys.stderr)
            return 1
        if not args.list and not args.ssid and not args.bssid:
            print("\n请用 --ssid 或 --bssid 指定要跟踪的热点。", file=sys.stderr)
        return 0

    if args.interval <= 0:
        parser.error("--interval 必须大于 0")
    if args.rolling_samples <= 0:
        parser.error("--rolling-samples 必须大于 0")
    if args.samples < 0:
        parser.error("--samples 不能小于 0")

    if args.csv is None:
        stamp = dt.datetime.now().astimezone().strftime("%Y%m%d-%H%M%S")
        args.csv = Path("wifi_probe_logs") / f"hotspot-{stamp}.csv"

    label_reader = LabelReader()
    if not args.no_interactive_labels and sys.stdin.isatty():
        label_reader.start()
        print("输入当前位置标签后回车（例如 A1、3排左端），Ctrl+C 结束。")

    try:
        initial_access_points = scan_access_points(args.interface)
    except (RuntimeError, subprocess.TimeoutExpired) as error:
        print(f"初始扫描失败: {error}", file=sys.stderr)
        return 1

    target = find_strongest(initial_access_points, args.ssid, args.bssid)
    if target is None:
        print_access_points(initial_access_points)
        selector = f"SSID={args.ssid!r}" if args.ssid else f"BSSID={args.bssid!r}"
        print(f"\n没有找到 {selector}。", file=sys.stderr)
        return 2

    target_bssid = target["BSSID"].upper()
    target_ssid = target.get("SSID", "")
    if target_ssid in ("", "--"):
        target_ssid = "(hidden)"
    print(f"跟踪目标: {target_ssid}  BSSID={target_bssid}")
    print("强度判断只用于同路线相对比较；不能把单个读数直接当作距离。")
    print("日志:", args.csv.resolve())

    writer, log_handle = open_log(args.csv)
    samples: list[int] = []
    all_rows: list[dict[str, object]] = []
    run_number = 0
    missing_scans = 0

    try:
        while args.samples == 0 or run_number < args.samples:
            started = time.monotonic()
            source = "scan"
            access_point: dict[str, str | int] | None

            linked = connected_access_point(args.interface)
            if linked is not None and matches(linked, None, target_bssid):
                access_point = linked
                source = "iw-link"
            else:
                try:
                    access_point = find_strongest(
                        scan_access_points(args.interface), None, target_bssid
                    )
                except (RuntimeError, subprocess.TimeoutExpired):
                    access_point = None

            now = dt.datetime.now().astimezone()
            label = label_reader.label or args.label
            percent = signal_percent(access_point) if access_point else None
            dbm = signal_dbm(access_point) if access_point else None
            freq = frequency(access_point) if access_point else None

            observed_value = dbm if dbm is not None else percent
            if observed_value is not None:
                samples.append(observed_value)
                samples = samples[-args.rolling_samples :]
                missing_scans = 0
            else:
                missing_scans += 1

            rolling = median_or_none(samples)
            rolling_min = min(samples) if samples else None
            rolling_max = max(samples) if samples else None
            level = signal_label(percent, dbm)
            value_text = f"{dbm:4d} dBm" if dbm is not None else (
                f"{percent:3d}%" if percent is not None else "  none "
            )
            rolling_text = f"{rolling:.1f}" if rolling is not None else "-"
            location = label or "-"
            print(
                f"{now.strftime('%H:%M:%S')}  {value_text:>8}  "
                f"中位={rolling_text:>5}  {level:<10}  位置={location}  "
                f"({source}, missed={missing_scans})"
            )

            row: dict[str, object] = {
                "timestamp": now.isoformat(timespec="milliseconds"),
                "label": label,
                "run": run_number + 1,
                "ssid": target_ssid,
                "bssid": target_bssid,
                "signal_percent": percent if percent is not None else "",
                "signal_dbm": dbm if dbm is not None else "",
                "freq_mhz": freq if freq is not None else "",
                "rolling_median": f"{rolling:.2f}" if rolling is not None else "",
                "rolling_min": rolling_min if rolling_min is not None else "",
                "rolling_max": rolling_max if rolling_max is not None else "",
                "source": source,
            }
            all_rows.append(row)
            if writer is not None:
                writer.writerow(row.values())
                if log_handle is not None:
                    log_handle.flush()

            run_number += 1
            elapsed = time.monotonic() - started
            time.sleep(max(0.0, args.interval - elapsed))
    except KeyboardInterrupt:
        print("\n停止采样。")
    finally:
        if log_handle is not None:
            log_handle.close()

    if all_rows:
        print("\n各位置中位数（同一标签建议停留至少 10 秒）:")
        by_label: dict[str, list[int]] = {}
        for row in all_rows:
            value = row["signal_dbm"] or row["signal_percent"]
            if value == "":
                continue
            by_label.setdefault(str(row["label"]), []).append(int(value))
        for label, values in sorted(by_label.items()):
            display_label = label or "(未命名)"
            print(
                f"  {display_label:<20} n={len(values):2d}  "
                f"median={statistics.median(values):.1f}  "
                f"min={min(values)}  max={max(values)}"
            )

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
