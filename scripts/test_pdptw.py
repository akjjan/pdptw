#!/usr/bin/env python3
"""Batch test runner for the pdptw executable.

Examples:
  python scripts/test_pdptw.py --instance "D:/data/LC1_8_1.txt" --iterations 500 --seeds 1 2 3
  python scripts/test_pdptw.py --instance-dir "D:/data/pdptw800" --pattern "*.txt" --iterations 200 --seed-start 1 --seed-count 5
"""

from __future__ import annotations

import argparse
import csv
import re
import subprocess
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

COUNT_RE = re.compile(r"车辆数量:\s*([0-9]+)")
DISTANCE_RE = re.compile(r"距离成本:\s*([0-9]+(?:\.[0-9]+)?)")
TIME_RE = re.compile(r"总共耗时:\s*([0-9]+(?:\.[0-9]+)?)\s*s")
VALID_RE = re.compile(r"最佳可行解是否有效:\s*(\S+)")


@dataclass
class RunResult:
    instance: str  # 实例名称
    seed: int  # 随机种子
    iterations: int  # ALNS迭代次数
    exit_code: int  # 进程退出代码
    vehicle_count: int | None = None  # 车辆数量（如果成功解析）
    distance_cost: float | None = None  # 距离成本（如果成功解析）
    elapsed_seconds: float | None = None  # 耗时（如果成功解析）
    feasible_valid: str | None = None  # 最佳可行解是否有效（如果成功解析）
    error: str | None = None  # 错误信息（如果运行失败或解析失败）


def parse_output(stdout: str):

    cnt_match = COUNT_RE.search(stdout)
    vehicle_count = int(cnt_match.group(1)) if cnt_match else None

    distance_match = DISTANCE_RE.search(stdout)
    distance = float(distance_match.group(1)) if distance_match else None

    time_match = TIME_RE.search(stdout)
    elapsed_seconds = float(time_match.group(1)) if time_match else None

    valid_match = VALID_RE.search(stdout)
    feasible_valid = valid_match.group(1) if valid_match else None

    return vehicle_count, distance, elapsed_seconds, feasible_valid


def iter_instances(single_instance: str | None, instance_dir: str | None, pattern: str) -> list[Path]:
    instances: list[Path] = []
    if single_instance:
        p = Path(single_instance)
        if not p.exists():
            raise FileNotFoundError(f"Instance file not found: {p}")
        instances.append(p)

    if instance_dir:
        d = Path(instance_dir)
        if not d.exists():
            raise FileNotFoundError(f"Instance directory not found: {d}")
        instances.extend(sorted(d.glob(pattern)))

    if not instances:
        raise ValueError(
            "No instance selected. Use --instance or --instance-dir.")

    return instances


def run_one(exe: Path, instance: Path, iterations: int, seed: int, timeout_s: int) -> RunResult:
    cmd = [str(exe), str(instance), str(iterations), str(seed)]
    try:
        proc = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=timeout_s,
            check=False,
        )
    except subprocess.TimeoutExpired:
        return RunResult(
            instance=str(instance),
            seed=seed,
            iterations=iterations,
            exit_code=-1,
            distance_cost=None,
            elapsed_seconds=None,
            feasible_valid=None,
            error=f"timeout({timeout_s}s)",
        )

    vehicle_count, distance, elapsed_seconds, feasible_valid = parse_output(
        proc.stdout)
    error = None
    if proc.returncode != 0:
        err = proc.stderr.strip() or "non-zero exit"
        error = err

    return RunResult(
        instance=str(instance),
        seed=seed,
        iterations=iterations,
        exit_code=proc.returncode,
        distance_cost=distance,
        elapsed_seconds=elapsed_seconds,
        feasible_valid=feasible_valid,
        error=error,
        vehicle_count=vehicle_count,
    )


def write_csv(results: Iterable[RunResult], out_csv: Path) -> None:
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    with out_csv.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "instance",
                "seed",
                "iterations",
                "exit_code",
                "vehicle_count",
                "distance_cost",
                "elapsed_seconds",
                "feasible_valid",
                "error",
            ]
        )
        for r in results:
            writer.writerow(
                [
                    r.instance,
                    r.seed,
                    r.iterations,
                    r.exit_code,
                    "" if r.vehicle_count is None else f"{r.vehicle_count}",
                    "" if r.distance_cost is None else f"{r.distance_cost:.6f}",
                    "" if r.elapsed_seconds is None else f"{r.elapsed_seconds:.6f}",
                    "" if r.feasible_valid is None else r.feasible_valid,
                    "" if r.error is None else r.error,
                ]
            )


def default_exe_path() -> Path:
    # Matches this repository's release output on Windows.
    return Path("build/windows/x64/release/pdptw.exe")


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Batch test runner for pdptw")
    p.add_argument("--exe", default=str(default_exe_path()),
                   help="Path to pdptw executable")
    p.add_argument("--instance", help="Single instance file path")
    p.add_argument("--instance-dir", help="Directory with instance files")
    p.add_argument("--pattern", default="*.txt",
                   help="Glob pattern for --instance-dir")
    p.add_argument("--iterations", type=int, default=300,
                   help="ALNS iterations per run")

    p.add_argument("--timeout", type=int, default=1200,
                   help="Timeout per run in seconds")
    p.add_argument(
        "--out-csv", default="test_results/pdptw_results.csv", help="CSV output path")
    return p.parse_args()


def main() -> int:
    args = parse_args()

    exe = Path(args.exe)
    if not exe.exists():
        print(f"Executable not found: {exe}")
        print("Build first: xmake")
        return 1

    try:
        instances = iter_instances(
            args.instance, args.instance_dir, args.pattern)
    except (ValueError, FileNotFoundError) as e:
        print(str(e))
        return 2

    results: list[RunResult] = []

    total = len(instances)
    idx = 0
    for ins in instances:
        idx += 1
        seed = 42
        print(f"[{idx}/{total}] run: instance={ins.name}, seed={seed}")
        result = run_one(exe, ins, args.iterations, seed, args.timeout)
        results.append(result)

    out_csv = Path(args.out_csv)
    write_csv(results, out_csv)
    print(f"CSV written to: {out_csv}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
