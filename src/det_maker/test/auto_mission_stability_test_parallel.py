#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Parallel dispatcher for AUTO.MISSION stability tests.

This script runs multiple single-sortie workers in parallel by invoking:
    test/auto_mission_stability_test.py

Each worker writes its own output under:
    <output_dir>/sortie_XXX/
and this script aggregates all worker summaries into:
    <output_dir>/summary.csv
"""

import argparse
import concurrent.futures
import csv
import subprocess
import sys
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import List, Optional


@dataclass
class SortieResult:
    sortie_index: int
    success: bool
    result: str
    reason: str
    elapsed_s: float
    dx_m: Optional[float]
    dy_m: Optional[float]
    dz_m: Optional[float]
    xy_error_m: Optional[float]
    child_exit_code: int


class ParallelMissionRunner:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.project_dir = Path(__file__).resolve().parents[1]
        if self.args.output_dir:
            self.output_dir = Path(self.args.output_dir).resolve()
        else:
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            self.output_dir = self.project_dir / "test" / "results" / f"parallel_{stamp}"
        self.output_dir.mkdir(parents=True, exist_ok=True)

        self.serial_script = Path(self.args.serial_script).resolve()
        if not self.serial_script.exists():
            raise FileNotFoundError(f"Serial script not found: {self.serial_script}")

    def log(self, msg: str) -> None:
        now = datetime.now().strftime("%H:%M:%S")
        print(f"[{now}] {msg}", flush=True)

    @staticmethod
    def _float_or_none(text: str) -> Optional[float]:
        val = (text or "").strip()
        if not val:
            return None
        try:
            return float(val)
        except ValueError:
            return None

    @staticmethod
    def _int_or_default(text: str, default: int = 0) -> int:
        try:
            return int((text or "").strip())
        except Exception:
            return default

    def _compose_worker_cmd(self, sortie_index: int, worker_output_dir: Path, ros_master_port: int) -> List[str]:
        cmd: List[str] = [
            sys.executable,
            str(self.serial_script),
            "--sorties", "1",
            "--output-dir", str(worker_output_dir),
            "--ros-master-port", str(ros_master_port),
            "--startup-timeout-s", str(self.args.startup_timeout_s),
            "--mission-publish-timeout-s", str(self.args.mission_publish_timeout_s),
            "--mission-publish-retries", str(self.args.mission_publish_retries),
            "--mission-publish-retry-wait-s", str(self.args.mission_publish_retry_wait_s),
            "--to-final-timeout-s", str(self.args.to_final_timeout_s),
            "--landing-timeout-s", str(self.args.landing_timeout_s),
            "--key-send-timeout-s", str(self.args.key_send_timeout_s),
            "--inter-sortie-wait-s", str(self.args.inter_sortie_wait_s),
            "--return-trigger", str(self.args.return_trigger),
            "--window-name", str(self.args.window_name),
            "--uav-model", str(self.args.uav_model),
            "--board-model", str(self.args.board_model),
        ]
        if bool(self.args.headless):
            cmd.append("--headless")
        return cmd

    def _read_worker_summary(self, summary_path: Path, sortie_index: int, child_exit_code: int) -> SortieResult:
        if not summary_path.exists():
            return SortieResult(
                sortie_index=sortie_index,
                success=False,
                result="ERROR",
                reason=f"missing worker summary: {summary_path}",
                elapsed_s=0.0,
                dx_m=None,
                dy_m=None,
                dz_m=None,
                xy_error_m=None,
                child_exit_code=child_exit_code,
            )

        with open(summary_path, "r", encoding="utf-8", newline="") as f:
            row = next(csv.DictReader(f), None)
        if row is None:
            return SortieResult(
                sortie_index=sortie_index,
                success=False,
                result="ERROR",
                reason=f"empty worker summary: {summary_path}",
                elapsed_s=0.0,
                dx_m=None,
                dy_m=None,
                dz_m=None,
                xy_error_m=None,
                child_exit_code=child_exit_code,
            )

        return SortieResult(
            sortie_index=sortie_index,
            success=self._int_or_default(row.get("success", "0"), 0) == 1,
            result=(row.get("result", "ERROR") or "ERROR"),
            reason=(row.get("reason", "unknown") or "unknown"),
            elapsed_s=self._float_or_none(row.get("elapsed_s", "")) or 0.0,
            dx_m=self._float_or_none(row.get("dx_m", "")),
            dy_m=self._float_or_none(row.get("dy_m", "")),
            dz_m=self._float_or_none(row.get("dz_m", "")),
            xy_error_m=self._float_or_none(row.get("xy_error_m", "")),
            child_exit_code=child_exit_code,
        )

    def _run_one_worker(self, sortie_index: int) -> SortieResult:
        worker_output_dir = self.output_dir / f"sortie_{sortie_index:03d}"
        worker_output_dir.mkdir(parents=True, exist_ok=True)
        worker_log = worker_output_dir / "worker.log"

        ros_master_port = int(self.args.ros_master_port) + (sortie_index - 1) * int(self.args.parallel_port_stride)
        worker_cmd = self._compose_worker_cmd(sortie_index, worker_output_dir, ros_master_port)
        self.log(f"[worker] sortie={sortie_index} ros_master_port={ros_master_port}")

        with open(worker_log, "w", encoding="utf-8") as logf:
            completed = subprocess.run(
                worker_cmd,
                cwd=str(self.project_dir),
                stdout=logf,
                stderr=subprocess.STDOUT,
                check=False,
            )

        return self._read_worker_summary(
            worker_output_dir / "summary.csv",
            sortie_index=sortie_index,
            child_exit_code=completed.returncode,
        )

    @staticmethod
    def _fmt_float(value: Optional[float], ndigits: int = 3) -> str:
        if value is None:
            return "n/a"
        return f"{value:.{ndigits}f}"

    def _print_table(self, results: List[SortieResult]) -> None:
        print("")
        print("Parallel Sortie Summary")
        print("| Sortie | Result | Reason | Elapsed(s) | dx(m) | dy(m) | dz(m) | xy_error(m) | worker_exit |")
        print("| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |")
        for r in results:
            print(
                f"| {r.sortie_index} | {r.result} | {r.reason} | {r.elapsed_s:.1f} | "
                f"{self._fmt_float(r.dx_m)} | {self._fmt_float(r.dy_m)} | "
                f"{self._fmt_float(r.dz_m)} | {self._fmt_float(r.xy_error_m)} | "
                f"{r.child_exit_code} |"
            )
        success_count = sum(1 for r in results if r.success)
        print("")
        print(f"Total sorties: {len(results)}")
        print(f"Successful landings: {success_count}")

    def _save_csv(self, results: List[SortieResult]) -> Path:
        csv_path = self.output_dir / "summary.csv"
        with open(csv_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([
                "sortie",
                "result",
                "success",
                "reason",
                "elapsed_s",
                "dx_m",
                "dy_m",
                "dz_m",
                "xy_error_m",
                "worker_exit_code",
            ])
            for r in results:
                writer.writerow([
                    r.sortie_index,
                    r.result,
                    int(r.success),
                    r.reason,
                    f"{r.elapsed_s:.3f}",
                    "" if r.dx_m is None else f"{r.dx_m:.6f}",
                    "" if r.dy_m is None else f"{r.dy_m:.6f}",
                    "" if r.dz_m is None else f"{r.dz_m:.6f}",
                    "" if r.xy_error_m is None else f"{r.xy_error_m:.6f}",
                    r.child_exit_code,
                ])
        return csv_path

    def run(self) -> int:
        self.log(
            "Parallel mode uses independent worker processes. "
            "Note: PX4 gazebo-classic may still interfere between workers on one machine."
        )
        results: List[SortieResult] = []
        with concurrent.futures.ThreadPoolExecutor(max_workers=int(self.args.parallel_workers)) as executor:
            future_map = {
                executor.submit(self._run_one_worker, i): i
                for i in range(1, int(self.args.sorties) + 1)
            }
            for future in concurrent.futures.as_completed(future_map):
                sortie_index = future_map[future]
                try:
                    result = future.result()
                except Exception as exc:  # pylint: disable=broad-except
                    result = SortieResult(
                        sortie_index=sortie_index,
                        success=False,
                        result="ERROR",
                        reason=f"worker exception: {exc}",
                        elapsed_s=0.0,
                        dx_m=None,
                        dy_m=None,
                        dz_m=None,
                        xy_error_m=None,
                        child_exit_code=-1,
                    )
                results.append(result)

        results.sort(key=lambda x: x.sortie_index)
        self._print_table(results)
        csv_path = self._save_csv(results)
        self.log(f"CSV saved: {csv_path}")
        return 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Parallel runner for AUTO.MISSION stability tests."
    )
    parser.add_argument("--sorties", type=int, default=10, help="Total sorties to run.")
    parser.add_argument("--parallel-workers", type=int, default=2, help="Parallel worker count.")
    parser.add_argument("--ros-master-port", type=int, default=11315, help="Base ROS master port.")
    parser.add_argument("--parallel-port-stride", type=int, default=20, help="Port stride between workers.")
    parser.add_argument("--output-dir", default="", help="Optional output directory.")
    parser.add_argument("--serial-script",
                        default=str(Path(__file__).resolve().parent / "auto_mission_stability_test.py"),
                        help="Path to serial test script.")

    parser.add_argument("--startup-timeout-s", type=float, default=120.0, help="Per-sortie startup timeout.")
    parser.add_argument("--mission-publish-timeout-s", type=float, default=60.0, help="mission_publish timeout.")
    parser.add_argument("--mission-publish-retries", type=int, default=3, help="mission_publish retries.")
    parser.add_argument("--mission-publish-retry-wait-s", type=float, default=5.0, help="mission_publish retry wait.")
    parser.add_argument("--to-final-timeout-s", type=float, default=180.0, help="Final waypoint timeout.")
    parser.add_argument("--landing-timeout-s", type=float, default=240.0, help="Landing result timeout.")
    parser.add_argument("--key-send-timeout-s", type=float, default=30.0, help="Window key timeout for worker.")
    parser.add_argument("--inter-sortie-wait-s", type=float, default=5.0, help="Inter-sortie wait in worker.")
    parser.add_argument("--return-trigger", choices=["auto", "topic", "window"], default="topic",
                        help="Return trigger mode for worker.")
    parser.add_argument("--headless", action="store_true", help="Run workers in headless mode.")
    parser.add_argument("--window-name", default="ArUco Track", help="Window title used by worker.")
    parser.add_argument("--uav-model", default="landing_zxy", help="Gazebo UAV model name.")
    parser.add_argument("--board-model", default="landing_board_zxy", help="Gazebo board model name.")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.sorties <= 0:
        print("--sorties must be > 0", file=sys.stderr)
        return 2
    if args.parallel_workers <= 0:
        print("--parallel-workers must be > 0", file=sys.stderr)
        return 2
    if args.parallel_port_stride <= 0:
        print("--parallel-port-stride must be > 0", file=sys.stderr)
        return 2
    if args.headless and args.return_trigger == "window":
        print("--headless cannot be used with --return-trigger window", file=sys.stderr)
        return 2

    runner = ParallelMissionRunner(args)
    return runner.run()


if __name__ == "__main__":
    sys.exit(main())
