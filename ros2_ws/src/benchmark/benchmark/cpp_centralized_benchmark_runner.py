#!/usr/bin/env python3
"""
Centralized STL Monitor Benchmark — 2x Turtles, 1x C++ Generic Node pipeline.
"""

import argparse
import csv
import os
import re
import statistics
import subprocess
import time
from datetime import datetime
from pathlib import Path

FORMULAS = ['phi', 'phi_n2', 'phi_n3']
WINDOWS = [2.0, 8.0, 32.0]
PUBLISH_RATES = [62.0, 200.0, 500.0]
REPEATS = 1
EXPERIMENT_DURATION = 40

TURTLESIM_BOOT_DELAY = 2.5
SPAWN_DELAY = 1.5
DRIVER_BOOT_DELAY = 1.5


def expand_stl_for_two_turtles(src_stl: Path, dst_stl: Path, signal_names: list[str]) -> set[str]:
    """
    Expands a single-turtle .stl file (e.g., signal x, y, v) into a 2-turtle
    .stl file (signal x1, y1, v1, x2, y2, v2) where every predicate and formula
    `foo := ...` is duplicated as `foo_1 := ...` and `foo_2 := ...`.
    Returns the set of base formula/predicate names found in the source file.
    """
    raw_lines = src_stl.read_text().splitlines()
    sig_set = set(signal_names)
    defined_names: set[str] = set()

    # First pass: collect all predicate and formula names on the LHS of ':='
    for raw in raw_lines:
        code = raw.split('#', 1)[0].strip()
        if ':=' in code:
            lhs = code.split(':=', 1)[0].strip()
            if lhs:
                defined_names.add(lhs)

    def rewrite_expr(expr: str, turtle_idx: int) -> str:
        def replace_token(match: re.Match) -> str:
            tok = match.group(0)
            if tok in sig_set:
                return f'{tok}{turtle_idx}'
            if tok in defined_names:
                return f'{tok}_{turtle_idx}'
            return tok

        return re.sub(r'\b([A-Za-z_][A-Za-z0-9_]*)\b', replace_token, expr)

    out_lines = [
        f'# Auto-generated 2-turtle centralized STL file from {src_stl.name}',
        '',
    ]

    for raw in raw_lines:
        code = raw.split('#', 1)[0].strip()
        if not code:
            continue

        if code.startswith('signal '):
            sigs_1 = [f'{s}1' for s in signal_names]
            sigs_2 = [f'{s}2' for s in signal_names]
            out_lines.append(f"signal {', '.join(sigs_1 + sigs_2)}")
        elif code.startswith('param '):
            out_lines.append(code)
        elif ':=' in code:
            lhs, rhs = code.split(':=', 1)
            lhs = lhs.strip()
            rhs = rhs.strip()
            out_lines.append(f'{lhs}_1 := {rewrite_expr(rhs, 1)}')
            out_lines.append(f'{lhs}_2 := {rewrite_expr(rhs, 2)}')
        else:
            out_lines.append(code)

    dst_stl.write_text('\n'.join(out_lines) + '\n')
    return defined_names


class CppCentralizedBenchmarkRunner:
    def __init__(self, formula_file: str, output_dir: str, signal_names: list[str], quick: bool = False):
        if not os.path.isfile(formula_file):
            raise FileNotFoundError(f'Formula file not found: {formula_file}')
        if len(signal_names) != 3:
            raise ValueError(f'Expected 3 signal names (e.g. x,y,v), got {signal_names}')

        self.src_formula_file = Path(formula_file).resolve()
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.signal_names = signal_names
        self.quick = quick

        self.formulas = ['phi'] if quick else FORMULAS
        self.windows = [2.0] if quick else WINDOWS
        self.rates = [62.0] if quick else PUBLISH_RATES

        self.run_id = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.expanded_formula_file = self.output_dir / f'centralized_2t_formulas_{self.run_id}.stl'
        self.defined_formulas = expand_stl_for_two_turtles(
            self.src_formula_file, self.expanded_formula_file, self.signal_names
        )

        missing = [f for f in self.formulas if f not in self.defined_formulas]
        if missing:
            raise ValueError(f'Formulas {missing} not found in {self.src_formula_file}')

        self.results = []
        self.csv_path = self.output_dir / f'cpp_centralized_benchmark_{self.run_id}.csv'

    def run_all(self):
        experiments = [
            {'formula': f, 'window': w, 'publish_rate': r, 'repeat': rep}
            for f in self.formulas
            for w in self.windows
            for r in self.rates
            for rep in range(1, REPEATS + 1)
        ]

        total = len(experiments)
        sigs_1 = [f'{s}1' for s in self.signal_names]
        sigs_2 = [f'{s}2' for s in self.signal_names]

        print(f'\n{"=" * 60}')
        print('  Centralized STL Monitor Benchmark (C++ generic_stl_monitor)')
        print('  Monitors : 1 fused monitor (turtle1 + turtle2, same window)')
        print(f'  Signals  : {sigs_1 + sigs_2}')
        print(f'  Total    : {total} experiments  ({total} monitor rows)')
        print(f'  Output   : {self.csv_path}')
        print(f'{"=" * 60}\n')

        for i, exp in enumerate(experiments, 1):
            print(
                f'[{i:>3}/{total}] '
                f'formula={exp["formula"]:<10} '
                f'W={exp["window"]:>5.1f}s  '
                f'rate={exp["publish_rate"]:>5.1f}Hz  '
                f'rep={exp["repeat"]}'
            )
            row = self._run_experiment(exp)
            if row:
                self.results.append(row)
                self._save_results()
                print(
                    f'         monitor1 (fused): '
                    f'mean={row["latency_mean_ms"]:.4f}ms  '
                    f'p95={row["latency_p95_ms"]:.4f}ms  '
                    f'n={row["eval_count"]}'
                )
            else:
                print('         [SKIPPED — not enough log data]')

        print(f'\nDone. Results saved to {self.csv_path}')

    def _run_experiment(self, exp: dict):
        actual_duration = max(EXPERIMENT_DURATION, exp['window'] + 15)
        tag = f'{exp["formula"]}_w{exp["window"]}_r{exp["publish_rate"]}_rep{exp["repeat"]}'
        log_file = self.output_dir / f'cpp_cent_monitor1_{tag}.txt'

        sigs_1 = str([f'{s}1' for s in self.signal_names])
        sigs_2 = str([f'{s}2' for s in self.signal_names])
        phi_pair = f'["{exp["formula"]}_1", "{exp["formula"]}_2"]'
        w_val = float(exp['window'])
        lookahead_pair = f'[{w_val:.1f}, {w_val:.1f}]'

        procs = []
        try:
            self._kill_all()

            # 1. Start turtlesim
            procs.append(subprocess.Popen(
                ['ros2', 'run', 'turtlesim', 'turtlesim_node'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
            ))
            time.sleep(TURTLESIM_BOOT_DELAY)

            # 2. Spawn turtle2
            spawn_cmd = (
                "ros2 service call /spawn turtlesim/srv/Spawn "
                '"{x: 2.0, y: 2.0, theta: 0.0, name: \'turtle2\'}"'
            )
            subprocess.run(spawn_cmd, shell=True,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            time.sleep(SPAWN_DELAY)

            # 3. Start Odom Drivers for turtle1 (CCW) and turtle2 (CW)
            procs.append(subprocess.Popen(
                ['ros2', 'run', 'driver', 'odom_driver', '--ros-args',
                 '-r', '__node:=odom_driver_turtle1',
                 '-p', 'waypoints_x:=[2.0, 8.0, 8.0, 2.0]',
                 '-p', 'waypoints_y:=[2.0, 2.0, 8.0, 8.0]',
                 '-p', 'speed_multiplier:=1.5'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
            ))
            procs.append(subprocess.Popen(
                ['ros2', 'run', 'driver', 'odom_driver', '--ros-args',
                 '-r', '__node:=odom_driver_turtle2',
                 '-r', '/turtle1/pose:=/turtle2/pose',
                 '-r', '/turtle1/cmd_vel:=/turtle2/cmd_vel',
                 '-r', '/turtle1/speed_scale:=/turtle2/speed_scale',
                 '-r', '/turtle1/avoid_offset:=/turtle2/avoid_offset',
                 '-p', 'waypoints_x:=[2.0, 2.0, 8.0, 8.0]',
                 '-p', 'waypoints_y:=[2.0, 8.0, 8.0, 2.0]',
                 '-p', 'speed_multiplier:=1.5'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
            ))

            # 4. Start Turtlesim Adapters
            procs.append(subprocess.Popen(
                ['ros2', 'run', 'ros2_stl_eval', 'turtlesim_adapter', '--ros-args',
                 '-r', '__node:=adapter_turtle1',
                 '-r', '/stl_input:=/turtle1/stl_input'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
            ))
            procs.append(subprocess.Popen(
                ['ros2', 'run', 'ros2_stl_eval', 'turtlesim_adapter', '--ros-args',
                 '-r', '__node:=adapter_turtle2',
                 '-r', '/turtle1/pose:=/turtle2/pose',
                 '-r', '/stl_input:=/turtle2/stl_input'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
            ))
            time.sleep(DRIVER_BOOT_DELAY)

            # 5. Start single fused C++ Monitor watching both turtle1 and turtle2
            with open(log_file, 'w') as lf:
                procs.append(subprocess.Popen(
                    ['ros2', 'run', 'ros2_stl_eval', 'generic_stl_monitor', '--ros-args',
                     '-r', '__node:=stl_monitor_node',
                     '-p', f'formula_file:={self.expanded_formula_file}',
                     '-p', 'metrics_topic:=/stl_metrics',
                     '-p', 'input_topics.turtle1.topic:=/turtle1/stl_input',
                     '-p', f'input_topics.turtle1.signal_names:={sigs_1}',
                     '-p', 'input_topics.turtle2.topic:=/turtle2/stl_input',
                     '-p', f'input_topics.turtle2.signal_names:={sigs_2}',
                     '-p', f'phi_names:={phi_pair}',
                     '-p', f'phi_lookaheads:={lookahead_pair}',
                     '-p', f'publish_rate:={float(exp["publish_rate"]):.1f}',
                     '-p', 'bench_log_interval:=1'],
                    stdout=lf, stderr=lf
                ))

            time.sleep(actual_duration)

        finally:
            for p in reversed(procs):
                try:
                    p.terminate()
                except Exception:
                    pass
            self._kill_all()

        return self._parse_log(log_file, exp, duration=actual_duration)

    def _kill_all(self):
        for name in ['generic_stl_monitor', 'turtlesim_adapter', 'odom_driver', 'turtlesim_node']:
            subprocess.run(['pkill', '-f', name], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(1.5)

    def _parse_log(self, log_file: Path, exp: dict, duration: float):
        latencies = []
        if not log_file.exists():
            print(f'         [WARN] Log file missing: {log_file.name}')
            return None

        with open(log_file, 'r') as f:
            for line in f:
                if 'latency=' not in line:
                    continue
                try:
                    latencies.append(float(line.split('latency=')[1].split('ms')[0]))
                except (IndexError, ValueError):
                    continue

        if len(latencies) < 20:
            print(f'         [WARN] monitor1: only {len(latencies)} evaluations parsed — skipping')
            return None

        sorted_lat = sorted(latencies)
        n = len(latencies)
        return {
            'formula': exp['formula'],
            'window_s': exp['window'],
            'publish_rate_hz': exp['publish_rate'],
            'monitor_id': 1,
            'num_monitors': 1,
            'latency_mean_ms': statistics.mean(latencies),
            'latency_min_ms': min(latencies),
            'latency_max_ms': max(latencies),
            'latency_stdev_ms': statistics.stdev(latencies) if n > 1 else 0.0,
            'latency_p95_ms': sorted_lat[int(n * 0.95)],
            'latency_p99_ms': sorted_lat[min(int(n * 0.99), n - 1)],
            'eval_count': n,
            'duration_s': duration,
        }

    def _save_results(self):
        if not self.results:
            return
        fieldnames = [
            'formula', 'window_s', 'publish_rate_hz', 'monitor_id', 'num_monitors',
            'latency_mean_ms', 'latency_min_ms', 'latency_max_ms', 'latency_stdev_ms',
            'latency_p95_ms', 'latency_p99_ms', 'eval_count', 'duration_s',
        ]
        with open(self.csv_path, 'w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(self.results)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--formula-file', required=True)
    parser.add_argument('--output', default='benchmark_results')
    parser.add_argument('--signals', default='x,y,v',
                        help='Comma-separated 3 signal names matching your .stl file (default: x,y,v)')
    parser.add_argument('--quick', action='store_true')
    args = parser.parse_args()

    sig_list = [s.strip() for s in args.signals.split(',') if s.strip()]
    runner = CppCentralizedBenchmarkRunner(args.formula_file, args.output, sig_list, args.quick)
    runner.run_all()


if __name__ == '__main__':
    main()