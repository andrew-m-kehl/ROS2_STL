#!/usr/bin/env python3
"""
Decentralized STL Monitor Benchmark — 2x Turtles, 2x C++ Generic Node pipelines.
"""

import argparse
import csv
import os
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


class CppDecentralizedBenchmarkRunner:
    def __init__(self, formula_file: str, output_dir: str, signal_names: list[str], quick: bool = False):
        if not os.path.isfile(formula_file):
            raise FileNotFoundError(f'Formula file not found: {formula_file}')
        self.formula_file = str(Path(formula_file).resolve())
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.signal_names = signal_names
        self.quick = quick

        self.formulas = ['phi'] if quick else FORMULAS
        self.windows = [2.0] if quick else WINDOWS
        self.rates = [62.0] if quick else PUBLISH_RATES

        self.results = []
        self.run_id = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.csv_path = self.output_dir / f'cpp_decentralized_benchmark_{self.run_id}.csv'

    def run_all(self):
        experiments = [
            {'formula': f, 'window': w, 'publish_rate': r, 'repeat': rep}
            for f in self.formulas
            for w in self.windows
            for r in self.rates
            for rep in range(1, REPEATS + 1)
        ]

        total = len(experiments)
        print(f'\n{"=" * 60}')
        print('  Decentralized STL Monitor Benchmark (C++ generic_stl_monitor)')
        print('  Monitors : 2 (turtle1 + turtle2, same turtlesim window)')
        print(f'  Signals  : {self.signal_names}')
        print(f'  Total    : {total} experiments  ({total * 2} monitor rows)')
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
            rows = self._run_experiment(exp)
            if rows:
                self.results.extend(rows)
                self._save_results()
                for row in rows:
                    print(
                        f'         monitor{row["monitor_id"]}: '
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

        log1 = self.output_dir / f'cpp_dec_monitor1_{tag}.txt'
        log2 = self.output_dir / f'cpp_dec_monitor2_{tag}.txt'
        sig_list_str = str(self.signal_names)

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

            # 5. Start C++ Monitor 1 -> turtle1
            with open(log1, 'w') as lf1:
                procs.append(subprocess.Popen(
                    ['ros2', 'run', 'ros2_stl_eval', 'generic_stl_monitor', '--ros-args',
                     '-r', '__node:=monitor1',
                     '-p', f'formula_file:={self.formula_file}',
                     '-p', 'metrics_topic:=/turtle1/stl_metrics',
                     '-p', 'input_topics.turtle1.topic:=/turtle1/stl_input',
                     '-p', f'input_topics.turtle1.signal_names:={sig_list_str}',
                     '-p', f'phi_names:=["{exp["formula"]}"]',
                     '-p', f'phi_lookaheads:=[{float(exp["window"]):.1f}]',
                     '-p', f'publish_rate:={float(exp["publish_rate"]):.1f}',
                     '-p', 'bench_log_interval:=1'],
                    stdout=lf1, stderr=lf1
                ))

            # 6. Start C++ Monitor 2 -> turtle2
            with open(log2, 'w') as lf2:
                procs.append(subprocess.Popen(
                    ['ros2', 'run', 'ros2_stl_eval', 'generic_stl_monitor', '--ros-args',
                     '-r', '__node:=monitor2',
                     '-p', f'formula_file:={self.formula_file}',
                     '-p', 'metrics_topic:=/turtle2/stl_metrics',
                     '-p', 'input_topics.turtle2.topic:=/turtle2/stl_input',
                     '-p', f'input_topics.turtle2.signal_names:={sig_list_str}',
                     '-p', f'phi_names:=["{exp["formula"]}"]',
                     '-p', f'phi_lookaheads:=[{float(exp["window"]):.1f}]',
                     '-p', f'publish_rate:={float(exp["publish_rate"]):.1f}',
                     '-p', 'bench_log_interval:=1'],
                    stdout=lf2, stderr=lf2
                ))

            time.sleep(actual_duration)

        finally:
            for p in reversed(procs):
                try:
                    p.terminate()
                except Exception:
                    pass
            self._kill_all()

        row1 = self._parse_log(log1, exp, monitor_id=1, duration=actual_duration)
        row2 = self._parse_log(log2, exp, monitor_id=2, duration=actual_duration)
        rows = [r for r in [row1, row2] if r is not None]
        return rows if rows else None

    def _kill_all(self):
        for name in ['generic_stl_monitor', 'turtlesim_adapter', 'odom_driver', 'turtlesim_node']:
            subprocess.run(['pkill', '-f', name], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(1.5)

    def _parse_log(self, log_file: Path, exp: dict, monitor_id: int, duration: float):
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
            print(f'         [WARN] monitor{monitor_id}: only {len(latencies)} evaluations parsed — skipping')
            return None

        sorted_lat = sorted(latencies)
        n = len(latencies)
        return {
            'formula': exp['formula'],
            'window_s': exp['window'],
            'publish_rate_hz': exp['publish_rate'],
            'monitor_id': monitor_id,
            'num_monitors': 2,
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
    runner = CppDecentralizedBenchmarkRunner(args.formula_file, args.output, sig_list, args.quick)
    runner.run_all()


if __name__ == '__main__':
    main()