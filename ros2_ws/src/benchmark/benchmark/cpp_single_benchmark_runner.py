#!/usr/bin/env python3
"""
Automated STL Monitor Benchmarking Script (C++ generic_stl_monitor Version)
"""

import argparse
import csv
import subprocess
import time
from datetime import datetime
from pathlib import Path

FORMULAS = [
    'phi',
    'phi_safe_move',
    'phi_n2',
    'phi_n3',
    'phi_n10',
]

WINDOWS = [2.0, 4.0, 8.0, 16.0, 32.0]
PUBLISH_RATES = [62.0, 102.0, 142.0]
REPEATS = 3
EXPERIMENT_DURATION = 40

QUICK_FORMULAS = ['phi', 'phi_n2']
QUICK_WINDOWS = [2.0, 8.0]
QUICK_RATES = [62.0]
QUICK_REPEATS = 1


class CppBenchmarkRunner:
    def __init__(self, formula_file: str, output_dir: str,
                 signal_names: list[str], quick: bool = False,
                 duration: int = EXPERIMENT_DURATION):
        self.formula_file = str(Path(formula_file).resolve())
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.signal_names = signal_names
        self.quick = quick
        self.duration = duration

        self.formulas = QUICK_FORMULAS if quick else FORMULAS
        self.windows = QUICK_WINDOWS if quick else WINDOWS
        self.rates = QUICK_RATES if quick else PUBLISH_RATES
        self.repeats = QUICK_REPEATS if quick else REPEATS

        self.results = []
        self.run_id = datetime.now().strftime('%Y%m%d_%H%M%S')

    def run_all(self):
        experiments = [
            {
                'formula': formula,
                'window': window,
                'publish_rate': rate,
                'repeat': repeat,
            }
            for formula in self.formulas
            for window in self.windows
            for rate in self.rates
            for repeat in range(1, self.repeats + 1)
        ]
        total = len(experiments)
        est_min = sum(max(self.duration, e['window'] + 15) + 8 for e in experiments) / 60

        print(f'\n{"=" * 60}')
        print('  STL Monitor Benchmark (C++ generic_stl_monitor)')
        print(f'  Mode         : {"QUICK" if self.quick else "FULL"}')
        print(f'  Signals      : {self.signal_names}')
        print(f'  Total exps   : {total}')
        print(f'  Est. time    : {est_min:.1f} min')
        print(f'{"=" * 60}\n')

        for i, exp in enumerate(experiments, 1):
            print(f'[{i}/{total}] formula={exp["formula"]:15s} '
                  f'window={exp["window"]:5.1f}s  '
                  f'rate={exp["publish_rate"]}Hz | rep={exp["repeat"]}')

            result = self._run_experiment(exp)
            if result:
                self.results.append(result)
                self._save_results()
                print(f'  -> mean={result["latency_mean_ms"]:.4f}ms  '
                      f'p95={result["latency_p95_ms"]:.4f}ms  '
                      f'evals={result["eval_count"]}')
            else:
                print('  -> FAILED or no data recorded')
            print()

        self._save_results()
        print(f'BENCHMARK COMPLETE — {len(self.results)} experiments recorded')

    def _run_experiment(self, exp: dict) -> dict | None:
        log_file = self.output_dir / (
            f'cpp_log_{self.run_id}_{exp["formula"]}_'
            f'w{exp["window"]}_r{exp["publish_rate"]}_rep{exp["repeat"]}.txt'
        )
        actual_duration = max(self.duration, exp['window'] + 15)
        procs = []

        try:
            self._kill_leftover_ros_nodes()

            # 1. Turtlesim
            procs.append(subprocess.Popen(
                ['ros2', 'run', 'turtlesim', 'turtlesim_node'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
            ))
            time.sleep(2.5)

            # 2. Odom Driver (CCW Square)
            procs.append(subprocess.Popen(
                ['ros2', 'run', 'driver', 'odom_driver', '--ros-args',
                 '-r', '__node:=odom_driver_turtle1',
                 '-p', 'waypoints_x:=[2.0, 8.0, 8.0, 2.0]',
                 '-p', 'waypoints_y:=[2.0, 2.0, 8.0, 8.0]',
                 '-p', 'speed_multiplier:=1.5'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
            ))

            # 3. Turtlesim Adapter -> /turtle1/stl_input
            procs.append(subprocess.Popen(
                ['ros2', 'run', 'ros2_stl_eval', 'turtlesim_adapter', '--ros-args',
                 '-r', '__node:=adapter_turtle1',
                 '-r', '/stl_input:=/turtle1/stl_input'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
            ))
            time.sleep(1.5)

            # 4. C++ Generic STL Monitor
            sig_list_str = str(self.signal_names)
            with open(log_file, 'w') as lf:
                procs.append(subprocess.Popen(
                    ['ros2', 'run', 'ros2_stl_eval', 'generic_stl_monitor', '--ros-args',
                     '-r', '__node:=stl_monitor_node',
                     '-p', f'formula_file:={self.formula_file}',
                     '-p', 'metrics_topic:=/stl_metrics',
                     '-p', 'input_topics.turtle1.topic:=/turtle1/stl_input',
                     '-p', f'input_topics.turtle1.signal_names:={sig_list_str}',
                     '-p', f'phi_names:=["{exp["formula"]}"]',
                     '-p', f'phi_lookaheads:=[{float(exp["window"]):.1f}]',
                     '-p', f'publish_rate:={float(exp["publish_rate"]):.1f}',
                     '-p', 'bench_log_interval:=1'],
                    stdout=lf, stderr=lf
                ))

            print(f'  Running for {actual_duration}s...', end='', flush=True)
            time.sleep(actual_duration)
            print(' done.')

        except KeyboardInterrupt:
            print('\n  Interrupted by user...')
            raise
        finally:
            for p in reversed(procs):
                p.terminate()
                try:
                    p.wait(timeout=5)
                except Exception:
                    p.kill()
            self._kill_leftover_ros_nodes()
            time.sleep(1.0)

        return self._parse_log(log_file, exp, actual_duration)

    def _kill_leftover_ros_nodes(self):
        for name in ['generic_stl_monitor', 'turtlesim_adapter', 'odom_driver', 'turtlesim_node']:
            subprocess.run(['pkill', '-f', name], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def _parse_log(self, log_file: Path, exp: dict, duration: float) -> dict | None:
        latencies = []
        sample_counts = []

        if not log_file.exists():
            return None

        with open(log_file, 'r') as f:
            for line in f:
                if 'latency=' in line and 'ms' in line:
                    try:
                        latencies.append(float(line.split('latency=')[1].split('ms')[0]))
                    except Exception:
                        continue
                if 'samples=' in line:
                    try:
                        sample_counts.append(int(line.split('samples=')[1].split()[0]))
                    except Exception:
                        continue

        if len(latencies) < 5:
            return None

        n = len(latencies)
        s = sorted(latencies)
        mean = sum(latencies) / n
        stdev = (sum((x - mean) ** 2 for x in latencies) / (n - 1)) ** 0.5 if n > 1 else 0.0

        return {
            'formula': exp['formula'],
            'window_s': exp['window'],
            'publish_rate_hz': exp['publish_rate'],
            'latency_mean_ms': mean,
            'latency_min_ms': min(latencies),
            'latency_max_ms': max(latencies),
            'latency_stdev_ms': stdev,
            'latency_p95_ms': s[int(n * 0.95)],
            'latency_p99_ms': s[min(int(n * 0.99), n - 1)],
            'eval_count': n,
            'max_samples': max(sample_counts) if sample_counts else 0,
            'duration_s': duration,
        }

    def _save_results(self):
        if not self.results:
            return
        csv_path = self.output_dir / f'cpp_benchmark_{self.run_id}.csv'
        with open(csv_path, 'w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=self.results[0].keys())
            writer.writeheader()
            writer.writerows(self.results)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--formula-file', required=True)
    parser.add_argument('--output', default='benchmark_results')
    parser.add_argument('--signals', default='x,y,v',
                        help='Comma-separated 3 signal names matching your .stl file (default: x,y,v)')
    parser.add_argument('--quick', action='store_true')
    parser.add_argument('--duration', type=int, default=EXPERIMENT_DURATION)
    args = parser.parse_args()

    sig_list = [s.strip() for s in args.signals.split(',') if s.strip()]
    runner = CppBenchmarkRunner(args.formula_file, args.output, sig_list, args.quick, args.duration)
    runner.run_all()


if __name__ == '__main__':
    main()