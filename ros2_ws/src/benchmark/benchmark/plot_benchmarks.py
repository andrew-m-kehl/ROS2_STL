#!/usr/bin/env python3
"""
Plot and compare STL monitor benchmark CSVs across three dimensions:
  1. Python vs. C++ (Single-Node)
  2. C++ Single-Node vs. C++ Decentralized (2 concurrent monitors)
  3. C++ Decentralized vs. C++ Centralized (fused multi-turtle monitor)

Usage:
    python3 plot_benchmarks.py \
    --py-single ./benchmark_results/py_benchmark.csv \
    --cpp-single ./benchmark_results/cpp_benchmark.csv \
    --cpp-dec ./benchmark_results/cpp_decentralized_benchmark.csv \
    --cpp-cent ./benchmark_results/cpp_centralized_benchmark.csv \
    --out-dir benchmark_plots
"""

import argparse
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt


REALTIME_BUDGET_MS = 1000.0 / 62.5  # 16.0 ms period at 62.5 Hz turtlesim rate


def load_and_aggregate(csv_path: str | None, target_rate: float = 62.0) -> pd.DataFrame | None:
    if not csv_path:
        return None
    path = Path(csv_path)
    if not path.is_file():
        print(f"[WARN] File not found, skipping: {path}")
        return None

    df = pd.read_csv(path)
    if "publish_rate_hz" in df.columns and (df["publish_rate_hz"] == target_rate).any():
        df = df[df["publish_rate_hz"] == target_rate].copy()

    # Compute achieved evaluation rate (post-warmup active window)
    active_s = (df["duration_s"] - df["window_s"]).clip(lower=1.0)
    df["achieved_hz"] = df["eval_count"] / active_s

    # Group across repeats and across monitor_id (taking worst-case tail latency across monitors)
    agg = (
        df.groupby(["formula", "window_s"], as_index=False)
        .agg(
            mean_ms=("latency_mean_ms", "mean"),
            std_ms=("latency_stdev_ms", "mean"),
            p95_ms=("latency_p95_ms", "max"),
            p99_ms=("latency_p99_ms", "max"),
            eval_count=("eval_count", "mean"),
            achieved_hz=("achieved_hz", "mean"),
        )
        .sort_values(["formula", "window_s"])
    )
    return agg


def plot_py_vs_cpp(py_df: pd.DataFrame, cpp_df: pd.DataFrame, out_dir: Path) -> None:
    merged = pd.merge(py_df, cpp_df, on=["formula", "window_s"], suffixes=("_py", "_cpp"))
    if merged.empty:
        print("[WARN] No overlapping (formula, window_s) rows for Python vs. C++.")
        return

    # Pick largest shared window for formula complexity comparison
    target_w = merged["window_s"].max()
    sub = merged[merged["window_s"] == target_w].copy()
    sub["speedup_mean"] = sub["mean_ms_py"] / sub["mean_ms_cpp"].clip(lower=1e-6)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5))

    # Panel A: Formula complexity at max shared window (log scale)
    x = np.arange(len(sub))
    width = 0.36
    b1 = ax1.bar(x - width / 2, sub["mean_ms_py"], width, label="Python (mean)", color="#d95f02")
    b2 = ax1.bar(x + width / 2, sub["mean_ms_cpp"], width, label="C++ (mean)", color="#1b9e77")

    # Overlay P95 markers
    ax1.scatter(x - width / 2, sub["p95_ms_py"], color="#7f2704", zorder=5, label="Python P95")
    ax1.scatter(x + width / 2, sub["p95_ms_cpp"], color="#00441b", zorder=5, label="C++ P95")

    for idx, row in enumerate(sub.itertuples()):
        ax1.annotate(
            f"{row.speedup_mean:.1f}x",
            xy=(x[idx] + width / 2, row.mean_ms_cpp),
            xytext=(0, 6),
            textcoords="offset points",
            ha="center",
            fontsize=8.5,
            fontweight="bold",
            color="#00441b",
        )

    ax1.set_yscale("log")
    ax1.axhline(REALTIME_BUDGET_MS, color="crimson", linestyle="--", linewidth=1, label="16 ms budget (62.5 Hz)")
    ax1.set_xticks(x)
    ax1.set_xticklabels(sub["formula"], rotation=20, ha="right")
    ax1.set_ylabel("Latency (ms, log scale)")
    ax1.set_title(f"Python vs. C++ by Formula (W = {target_w:.0f}s)")
    ax1.grid(True, which="both", linestyle=":", alpha=0.5)
    ax1.legend(fontsize=8)

    # Panel B: Window scaling across shared windows (averaged across shared formulas)
    win_agg = merged.groupby("window_s", as_index=False).agg(
        py_mean=("mean_ms_py", "mean"),
        py_p95=("p95_ms_py", "mean"),
        cpp_mean=("mean_ms_cpp", "mean"),
        cpp_p95=("p95_ms_cpp", "mean"),
    )
    ax2.plot(win_agg["window_s"], win_agg["py_mean"], "o-", color="#d95f02", label="Python Mean")
    ax2.plot(win_agg["window_s"], win_agg["py_p95"], "s--", color="#d95f02", alpha=0.65, label="Python P95")
    ax2.plot(win_agg["window_s"], win_agg["cpp_mean"], "o-", color="#1b9e77", label="C++ Mean")
    ax2.plot(win_agg["window_s"], win_agg["cpp_p95"], "s--", color="#1b9e77", alpha=0.65, label="C++ P95")

    ax2.set_yscale("log")
    ax2.set_xlabel("Lookahead Window W (seconds)")
    ax2.set_ylabel("Latency (ms, log scale)")
    ax2.set_title("Window Scaling: Python vs. C++")
    ax2.grid(True, which="both", linestyle=":", alpha=0.5)
    ax2.legend(fontsize=8)

    fig.tight_layout()
    out_file = out_dir / "1_python_vs_cpp_single.png"
    fig.savefig(out_file, dpi=300)
    plt.close(fig)
    print(f"[SAVED] {out_file}")


def plot_cpp_single_vs_dec(single_df: pd.DataFrame, dec_df: pd.DataFrame, out_dir: Path) -> None:
    merged = pd.merge(single_df, dec_df, on=["formula", "window_s"], suffixes=("_single", "_dec"))
    if merged.empty:
        print("[WARN] No overlapping (formula, window_s) rows for C++ Single vs. Decentralized.")
        return

    merged["label"] = merged["formula"] + "\nW=" + merged["window_s"].astype(int).astype(str) + "s"
    merged["pct_overhead"] = (
        (merged["mean_ms_dec"] - merged["mean_ms_single"]) / merged["mean_ms_single"].clip(lower=1e-6)
    ) * 100.0

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 7), gridspec_kw={"height_ratios": [2.2, 1]})
    x = np.arange(len(merged))
    width = 0.36

    ax1.bar(x - width / 2, merged["mean_ms_single"], width, label="C++ Single (mean)", color="#2b8cbe")
    ax1.bar(x + width / 2, merged["mean_ms_dec"], width, label="C++ Decentralized 2-Node (mean)", color="#e34a33")
    ax1.scatter(x - width / 2, merged["p95_ms_single"], color="#084081", zorder=5, label="Single P95")
    ax1.scatter(x + width / 2, merged["p95_ms_dec"], color="#7f0000", zorder=5, label="Decentralized P95")

    ax1.set_ylabel("Latency (ms)")
    ax1.set_title("C++ Single-Node vs. C++ Decentralized (2 Concurrent Monitors)")
    ax1.set_xticks(x)
    ax1.set_xticklabels([])
    ax1.grid(True, axis="y", linestyle=":", alpha=0.6)
    ax1.legend(fontsize=8.5)

    # Bottom subplot: Relative contention overhead (%)
    colors = ["#e34a33" if v > 0 else "#31a354" for v in merged["pct_overhead"]]
    ax2.bar(x, merged["pct_overhead"], width=0.5, color=colors)
    ax2.axhline(0, color="black", linewidth=0.8)
    ax2.set_ylabel("Mean Latency\nInflation (%)")
    ax2.set_xticks(x)
    ax2.set_xticklabels(merged["label"], fontsize=8.5)
    ax2.grid(True, axis="y", linestyle=":", alpha=0.6)

    fig.tight_layout()
    out_file = out_dir / "2_cpp_single_vs_decentralized.png"
    fig.savefig(out_file, dpi=300)
    plt.close(fig)
    print(f"[SAVED] {out_file}")


def plot_cpp_dec_vs_cent(dec_df: pd.DataFrame, cent_df: pd.DataFrame, out_dir: Path) -> None:
    # Aggregate by window_s so relational formulas (e.g. safe_1_2) compare cleanly against decentralized runs
    dec_w = dec_df.groupby("window_s", as_index=False).agg(
        mean_ms=("mean_ms", "mean"),
        p95_ms=("p95_ms", "max"),
        p99_ms=("p99_ms", "max"),
        achieved_hz=("achieved_hz", "mean"),
    )
    cent_w = cent_df.groupby("window_s", as_index=False).agg(
        mean_ms=("mean_ms", "mean"),
        p95_ms=("p95_ms", "max"),
        p99_ms=("p99_ms", "max"),
        achieved_hz=("achieved_hz", "mean"),
    )
    merged = pd.merge(dec_w, cent_w, on="window_s", suffixes=("_dec", "_cent"))
    if merged.empty:
        print("[WARN] No overlapping window_s rows for C++ Decentralized vs. Centralized.")
        return

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 4.8))
    x = np.arange(len(merged))
    width = 0.35

    # Panel A: Mean & P99 Latency
    ax1.bar(x - width / 2, merged["mean_ms_dec"], width, label="Decentralized Mean (2 procs)", color="#e34a33")
    ax1.bar(x + width / 2, merged["mean_ms_cent"], width, label="Centralized Mean (1 fused proc)", color="#1b9e77")
    ax1.scatter(x - width / 2, merged["p99_ms_dec"], color="#7f0000", zorder=5, label="Decentralized P99")
    ax1.scatter(x + width / 2, merged["p99_ms_cent"], color="#00441b", zorder=5, label="Centralized P99")

    ax1.set_xticks(x)
    ax1.set_xticklabels([f"W={int(w)}s" for w in merged["window_s"]])
    ax1.set_ylabel("Latency (ms)")
    ax1.set_title("Multi-Robot Latency: Decentralized vs. Centralized C++")
    ax1.grid(True, axis="y", linestyle=":", alpha=0.6)
    ax1.legend(fontsize=8)

    # Panel B: Effective Evaluation Throughput (Hz)
    ax2.bar(x - width / 2, merged["achieved_hz_dec"], width, label="Decentralized (per monitor)", color="#e34a33")
    ax2.bar(x + width / 2, merged["achieved_hz_cent"], width, label="Centralized (fused monitor)", color="#1b9e77")
    ax2.axhline(62.5, color="gray", linestyle="--", linewidth=1, label="Turtlesim 62.5 Hz ceiling")
    ax2.set_xticks(x)
    ax2.set_xticklabels([f"W={int(w)}s" for w in merged["window_s"]])
    ax2.set_ylabel("Achieved Evaluation Rate (Hz)")
    ax2.set_title("Sustained Evaluation Throughput")
    ax2.grid(True, axis="y", linestyle=":", alpha=0.6)
    ax2.legend(fontsize=8)

    fig.tight_layout()
    out_file = out_dir / "3_cpp_decentralized_vs_centralized.png"
    fig.savefig(out_file, dpi=300)
    plt.close(fig)
    print(f"[SAVED] {out_file}")


def main():
    parser = argparse.ArgumentParser(description="Plot STL monitor benchmark comparisons.")
    parser.add_argument("--py-single", help="CSV from Tatiana's Python single-node runner")
    parser.add_argument("--cpp-single", help="CSV from cpp_single_benchmark_runner.py")
    parser.add_argument("--cpp-dec", help="CSV from cpp_decentralized_benchmark_runner.py")
    parser.add_argument("--cpp-cent", help="CSV from centralized C++ multi-turtle runner")
    parser.add_argument("--rate", type=float, default=62.0, help="Publish rate filter (default: 62.0)")
    parser.add_argument("--out-dir", default="benchmark_plots", help="Output directory for PNG charts")
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    py_df = load_and_aggregate(args.py_single, args.rate)
    cpp_single_df = load_and_aggregate(args.cpp_single, args.rate)
    cpp_dec_df = load_and_aggregate(args.cpp_dec, args.rate)
    cpp_cent_df = load_and_aggregate(args.cpp_cent, args.rate)

    if py_df is not None and cpp_single_df is not None:
        plot_py_vs_cpp(py_df, cpp_single_df, out_dir)
    if cpp_single_df is not None and cpp_dec_df is not None:
        plot_cpp_single_vs_dec(cpp_single_df, cpp_dec_df, out_dir)
    if cpp_dec_df is not None and cpp_cent_df is not None:
        plot_cpp_dec_vs_cent(cpp_dec_df, cpp_cent_df, out_dir)


if __name__ == "__main__":
    main()