import argparse
import os
import sys
from typing import Dict, List

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from experiments.analyze_experiments import (
    DEADLINE_MS,
    EXP1_VARIANTS,
    WARMUP_CYCLES,
    analyze_all,
    discover_runs,
)


def _save_fig(fig: plt.Figure, fig_dir: str, stem: str) -> None:
    os.makedirs(fig_dir, exist_ok=True)
    fig.savefig(os.path.join(fig_dir, f"{stem}.pdf"), bbox_inches="tight")
    fig.savefig(os.path.join(fig_dir, f"{stem}.png"), dpi=300, bbox_inches="tight")
    plt.close(fig)


def _boxplot_with_jitter(ax: plt.Axes, groups: List[List[float]], labels: List[str], title: str, ylabel: str) -> None:
    rng = np.random.default_rng(42)
    valid_data = [g if len(g) > 0 else [0.0] for g in groups]
    bp = ax.boxplot(valid_data, labels=labels, patch_artist=True, widths=0.5)
    colors = ["#95a5a6", "#3498db", "#e67e22", "#2ecc71"]
    for patch, color in zip(bp["boxes"], colors[:len(valid_data)]):
        patch.set_facecolor(color)
        patch.set_alpha(0.45)

    for idx, vals in enumerate(groups, start=1):
        if not vals:
            continue
        x_jitter = idx + rng.uniform(-0.12, 0.12, size=len(vals))
        ax.scatter(x_jitter, vals, color="#2c3e50", s=18, alpha=0.85, zorder=3)

    ax.set_title(title, fontsize=10, fontweight="bold")
    ax.set_ylabel(ylabel, fontsize=9)
    ax.grid(axis="y", linestyle="--", alpha=0.35)


def plot_exp1_ablation(exp1_by_var: Dict[str, List[Dict[str, float]]], fig_dir: str) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(10, 7.5))
    panels = [
        (axes[0, 0], "pass_rate_pct", "(a) Passes Completados (%)", "Taxa (%)"),
        (axes[0, 1], "open_shot_pct", "(b) Chutes em Janela Aberta (%)", "Taxa (%)"),
        (axes[1, 0], "mean_retention_s", "(c) Tempo Médio de Retenção (s)", "Segundos (s)"),
        (axes[1, 1], "possession_pct", "(d) Posse de Bola (%)", "Posse (%)"),
    ]
    for ax, key, title, ylabel in panels:
        groups = [[m[key] for m in exp1_by_var[v]] for v in EXP1_VARIANTS]
        _boxplot_with_jitter(ax, groups, EXP1_VARIANTS, title, ylabel)

    fig.tight_layout()
    _save_fig(fig, fig_dir, "fig_exp1_ablation")


def plot_exp2_maestro_freespace(
    exp2a_groups: Dict[str, List[float]],
    exp2b_groups: Dict[str, Dict[str, List[float]]],
    fig_dir: str,
) -> None:
    fig, axes = plt.subplots(1, 3, figsize=(12, 4.2))
    _boxplot_with_jitter(
        axes[0],
        [exp2a_groups["maestro_on"], exp2a_groups["maestro_off"]],
        ["Maestro ON", "Maestro OFF"],
        "(a) Estabilidade do Maestro",
        "Trocas de papel / s",
    )
    _boxplot_with_jitter(
        axes[1],
        [exp2b_groups["freespace_on"]["dist"], exp2b_groups["freespace_off"]["dist"]],
        ["Free-Space", "Âncoras Fixas"],
        "(b) Distância ao Marcador",
        "Distância mínima (m)",
    )
    _boxplot_with_jitter(
        axes[2],
        [exp2b_groups["freespace_on"]["open_pass"], exp2b_groups["freespace_off"]["open_pass"]],
        ["Free-Space", "Âncoras Fixas"],
        "(c) Linha de Passe Aberta",
        "Frames em posse (%)",
    )
    fig.tight_layout()
    _save_fig(fig, fig_dir, "fig_exp2_maestro_freespace")


def plot_exp3_latency(data_dir: str, exp3_summary: Dict[str, Dict[str, float]], fig_dir: str) -> None:
    exp3_runs = discover_runs(os.path.join(data_dir, "exp3"))
    totals: List[float] = []
    for run in exp3_runs:
        cycles = run["cycles"]
        trimmed = cycles[WARMUP_CYCLES:] if len(cycles) > WARMUP_CYCLES else cycles
        for c in trimmed:
            totals.append(float(c.get("total_cycle_ms", 0.0)))

    fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.5))

    # (a) ECDF
    ax0 = axes[0]
    if totals:
        sorted_vals = np.sort(np.asarray(totals, dtype=float))
        y_ecdf = np.arange(1, len(sorted_vals) + 1) / float(len(sorted_vals))
        ax0.plot(sorted_vals, y_ecdf, color="#2980b9", linewidth=2.0, label="ECDF Total do Ciclo")
    ax0.axvline(DEADLINE_MS, color="#e74c3c", linestyle="--", linewidth=1.8, label="Limite 60 Hz (16,67 ms)")
    ax0.set_title("(a) ECDF da Latência Total do Ciclo", fontsize=10, fontweight="bold")
    ax0.set_xlabel("Latência (ms)", fontsize=9)
    ax0.set_ylabel("Probabilidade Acumulada", fontsize=9)
    ax0.grid(True, linestyle="--", alpha=0.35)
    ax0.legend(loc="lower right", fontsize=8)

    # (b) Horizontal bars per module: Median + p95
    ax1 = axes[1]
    if exp3_summary:
        labels = list(exp3_summary.keys())
        medians = [exp3_summary[k]["median"] for k in labels]
        p95s = [exp3_summary[k]["p95"] for k in labels]
        y_pos = np.arange(len(labels))
        ax1.barh(y_pos, p95s, color="#bdc3c7", height=0.55, label="p95 (ms)")
        ax1.barh(y_pos, medians, color="#2ecc71", height=0.55, label="Mediana (ms)")
        ax1.set_yticks(y_pos)
        ax1.set_yticklabels(labels, fontsize=8)
        ax1.invert_yaxis()
        ax1.axvline(DEADLINE_MS, color="#e74c3c", linestyle="--", linewidth=1.5)
        ax1.legend(loc="lower right", fontsize=8)
    ax1.set_title("(b) Orçamento por Módulo (Mediana vs. p95)", fontsize=10, fontweight="bold")
    ax1.set_xlabel("Latência (ms)", fontsize=9)
    ax1.grid(axis="x", linestyle="--", alpha=0.35)

    fig.tight_layout()
    _save_fig(fig, fig_dir, "fig_exp3_latency_cdf")


def plot_all(data_dir: str, out_dir: str) -> None:
    analysis = analyze_all(data_dir, out_dir)
    fig_dir = os.path.join(out_dir, "figures")
    plot_exp1_ablation(analysis["exp1_by_var"], fig_dir)
    plot_exp2_maestro_freespace(analysis["exp2a_groups"], analysis["exp2b_groups"], fig_dir)
    plot_exp3_latency(data_dir, analysis["exp3_summary"], fig_dir)


def main() -> None:
    parser = argparse.ArgumentParser(description="Publication-grade figure exporter for Experiments 1-3.")
    parser.add_argument("--data-dir", default=os.path.join("experiments", "data"))
    parser.add_argument("--out-dir", default=os.path.join("experiments", "results"))
    args = parser.parse_args()
    plot_all(args.data_dir, args.out_dir)
    print(f"[Plot] Figures saved to {os.path.join(args.out_dir, 'figures')}")


if __name__ == "__main__":
    main()
