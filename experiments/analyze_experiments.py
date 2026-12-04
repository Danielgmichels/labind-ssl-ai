import argparse
import csv
import glob
import json
import math
import os
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

try:
    from scipy import stats as scipy_stats
    HAS_SCIPY = True
except ImportError:
    scipy_stats = None
    HAS_SCIPY = False


DEADLINE_MS = 16.67
WARMUP_CYCLES = 500
EXP1_VARIANTS = ["V1", "V2", "V2B", "V3"]


def _load_csv_rows(path: str) -> List[Dict[str, str]]:
    if not os.path.exists(path):
        return []
    with open(path, "r", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def _load_json(path: str) -> Dict[str, Any]:
    if not os.path.exists(path):
        return {}
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def discover_runs(sub_dir: str) -> List[Dict[str, Any]]:
    """Discover all (metadata, cycles, events) runs inside `sub_dir`."""
    if not os.path.isdir(sub_dir):
        return []
    runs = []
    for meta_path in sorted(glob.glob(os.path.join(sub_dir, "metadata_*.json"))):
        run_id = os.path.basename(meta_path)[len("metadata_"):-len(".json")]
        cycles_path = os.path.join(sub_dir, f"cycles_{run_id}.csv")
        events_path = os.path.join(sub_dir, f"events_{run_id}.csv")
        if not os.path.exists(cycles_path):
            continue
        runs.append({
            "run_id": run_id,
            "metadata": _load_json(meta_path),
            "cycles": _load_csv_rows(cycles_path),
            "events": _load_csv_rows(events_path),
        })
    return runs


def holm_bonferroni(p_values: List[float]) -> List[float]:
    """Apply Holm-Bonferroni step-down correction to a list of p-values."""
    m = len(p_values)
    if m == 0:
        return []
    indexed = sorted(enumerate(p_values), key=lambda x: x[1])
    adjusted = [0.0] * m
    running_max = 0.0
    for rank, (orig_idx, p) in enumerate(indexed):
        adj = min(1.0, p * (m - rank))
        running_max = max(running_max, adj)
        adjusted[orig_idx] = running_max
    return adjusted


def bootstrap_ci(values: List[float], stat_fn=np.median, n_boot: int = 2000, seed: int = 42) -> Tuple[float, float]:
    """Compute 95% bootstrap confidence interval for `stat_fn`."""
    if not values:
        return 0.0, 0.0
    arr = np.asarray(values, dtype=float)
    if len(arr) == 1:
        v = float(stat_fn(arr))
        return v, v
    rng = np.random.default_rng(seed)
    stats_boot = []
    n = len(arr)
    for _ in range(n_boot):
        sample = arr[rng.integers(0, n, size=n)]
        stats_boot.append(float(stat_fn(sample)))
    return float(np.percentile(stats_boot, 2.5)), float(np.percentile(stats_boot, 97.5))


def rank_biserial_r(x: List[float], y: List[float]) -> float:
    """Compute rank-biserial correlation r from Mann-Whitney U."""
    nx, ny = len(x), len(y)
    if nx == 0 or ny == 0:
        return 0.0
    if HAS_SCIPY:
        u_stat, _ = scipy_stats.mannwhitneyu(x, y, alternative="two-sided")
    else:
        u_stat = 0.0
        for xi in x:
            for yj in y:
                if xi > yj:
                    u_stat += 1.0
                elif xi == yj:
                    u_stat += 0.5
    return float(2.0 * u_stat / (nx * ny) - 1.0)


def mann_whitney_test(x: List[float], y: List[float]) -> Tuple[float, float]:
    """Return (U_stat, p_value) using scipy if available or normal-approx fallback."""
    if len(x) == 0 or len(y) == 0:
        return 0.0, 1.0
    if HAS_SCIPY:
        u_stat, p_val = scipy_stats.mannwhitneyu(x, y, alternative="two-sided")
        return float(u_stat), float(p_val)
    # Normal approximation fallback when scipy is absent
    nx, ny = len(x), len(y)
    u_stat = 0.0
    for xi in x:
        for yj in y:
            if xi > yj:
                u_stat += 1.0
            elif xi == yj:
                u_stat += 0.5
    mu = nx * ny / 2.0
    sigma = math.sqrt(nx * ny * (nx + ny + 1) / 12.0)
    if sigma == 0:
        return u_stat, 1.0
    z = abs(u_stat - mu) / sigma
    p_val = math.erfc(z / math.sqrt(2.0))
    return float(u_stat), float(p_val)


def kruskal_test(groups: List[List[float]]) -> Tuple[float, float]:
    """Return (H_stat, p_value) across groups."""
    valid = [g for g in groups if len(g) > 0]
    if len(valid) < 2:
        return 0.0, 1.0
    if HAS_SCIPY:
        try:
            h_stat, p_val = scipy_stats.kruskal(*valid)
            return float(h_stat), float(p_val)
        except ValueError:
            return 0.0, 1.0
    return 0.0, 1.0


def shapiro_levene_checks(groups: Dict[str, List[float]]) -> Dict[str, Any]:
    """Run Shapiro-Wilk normality per group and Levene homoscedasticity."""
    res: Dict[str, Any] = {"shapiro": {}, "levene_p": None}
    if not HAS_SCIPY:
        return res
    for name, vals in groups.items():
        if len(vals) >= 3 and len(set(vals)) > 1:
            _, p = scipy_stats.shapiro(vals)
            res["shapiro"][name] = float(p)
    valid = [v for v in groups.values() if len(v) >= 2]
    if len(valid) >= 2:
        try:
            _, p_lev = scipy_stats.levene(*valid)
            res["levene_p"] = float(p_lev)
        except Exception:
            res["levene_p"] = None
    return res


def extract_exp1_run_metrics(run: Dict[str, Any]) -> Dict[str, float]:
    """Extract per-run tactical metrics for Experiment 1."""
    cycles = run["cycles"]
    events = run["events"]
    n_cycles = len(cycles)
    if n_cycles == 0:
        return {}

    duration_s = max(1e-6, float(cycles[-1]["timestamp_s"]) - float(cycles[0]["timestamp_s"]))
    if duration_s <= 1e-3:
        duration_s = n_cycles / 60.0

    our_frames = sum(1 for c in cycles if c.get("carrier_team") == "OURS")
    possession_pct = 100.0 * our_frames / n_cycles

    pass_attempts = [e for e in events if e.get("event_type") == "PASS_ATTEMPT"]
    pass_completes = [e for e in events if e.get("event_type") == "PASS_COMPLETE"]
    pass_rate_pct = (100.0 * len(pass_completes) / len(pass_attempts)) if pass_attempts else 0.0
    passes_per_min = len(pass_completes) / (duration_s / 60.0)

    shots = [e for e in events if e.get("event_type") == "SHOT_TAKEN"]
    open_shots = [e for e in shots if float(e.get("score_value", 0.0)) >= 0.58]
    open_shot_pct = (100.0 * len(open_shots) / len(shots)) if shots else 0.0

    poss_ends = [float(e.get("duration_s", 0.0)) for e in events if e.get("event_type") == "POSSESSION_END"]
    mean_retention_s = float(np.mean(poss_ends)) if poss_ends else 0.0

    goals_for = sum(1 for e in events if e.get("event_type") == "GOAL_FOR")
    goals_against = sum(1 for e in events if e.get("event_type") == "GOAL_AGAINST")
    collisions = sum(1 for e in events if e.get("event_type") == "COLLISION")
    area_invasions = sum(1 for e in events if e.get("event_type") == "AREA_INVASION")

    return {
        "pass_attempts": float(len(pass_attempts)),
        "pass_completes": float(len(pass_completes)),
        "pass_rate_pct": pass_rate_pct,
        "passes_per_min": passes_per_min,
        "shots_total": float(len(shots)),
        "shots_open": float(len(open_shots)),
        "open_shot_pct": open_shot_pct,
        "mean_retention_s": mean_retention_s,
        "possession_pct": possession_pct,
        "goals_for": float(goals_for),
        "goals_against": float(goals_against),
        "collisions": float(collisions),
        "area_invasions": float(area_invasions),
        "collisions_invasions": float(collisions + area_invasions),
    }


def extract_exp2a_run_metrics(run: Dict[str, Any]) -> Dict[str, float]:
    cycles = run["cycles"]
    if not cycles:
        return {}
    duration_s = max(1e-6, float(cycles[-1]["timestamp_s"]) - float(cycles[0]["timestamp_s"]))
    if duration_s <= 1e-3:
        duration_s = len(cycles) / 60.0
    total_switches = sum(int(float(c.get("role_switches", 0))) for c in cycles)
    return {"switches_per_s": total_switches / duration_s}


def extract_exp2b_run_metrics(run: Dict[str, Any]) -> Dict[str, float]:
    cycles = run["cycles"]
    if not cycles:
        return {}
    dists = [
        float(c["min_support_opp_dist_m"])
        for c in cycles
        if float(c.get("min_support_opp_dist_m", -1.0)) >= 0.0
    ]
    mean_dist = float(np.mean(dists)) if dists else 0.0
    off_frames = [c for c in cycles if c.get("carrier_team") == "OURS"]
    if off_frames:
        open_pass_pct = 100.0 * sum(int(float(c.get("open_pass_available", 0))) for c in off_frames) / len(off_frames)
    else:
        open_pass_pct = 100.0 * sum(int(float(c.get("open_pass_available", 0))) for c in cycles) / len(cycles)
    return {
        "min_support_opp_dist_m": mean_dist,
        "open_pass_frames_pct": open_pass_pct,
    }


def extract_exp3_latency(runs: List[Dict[str, Any]]) -> Dict[str, Dict[str, float]]:
    """Aggregate 60 Hz cycle latencies after discarding WARMUP_CYCLES."""
    modules = [
        ("WorldModel", "perception_ms"),
        ("Maestro", "maestro_ms"),
        ("BT + Utilidade", "bt_utility_ms"),
        ("C-VG + Trapezoidal (por robô)", "navigation_max_robot_ms"),
        ("C-VG + Trapezoidal (equipe)", "navigation_ms"),
        ("Comunicação", "comm_ms"),
        ("Total do Ciclo", "total_cycle_ms"),
    ]
    series: Dict[str, List[float]] = {label: [] for label, _ in modules}
    for run in runs:
        cycles = run["cycles"]
        trimmed = cycles[WARMUP_CYCLES:] if len(cycles) > WARMUP_CYCLES else cycles
        for c in trimmed:
            for label, col in modules:
                series[label].append(float(c.get(col, 0.0)))

    summary: Dict[str, Dict[str, float]] = {}
    for label, _ in modules:
        vals = series[label]
        if not vals:
            continue
        arr = np.asarray(vals, dtype=float)
        q25, med, q75 = np.percentile(arr, [25, 50, 75])
        p95 = float(np.percentile(arr, 95))
        p99 = float(np.percentile(arr, 99))
        violations = 100.0 * float(np.sum(arr > DEADLINE_MS)) / len(arr)
        summary[label] = {
            "n": float(len(arr)),
            "mean": float(np.mean(arr)),
            "sd": float(np.std(arr, ddof=1)) if len(arr) > 1 else 0.0,
            "median": float(med),
            "iqr": float(q75 - q25),
            "p95": p95,
            "p99": p99,
            "max": float(np.max(arr)),
            "violations_pct": violations,
        }
    return summary


def _fmt_mean_sd(vals: List[float], decimals: int = 2) -> str:
    if not vals:
        return "--"
    arr = np.asarray(vals, dtype=float)
    m = float(np.mean(arr))
    s = float(np.std(arr, ddof=1)) if len(arr) > 1 else 0.0
    return f"{m:.{decimals}f} ± {s:.{decimals}f}"


def _fmt_mean_sd_tex(vals: List[float], decimals: int = 2) -> str:
    if not vals:
        return "--"
    arr = np.asarray(vals, dtype=float)
    m = float(np.mean(arr))
    s = float(np.std(arr, ddof=1)) if len(arr) > 1 else 0.0
    return f"{m:.{decimals}f} $\\pm$ {s:.{decimals}f}"


def analyze_all(data_dir: str, out_dir: str, target_n: int = 10) -> Dict[str, Any]:
    os.makedirs(out_dir, exist_ok=True)

    # 1. Experiment 1
    exp1_runs = discover_runs(os.path.join(data_dir, "exp1"))
    exp1_by_var: Dict[str, List[Dict[str, float]]] = {v: [] for v in EXP1_VARIANTS}
    exp1_per_run_rows: List[List[Any]] = []
    for r in exp1_runs:
        var = r["metadata"].get("ablation")
        if not var:
            for v in EXP1_VARIANTS:
                if f"_{v}_" in r["run_id"]:
                    var = v
                    break
        if var in exp1_by_var:
            m = extract_exp1_run_metrics(r)
            if m:
                exp1_by_var[var].append(m)
                exp1_per_run_rows.append([
                    r["run_id"], var,
                    int(m["pass_attempts"]), int(m["pass_completes"]), round(m["pass_rate_pct"], 2), round(m["passes_per_min"], 2),
                    int(m["shots_total"]), int(m["shots_open"]), round(m["open_shot_pct"], 2),
                    round(m["mean_retention_s"], 3), round(m["possession_pct"], 2),
                    int(m["goals_for"]), int(m["goals_against"]),
                    int(m["collisions"]), int(m["area_invasions"]),
                ])

    with open(os.path.join(out_dir, "exp1_per_run_summary.csv"), "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([
            "run_id", "variant",
            "pass_attempts", "pass_completes", "pass_rate_pct", "passes_per_min",
            "shots_total", "shots_open", "open_shot_pct",
            "mean_retention_s", "possession_pct",
            "goals_for", "goals_against", "collisions", "area_invasions",
        ])
        writer.writerows(exp1_per_run_rows)

    exp1_metrics_spec = [
        ("pass_rate_pct", "Passes Completados (\\%)", "Passes Completados (%)"),
        ("passes_per_min", "Passes Completados / min", "Passes Completados / min"),
        ("open_shot_pct", "Chutes em Janela Aberta (\\%)", "Chutes em Janela Aberta (%)"),
        ("mean_retention_s", "Tempo Médio de Retenção (s)", "Tempo Médio de Retenção (s)"),
        ("possession_pct", "Posse de Bola (\\%)", "Posse de Bola (%)"),
        ("goals_for", "Gols Marcados", "Gols Marcados"),
        ("goals_against", "Gols Sofridos", "Gols Sofridos"),
        ("collisions_invasions", "Colisões e Invasões de Área", "Colisões e Invasões de Área"),
    ]

    exp1_stats: Dict[str, Any] = {}
    pairs = [("V1", "V2"), ("V2", "V2B"), ("V2B", "V3"), ("V1", "V3")]
    for key, _, _ in exp1_metrics_spec:
        groups = {v: [m[key] for m in exp1_by_var[v]] for v in EXP1_VARIANTS}
        h_stat, kw_p = kruskal_test(list(groups.values()))
        raw_ps = []
        pair_rs = {}
        for a, b in pairs:
            _, p_ab = mann_whitney_test(groups[a], groups[b])
            raw_ps.append(p_ab)
            pair_rs[f"{a}_vs_{b}"] = rank_biserial_r(groups[a], groups[b])
        adj_ps = holm_bonferroni(raw_ps)
        exp1_stats[key] = {
            "checks": shapiro_levene_checks(groups),
            "kruskal_h": h_stat,
            "kruskal_p": kw_p,
            "pairwise_adj_p": {f"{a}_vs_{b}": adj_ps[idx] for idx, (a, b) in enumerate(pairs)},
            "pairwise_r": pair_rs,
        }

    # 2. Experiment 2A & 2B
    exp2a_runs = discover_runs(os.path.join(data_dir, "exp2a"))
    exp2a_groups: Dict[str, List[float]] = {"maestro_on": [], "maestro_off": []}
    for r in exp2a_runs:
        m = extract_exp2a_run_metrics(r)
        if not m:
            continue
        is_on = r["metadata"].get("enable_hysteresis", "maestro_on" in r["run_id"])
        key = "maestro_on" if is_on else "maestro_off"
        exp2a_groups[key].append(m["switches_per_s"])

    exp2b_runs = discover_runs(os.path.join(data_dir, "exp2b"))
    exp2b_groups: Dict[str, Dict[str, List[float]]] = {
        "freespace_on": {"dist": [], "open_pass": []},
        "freespace_off": {"dist": [], "open_pass": []},
    }
    for r in exp2b_runs:
        m = extract_exp2b_run_metrics(r)
        if not m:
            continue
        is_on = r["metadata"].get("enable_free_space", "freespace_on" in r["run_id"])
        key = "freespace_on" if is_on else "freespace_off"
        exp2b_groups[key]["dist"].append(m["min_support_opp_dist_m"])
        exp2b_groups[key]["open_pass"].append(m["open_pass_frames_pct"])

    _, p_2a = mann_whitney_test(exp2a_groups["maestro_on"], exp2a_groups["maestro_off"])
    r_2a = rank_biserial_r(exp2a_groups["maestro_on"], exp2a_groups["maestro_off"])

    _, p_2b_dist = mann_whitney_test(exp2b_groups["freespace_on"]["dist"], exp2b_groups["freespace_off"]["dist"])
    r_2b_dist = rank_biserial_r(exp2b_groups["freespace_on"]["dist"], exp2b_groups["freespace_off"]["dist"])

    _, p_2b_pass = mann_whitney_test(exp2b_groups["freespace_on"]["open_pass"], exp2b_groups["freespace_off"]["open_pass"])
    r_2b_pass = rank_biserial_r(exp2b_groups["freespace_on"]["open_pass"], exp2b_groups["freespace_off"]["open_pass"])

    # 3. Experiment 3
    exp3_runs = discover_runs(os.path.join(data_dir, "exp3"))
    exp3_summary = extract_exp3_latency(exp3_runs)

    # Write Table 2 (Ablation Matches) - Markdown & LaTeX
    md_t2 = [
        "| Métrica Tática | V1 (Baseline) | V2 (BT+Util.) | V2B (+Shielding) | V3 (Completa) |",
        "| :--- | :---: | :---: | :---: | :---: |",
    ]
    tex_t2 = [
        "\\begin{table}[htbp]",
        "\\centering",
        "\\caption{Resultados da ablação tática em partidas 11v11 (Média $\\pm$ DP).}",
        "\\label{tab:ablation_matches}",
        "\\begin{tabular}{lcccc}",
        "\\hline",
        "Métrica Tática & V1 (Baseline) & V2 (BT+Util.) & V2B (+Shielding) & V3 (Completa) \\\\",
        "\\hline",
    ]
    for key, label_tex, label_md in exp1_metrics_spec:
        vals_md = [_fmt_mean_sd([m[key] for m in exp1_by_var[v]]) for v in EXP1_VARIANTS]
        vals_tex = [_fmt_mean_sd_tex([m[key] for m in exp1_by_var[v]]) for v in EXP1_VARIANTS]
        sig_mark = "*" if exp1_stats[key]["pairwise_adj_p"].get("V1_vs_V3", 1.0) < 0.05 else ""
        md_t2.append(f"| {label_md} | {vals_md[0]} | {vals_md[1]} | {vals_md[2]} | {vals_md[3]}{sig_mark} |")
        tex_t2.append(f"{label_tex} & {vals_tex[0]} & {vals_tex[1]} & {vals_tex[2]} & {vals_tex[3]}{sig_mark} \\\\")
    tex_t2.extend(["\\hline", "\\end{tabular}", "\\end{table}"])

    with open(os.path.join(out_dir, "table_ablation_matches.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(md_t2) + "\n")
    with open(os.path.join(out_dir, "table_ablation_matches.tex"), "w", encoding="utf-8") as f:
        f.write("\n".join(tex_t2) + "\n")

    # Write Table 3 (Exp 2 Maestro + Free-Space)
    md_t3 = [
        "| Métrica (Experimento 2) | Padrão (ON) | Ablacionado (OFF) | $p$-valor | $r$ (Effect) |",
        "| :--- | :---: | :---: | :---: | :---: |",
        f"| Taxa de Troca de Papéis (switches/s) | {_fmt_mean_sd(exp2a_groups['maestro_on'], 3)} | {_fmt_mean_sd(exp2a_groups['maestro_off'], 3)} | {p_2a:.4f} | {r_2a:.3f} |",
        f"| Distância ao Marcador Mais Próximo (m) | {_fmt_mean_sd(exp2b_groups['freespace_on']['dist'])} | {_fmt_mean_sd(exp2b_groups['freespace_off']['dist'])} | {p_2b_dist:.4f} | {r_2b_dist:.3f} |",
        f"| Frames com Passe Aberto (%) | {_fmt_mean_sd(exp2b_groups['freespace_on']['open_pass'])} | {_fmt_mean_sd(exp2b_groups['freespace_off']['open_pass'])} | {p_2b_pass:.4f} | {r_2b_pass:.3f} |",
    ]
    tex_t3 = [
        "\\begin{table}[htbp]",
        "\\centering",
        "\\caption{Estabilidade do Maestro e eficácia do Free-Space Positioning (Experimento 2).}",
        "\\label{tab:maestro_freespace}",
        "\\begin{tabular}{lcccc}",
        "\\hline",
        "Métrica & Padrão (ON) & Ablacionado (OFF) & $p$-valor & $r$ \\\\",
        "\\hline",
        f"Taxa de Troca de Papéis (switches/s) & {_fmt_mean_sd_tex(exp2a_groups['maestro_on'], 3)} & {_fmt_mean_sd_tex(exp2a_groups['maestro_off'], 3)} & {p_2a:.4f} & {r_2a:.3f} \\\\",
        f"Distância ao Marcador Mais Próximo (m) & {_fmt_mean_sd_tex(exp2b_groups['freespace_on']['dist'])} & {_fmt_mean_sd_tex(exp2b_groups['freespace_off']['dist'])} & {p_2b_dist:.4f} & {r_2b_dist:.3f} \\\\",
        f"Frames com Passe Aberto (\\%) & {_fmt_mean_sd_tex(exp2b_groups['freespace_on']['open_pass'])} & {_fmt_mean_sd_tex(exp2b_groups['freespace_off']['open_pass'])} & {p_2b_pass:.4f} & {r_2b_pass:.3f} \\\\",
        "\\hline",
        "\\end{tabular}",
        "\\end{table}",
    ]
    with open(os.path.join(out_dir, "table_exp2_maestro_freespace.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(md_t3) + "\n")
    with open(os.path.join(out_dir, "table_exp2_maestro_freespace.tex"), "w", encoding="utf-8") as f:
        f.write("\n".join(tex_t3) + "\n")

    # Write Table 4 (Latency Budget)
    md_t4 = [
        "| Módulo do Pipeline | Média ± DP (ms) | Mediana [IQR] (ms) | p95 / Máx (ms) | Violações > 16,67 ms (%) |",
        "| :--- | :---: | :---: | :---: | :---: |",
    ]
    tex_t4 = [
        "\\begin{table}[htbp]",
        "\\centering",
        "\\caption{Orçamento computacional em tempo real a 60 Hz (limite = 16,67 ms).}",
        "\\label{tab:latency_budget}",
        "\\begin{tabular}{lcccc}",
        "\\hline",
        "Módulo do Pipeline & Média $\\pm$ DP (ms) & Mediana [IQR] (ms) & p95 / Máx (ms) & Violações $>$ 16,67 ms (\\%) \\\\",
        "\\hline",
    ]
    for mod, st in exp3_summary.items():
        mean_sd_md = f"{st['mean']:.3f} ± {st['sd']:.3f}"
        mean_sd_tex = f"{st['mean']:.3f} $\\pm$ {st['sd']:.3f}"
        med_iqr = f"{st['median']:.3f} [{st['iqr']:.3f}]"
        p95_max = f"{st['p95']:.3f} / {st['max']:.3f}"
        viol = f"{st['violations_pct']:.2f}"
        md_t4.append(f"| {mod} | {mean_sd_md} | {med_iqr} | {p95_max} | {viol} |")
        tex_t4.append(f"{mod} & {mean_sd_tex} & {med_iqr} & {p95_max} & {viol} \\\\")
    tex_t4.extend(["\\hline", "\\end{tabular}", "\\end{table}"])

    with open(os.path.join(out_dir, "table_latency_budget.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(md_t4) + "\n")
    with open(os.path.join(out_dir, "table_latency_budget.tex"), "w", encoding="utf-8") as f:
        f.write("\n".join(tex_t4) + "\n")

    # Write live_progress.md and stats_report.md
    live_lines = [
        "# Progresso dos Experimentos (Live)",
        "",
        "## Experimento 1 (Ablação 11v11)",
    ]
    for v in EXP1_VARIANTS:
        n_v = len(exp1_by_var[v])
        live_lines.append(f"- **{v}**: {n_v}/{target_n} runs")
    live_lines.extend([
        "",
        "## Experimento 2 (Maestro & Free-Space)",
        f"- **2A (Maestro ON/OFF)**: {len(exp2a_groups['maestro_on'])}/{target_n} ON, {len(exp2a_groups['maestro_off'])}/{target_n} OFF",
        f"- **2B (Free-Space ON/OFF)**: {len(exp2b_groups['freespace_on']['dist'])}/{target_n} ON, {len(exp2b_groups['freespace_off']['dist'])}/{target_n} OFF",
        "",
        "## Experimento 3 (Orçamento 60 Hz)",
        f"- **Runs coletados**: {len(exp3_runs)}",
    ])
    if "Total do Ciclo" in exp3_summary:
        tot = exp3_summary["Total do Ciclo"]
        live_lines.append(
            f"- **Total do Ciclo**: média={tot['mean']:.3f} ms, p95={tot['p95']:.3f} ms, "
            f"máx={tot['max']:.3f} ms, violações={tot['violations_pct']:.2f}%"
        )

    with open(os.path.join(out_dir, "live_progress.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(live_lines) + "\n")

    report_lines = [
        "# Relatório Estatístico — Experimentos 1, 2 e 3",
        "",
        f"Backend estatístico: `{'scipy.stats' if HAS_SCIPY else 'numpy fallback'}`",
        "",
        "## Tabela 2 — Ablação 11v11",
        *md_t2,
        "",
        "### Testes Não-Paramétricos (Kruskal-Wallis + Mann-Whitney Holm-Bonferroni)",
    ]
    for key, _, label_md in exp1_metrics_spec:
        st = exp1_stats[key]
        adj_str = ", ".join(f"{k}: p={v:.4f}" for k, v in st["pairwise_adj_p"].items())
        report_lines.append(f"- **{label_md}**: Kruskal H={st['kruskal_h']:.3f} (p={st['kruskal_p']:.4f}) | {adj_str}")

    report_lines.extend([
        "",
        "### Totais Absolutos por Variante (Experimento 1)",
        "| Variante | Runs | Passes (Certos/Tent.) | Chutes (Abertos/Total) | Gols (Pró/Contra) | Colisões | Invasões |",
        "| :--- | :---: | :---: | :---: | :---: | :---: | :---: |",
    ])
    for v in EXP1_VARIANTS:
        ms = exp1_by_var[v]
        if not ms:
            continue
        pa = int(sum(m["pass_attempts"] for m in ms))
        pc = int(sum(m["pass_completes"] for m in ms))
        st_tot = int(sum(m["shots_total"] for m in ms))
        so_tot = int(sum(m["shots_open"] for m in ms))
        gf = int(sum(m["goals_for"] for m in ms))
        ga = int(sum(m["goals_against"] for m in ms))
        col = int(sum(m["collisions"] for m in ms))
        inv = int(sum(m["area_invasions"] for m in ms))
        report_lines.append(f"| {v} | {len(ms)} | {pc}/{pa} | {so_tot}/{st_tot} | {gf}/{ga} | {col} | {inv} |")

    report_lines.extend(["", "## Tabela 3 — Maestro & Free-Space", *md_t3, "", "## Tabela 4 — Orçamento 60 Hz", *md_t4])
    with open(os.path.join(out_dir, "stats_report.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(report_lines) + "\n")

    return {
        "exp1_by_var": exp1_by_var,
        "exp1_stats": exp1_stats,
        "exp2a_groups": exp2a_groups,
        "exp2b_groups": exp2b_groups,
        "exp3_summary": exp3_summary,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Statistical analysis pipeline for Experiments 1-3.")
    parser.add_argument("--data-dir", default=os.path.join("experiments", "data"))
    parser.add_argument("--out-dir", default=os.path.join("experiments", "results"))
    parser.add_argument("--target-n", type=int, default=10)
    args = parser.parse_args()
    analyze_all(args.data_dir, args.out_dir, target_n=args.target_n)
    print(f"[Analysis] Reports and LaTeX tables written to {args.out_dir}")


if __name__ == "__main__":
    main()
