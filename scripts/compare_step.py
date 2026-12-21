#!/usr/bin/env python3
"""Compara o teste de degrau da Unity com o do MuJoCo.

Lê logs/step_mujoco.csv e logs/step_unity.csv (cabeçalho t,target,position; s e rad), interpola as
duas posições num eixo de tempo comum (passo de 1 ms, dentro do intervalo dos dois arquivos),
calcula o RMSE entre elas e o tempo de subida 10-90 % de cada uma (mesma definição do
sim/simulate_python/step_test.py) e salva o gráfico em docs/img/step_compare.png.

    ~/venvs/go2-ros/bin/python scripts/compare_step.py [--mujoco CSV] [--unity CSV] [--out PNG]
                                                       [--t-step 0.2] [--no-plot]
"""

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parent.parent


def load(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows or set(rows[0]) != {"t", "target", "position"}:
        raise SystemExit(f"{path}: cabeçalho esperado t,target,position")
    a = np.array([[float(r["t"]), float(r["target"]), float(r["position"])] for r in rows])
    return a[:, 0], a[:, 1], a[:, 2]


def metrics(t: np.ndarray, target: np.ndarray, pos: np.ndarray, t_step: float) -> dict:
    """Valor inicial/final, overshoot e tempo de subida 10-90 % (interpolação linear)."""
    i0 = int(np.searchsorted(t, t_step - 1e-9))
    y0 = float(pos[i0])
    y_final = float(np.mean(pos[t >= t[-1] - 0.1]))
    amp = y_final - y0
    if abs(amp) < 1e-9:  # degrau nulo (ou junta travada): sem subida definida
        return {"y0": y0, "y_final": y_final, "steady_state_error": float(target[-1] - y_final),
                "overshoot_pct": math.nan, "t10": math.nan, "t90": math.nan, "rise_time_10_90": math.nan}
    tt, norm = t[i0:], (pos[i0:] - y0) / amp

    def crossing(level: float) -> float:
        k = int(np.argmax(norm >= level))
        if norm[k] < level:
            return math.nan
        if k == 0:
            return float(tt[0])
        return float(tt[k - 1] + (level - norm[k - 1]) * (tt[k] - tt[k - 1]) / (norm[k] - norm[k - 1]))

    t10, t90 = crossing(0.1), crossing(0.9)
    return {
        "y0": y0,
        "y_final": y_final,
        "steady_state_error": float(target[-1] - y_final),
        "overshoot_pct": float(max(0.0, (np.max(norm) - 1.0) * 100.0)),
        "t10": t10 - t_step,
        "t90": t90 - t_step,
        "rise_time_10_90": t90 - t10,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mujoco", type=Path, default=REPO / "logs/step_mujoco.csv")
    ap.add_argument("--unity", type=Path, default=REPO / "logs/step_unity.csv")
    ap.add_argument("--out", type=Path, default=REPO / "docs/img/step_compare.png")
    ap.add_argument("--meta", type=Path, default=REPO / "logs/step_mujoco_meta.json")
    ap.add_argument("--t-step", type=float, default=None, help="instante do degrau (padrão: do meta)")
    ap.add_argument("--no-plot", action="store_true", help="só imprime as métricas")
    ap.add_argument("--json", action="store_true", help="imprime as métricas em JSON")
    args = ap.parse_args()

    meta = json.loads(args.meta.read_text()) if args.meta.exists() else {}
    t_step = args.t_step if args.t_step is not None else float(meta.get("t_step_s", 0.2))
    joint = meta.get("joint", "junta")

    tm, gm, pm = load(args.mujoco)
    tu, gu, pu = load(args.unity)
    t0, t1 = max(tm[0], tu[0]), min(tm[-1], tu[-1])
    tc = np.arange(t0, t1 + 1e-9, 0.001)
    ym, yu = np.interp(tc, tm, pm), np.interp(tc, tu, pu)
    err = yu - ym
    rmse = float(np.sqrt(np.mean(err ** 2)))
    after = tc >= t_step
    rmse_after = float(np.sqrt(np.mean(err[after] ** 2)))
    max_err = float(np.max(np.abs(err)))
    mm, mu = metrics(tm, gm, pm, t_step), metrics(tu, gu, pu, t_step)

    print(f"Degrau {joint} (+{meta.get('amplitude_rad', '?')} rad em t = {t_step} s)")
    print(f"  RMSE Unity x MuJoCo (0-{t1:.2f} s, 1 ms): {rmse:.5f} rad ({math.degrees(rmse):.3f} grau); "
          f"depois do degrau: {rmse_after:.5f} rad; erro máx: {max_err:.5f} rad")
    for name, m in (("MuJoCo", mm), ("Unity", mu)):
        print(f"  {name:6s}: subida 10-90 % = {m['rise_time_10_90'] * 1000:.1f} ms, overshoot = {m['overshoot_pct']:.2f} %, "
              f"erro em regime = {m['steady_state_error']:.4f} rad, y0 = {m['y0']:.4f} rad")
    if args.json:
        print(json.dumps({"rmse_rad": rmse, "rmse_after_step_rad": rmse_after, "max_abs_err_rad": max_err,
                          "mujoco": mm, "unity": mu}, indent=2))

    if not args.no_plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, (ax, axe) = plt.subplots(2, 1, figsize=(9, 6.5), sharex=True,
                                      gridspec_kw={"height_ratios": [3, 1]}, layout="constrained")
        ax.step(tm, gm, where="post", color="#888888", lw=1.2, ls="--", label="alvo")
        ax.plot(tm, pm, color="#1f5fbf", lw=2.0, label=f"MuJoCo (subida {mm['rise_time_10_90'] * 1000:.1f} ms)")
        ax.plot(tu, pu, color="#d9622b", lw=1.6, label=f"Unity PhysX (subida {mu['rise_time_10_90'] * 1000:.1f} ms)")
        ax.set_ylabel("posição da junta [rad]")
        ax.set_title(f"Teste de degrau, base fixa: {joint} +{meta.get('amplitude_rad', '?')} rad "
                     f"(kp {meta.get('kp', '?')}, kd {meta.get('kd', '?')})")
        ax.legend(loc="lower right", frameon=False)
        ax.grid(alpha=0.3)
        ax.text(0.02, 0.95, f"RMSE = {rmse:.4f} rad ({math.degrees(rmse):.2f}°)", transform=ax.transAxes, va="top")
        axe.plot(tc, err, color="#444444", lw=1.2)
        axe.axhline(0, color="#999999", lw=0.8)
        axe.set_ylabel("Unity − MuJoCo [rad]")
        axe.set_xlabel("tempo [s]")
        axe.grid(alpha=0.3)
        args.out.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(args.out, dpi=120)
        print(f"  gráfico: {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
