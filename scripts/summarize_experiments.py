#!/usr/bin/env python3
"""Resumo das rodadas dos experimentos da etapa 6 (docs/experimentos.md). Não é a análise da etapa 7.

Lê logs/experiments/{mujoco,unity}/{andar,girar,sentar}_rep*.csv (gravados pelo
go2_bridge/experiment_runner) e escreve:

- logs/experiments/resumo.csv: uma linha por rodada, com o deslocamento do início ao fim da rodada
  no frame do robô no início (frente, lado, distância), o giro de guinada, a altura mínima e final
  da base, o desvio de rumo no fim do trecho com comando, o número de amostras, a taxa e a
  porcentagem de amostras com o estado repetido da anterior (mesmo stamp);
- logs/experiments/resumo.md: média e desvio padrão das rodadas por simulador e movimento.

    python3 scripts/summarize_experiments.py [--dir logs/experiments]
"""

import argparse
import csv
import glob
import math
import os
import re
import statistics

SIMS = ("mujoco", "unity")
MOVES = ("andar", "girar", "sentar")
FIELDS = ["sim", "movimento", "rep", "frente_m", "lado_m", "dist_m", "giro_deg", "rumo_fim_cmd_deg",
          "z_min_m", "z_final_m", "amostras", "taxa_hz", "repetidas_pct"]


def yaw(r):
    qx, qy, qz, qw = (float(r[k]) for k in ("qx", "qy", "qz", "qw"))
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def wrap_deg(a):
    return math.degrees(math.atan2(math.sin(a), math.cos(a)))


def summarize(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    r0, r1 = rows[0], rows[-1]
    y0 = yaw(r0)
    dx, dy = float(r1["x"]) - float(r0["x"]), float(r1["y"]) - float(r0["y"])
    moving = [r for r in rows if float(r["cmd_linear_x"]) != 0 or float(r["cmd_angular_z"]) != 0]
    last_cmd = moving[-1] if moving else r1
    zs = [float(r["z"]) for r in rows]
    t = [float(r["t"]) for r in rows]
    return {
        "frente_m": math.cos(y0) * dx + math.sin(y0) * dy,
        "lado_m": -math.sin(y0) * dx + math.cos(y0) * dy,
        "dist_m": math.hypot(dx, dy),
        "giro_deg": wrap_deg(yaw(r1) - y0),
        "rumo_fim_cmd_deg": wrap_deg(yaw(last_cmd) - y0),
        "z_min_m": min(zs),
        "z_final_m": zs[-1],
        "amostras": len(rows),
        "taxa_hz": (len(rows) - 1) / (t[-1] - t[0]),
        # amostras com o mesmo stamp da anterior: estado segurado (o simulador não publicou no intervalo)
        "repetidas_pct": 100.0 * sum(a["stamp"] == b["stamp"] for a, b in zip(rows, rows[1:])) / len(rows),
    }


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--dir", default=os.path.join(os.path.dirname(__file__), "..", "logs", "experiments"))
    args = p.parse_args()
    out = []
    for sim in SIMS:
        for mov in MOVES:
            files = glob.glob(os.path.join(args.dir, sim, f"{mov}_rep*.csv"))
            for path in sorted(files, key=lambda s: int(re.search(r"rep(\d+)", s).group(1))):
                rep = int(re.search(r"rep(\d+)", path).group(1))
                out.append({"sim": sim, "movimento": mov, "rep": rep, **summarize(path)})
    if not out:
        raise SystemExit(f"nenhum CSV em {args.dir}")

    with open(os.path.join(args.dir, "resumo.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, FIELDS)
        w.writeheader()
        for r in out:
            w.writerow({k: (f"{v:.3f}" if isinstance(v, float) else v) for k, v in r.items()})

    def ms(vals):
        m = statistics.mean(vals)
        s = statistics.stdev(vals) if len(vals) > 1 else 0.0
        return f"{m:.3f} ± {s:.3f}"

    lines = ["# Resumo das rodadas (média ± desvio padrão)", "",
             "Gerado por `scripts/summarize_experiments.py` a partir de `logs/experiments/*/*.csv`. "
             "Frente/lado: deslocamento do início ao fim da rodada no frame do robô no início. "
             "Rumo: guinada no fim do trecho com comando. Ver `docs/experimentos.md`.", "",
             "| movimento | sim | n | frente [m] | lado [m] | distância [m] | giro [°] | rumo fim cmd [°] | z mín [m] | z final [m] | repetidas [%] |",
             "|---|---|---|---|---|---|---|---|---|---|---|"]
    for mov in MOVES:
        for sim in SIMS:
            rs = [r for r in out if r["sim"] == sim and r["movimento"] == mov]
            if not rs:
                continue
            col = lambda k: ms([r[k] for r in rs])  # noqa: E731
            lines.append(f"| {mov} | {sim} | {len(rs)} | {col('frente_m')} | {col('lado_m')} | {col('dist_m')} | "
                         f"{col('giro_deg')} | {col('rumo_fim_cmd_deg')} | {col('z_min_m')} | {col('z_final_m')} | "
                         f"{col('repetidas_pct')} |")
    with open(os.path.join(args.dir, "resumo.md"), "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines[4:]))


if __name__ == "__main__":
    main()
