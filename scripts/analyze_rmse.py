#!/usr/bin/env python3
"""Análise da etapa 7: RMSE entre MuJoCo (referência) e Unity nos experimentos da etapa 6.

Lê logs/experiments/{mujoco,unity}/{andar,girar,sentar}_rep*.csv (docs/experimentos.md) e escreve em
docs/analise/:

- rmse_por_rodada.csv: uma linha por rodada (Unity contra a média do MuJoCo, e cada rodada do
  MuJoCo contra a média do MuJoCo, que é o piso de ruído), com todas as métricas;
- rmse_resumo.csv e rmse_resumo.md: média ± desvio padrão das 5 rodadas, movimento x métrica;
- rmse_juntas.csv: RMSE de cada uma das 12 juntas (média ± desvio das rodadas da Unity);
- trajetoria_xy.png, altura_z.png, juntas.png, rmse_barras.png, rmse_juntas.png.

Método (detalhes em docs/analise.md):
1. Tempo: tau = 0 no primeiro comando não nulo da rodada. O estado de cada amostra é colocado no
   instante do seu header.stamp (levado ao relógio do runner pelo menor atraso t - stamp da rodada),
   só as amostras com stamp novo entram, e a série é interpolada linearmente numa grade comum de
   50 Hz, de tau = 0 até o fim mais curto entre as rodadas do movimento.
2. Frame: a posição é o deslocamento desde tau = 0, girado para o rumo inicial do robô (x frente,
   y esquerda); z é a altura absoluta da base. A orientação perde só a guinada inicial
   (q' = Rz(-guinada0) q), e o rolamento e a arfagem ficam absolutos, porque a gravidade é a mesma.
3. Referência: a média das 5 rodadas do MuJoCo na grade (quaternion médio com sinal alinhado e
   normalizado). Cada rodada é comparada com essa média.

    ~/venvs/go2-ros/bin/python scripts/analyze_rmse.py [--dir logs/experiments] [--out docs/analise]
"""

import argparse
import csv
import glob
import math
import os
import re

import numpy as np

SIMS = ("mujoco", "unity")
MOVES = ("andar", "girar", "sentar")
LEGS = ("FL", "FR", "RL", "RR")
JOINTS = [f"{leg}_{part}_joint" for leg in LEGS for part in ("hip", "thigh", "calf")]
RATE = 50.0
GAIT_PERIOD = 0.30   # período do trote em go2_gait.py (TrotGait.period) [s]

# métrica: (rótulo, unidade, formato)
METRICS = {
    "pos_xy_m": ("Posição x-y", "m", "{:.3f}"),
    "z_m": ("Altura z", "m", "{:.4f}"),
    "pos_xyz_m": ("Posição x-y-z", "m", "{:.3f}"),
    "ang_deg": ("Orientação (erro angular)", "°", "{:.1f}"),
    "yaw_deg": ("Guinada", "°", "{:.1f}"),
    "tilt_deg": ("Inclinação (ângulo entre os eixos z do corpo)", "°", "{:.2f}"),
    "juntas_rad": ("Juntas (12, agregado)", "rad", "{:.4f}"),
    "juntas_fase_rad": ("Juntas, fase do trote alinhada", "rad", "{:.4f}"),
    "fase_ms": ("Deslocamento de fase aplicado", "ms", "{:.0f}"),
    "fim_xy_m": ("Erro x-y no fim", "m", "{:.3f}"),
    "fim_yaw_deg": ("Erro de guinada no fim", "°", "{:.1f}"),
}


# ---------- quaternions (x, y, z, w) ----------

def qmul(a, b):
    ax, ay, az, aw = np.moveaxis(a, -1, 0)
    bx, by, bz, bw = np.moveaxis(b, -1, 0)
    return np.stack([aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw,
                     aw * bw - ax * bx - ay * by - az * bz], axis=-1)


def yaw_of(q):
    x, y, z, w = np.moveaxis(q, -1, 0)
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def tilt_of(q):
    """Ângulo entre o eixo z do corpo e a vertical [rad] (rolamento e arfagem juntos)."""
    x, y, _, w = np.moveaxis(q, -1, 0)
    return np.arccos(np.clip(1 - 2 * (x * x + y * y), -1, 1))


def body_z(q):
    """Eixo z do corpo no mundo (terceira coluna da matriz de rotação)."""
    x, y, z, w = np.moveaxis(q, -1, 0)
    return np.stack([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)], axis=-1)


def up_in_body(q):
    """Vertical do mundo vista no frame do corpo (não depende da guinada): postura de rolamento e arfagem."""
    x, y, z, w = np.moveaxis(q, -1, 0)
    return np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], axis=-1)


def ang_dist(a, b):
    """Ângulo da rotação entre a e b [rad], sem depender do sinal (q e -q)."""
    return 2 * np.arccos(np.clip(np.abs(np.sum(a * b, axis=-1)), 0, 1))


def sign_continuous(q):
    """Troca o sinal para que quaternions vizinhos fiquem no mesmo hemisfério (para interpolar)."""
    q = q.copy()
    for i in range(1, len(q)):
        if np.dot(q[i], q[i - 1]) < 0:
            q[i] = -q[i]
    return q


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


# ---------- leitura e alinhamento ----------

def load(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    col = {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}
    t, stamp = col["t"], col["stamp"]
    active = (col["cmd_linear_x"] != 0) | (col["cmd_angular_z"] != 0) | (col["cmd_sit"] != 0)
    t_cmd0 = t[np.argmax(active)]
    new = np.r_[True, np.diff(stamp) != 0]          # só amostras com estado novo
    # stamp -> relógio do runner: o menor atraso t - stamp da rodada (estado recebido logo antes da amostra)
    offset = np.min(t[new] - stamp[new])
    ts = stamp[new] + offset - t_cmd0               # instante do estado, com tau = 0 no primeiro comando
    pos = np.stack([col["x"], col["y"], col["z"]], axis=1)[new]
    quat = sign_continuous(np.stack([col["qx"], col["qy"], col["qz"], col["qw"]], axis=1)[new])
    joints = np.stack([col[j] for j in JOINTS], axis=1)[new]
    return {"ts": ts, "pos": pos, "quat": quat, "joints": joints, "t_end": t[-1] - t_cmd0,
            "repeated_pct": 100.0 * (1 - new.mean()), "lag_ms": 1e3 * np.median(t[new] - stamp[new] - offset)}


def interp(ts, values, grid):
    return np.stack([np.interp(grid, ts, values[:, i]) for i in range(values.shape[1])], axis=1)


def on_grid(run, grid):
    pos = interp(run["ts"], run["pos"], grid)
    quat = interp(run["ts"], run["quat"], grid)
    quat /= np.linalg.norm(quat, axis=1, keepdims=True)
    joints = interp(run["ts"], run["joints"], grid)
    # frame do robô em tau = 0: deslocamento girado pelo rumo inicial; tira só a guinada inicial do quaternion
    yaw0 = yaw_of(quat[0])
    c, s = math.cos(yaw0), math.sin(yaw0)
    d = pos - pos[0]
    rel = np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], pos[:, 2]], axis=1)
    qz = np.array([0, 0, math.sin(-yaw0 / 2), math.cos(-yaw0 / 2)])
    q = qmul(np.broadcast_to(qz, quat.shape), quat)
    return {"pos": rel, "quat": q, "yaw": np.unwrap(yaw_of(q)), "tilt": tilt_of(q), "joints": joints}


def mean_series(series):
    pos = np.mean([s["pos"] for s in series], axis=0)
    joints = np.mean([s["joints"] for s in series], axis=0)
    qs = [s["quat"] for s in series]
    ref = qs[0]
    qs = [np.where(np.sum(q * ref, axis=1, keepdims=True) < 0, -q, q) for q in qs]
    quat = np.mean(qs, axis=0)
    quat /= np.linalg.norm(quat, axis=1, keepdims=True)
    return {"pos": pos, "quat": quat, "yaw": np.mean([s["yaw"] for s in series], axis=0),
            "tilt": tilt_of(quat), "joints": joints}


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def compare(a, ref):
    dp = a["pos"] - ref["pos"]
    dj = a["joints"] - ref["joints"]
    return {
        "pos_xy_m": rms(np.linalg.norm(dp[:, :2], axis=1)),
        "z_m": rms(dp[:, 2]),
        "pos_xyz_m": rms(np.linalg.norm(dp, axis=1)),
        "ang_deg": math.degrees(rms(ang_dist(a["quat"], ref["quat"]))),
        "yaw_deg": math.degrees(rms(wrap(a["yaw"] - ref["yaw"]))),
        # ângulo entre os eixos z do corpo: erro de rolamento e arfagem com direção (não depende da guinada)
        "tilt_deg": math.degrees(rms(np.arccos(np.clip(np.sum(body_z(a["quat"]) * body_z(ref["quat"]), axis=-1), -1, 1)))),
        "juntas_rad": rms(dj),
        "fim_xy_m": float(np.linalg.norm(dp[-1, :2])),
        "fim_yaw_deg": math.degrees(float(wrap(a["yaw"][-1] - ref["yaw"][-1]))),
        "per_joint": np.sqrt(np.mean(np.square(dj), axis=0)),
    }


def phase_aligned(run, grid, ref_joints):
    """RMSE das juntas com a melhor defasagem (agregado e por junta) em ±meio período do trote, e a defasagem [ms].

    A fase do trote é o tempo de simulação do MuJoCo desde que o processo subiu, módulo o período; na
    rodada da Unity esse instante depende de quanto a Unity demorou a abrir, então a fase no início do
    comando é aleatória. Esta métrica tira só essa defasagem (um parâmetro ajustado, portanto um limite
    inferior do erro) e mostra o erro de forma e amplitude das juntas.
    """
    best = (math.inf, 0, None)
    half_ms = round(GAIT_PERIOD * 500)
    for shift_ms in range(-half_ms, half_ms + 1, 2):
        d = interp(run["ts"], run["joints"], grid + shift_ms / 1e3) - ref_joints
        e = rms(d)
        if e < best[0]:
            best = (e, shift_ms, np.sqrt(np.mean(np.square(d), axis=0)))
    return best[0], float(best[1]), best[2]


def circ_mean_std(values, period):
    """Média e desvio circulares (a defasagem do trote é periódica: +150 ms = -150 ms)."""
    a = 2 * math.pi * np.asarray(values, dtype=float) / period
    c, s = np.mean(np.cos(a)), np.mean(np.sin(a))
    r = min(1.0, math.hypot(c, s))
    std = math.sqrt(max(0.0, -2 * math.log(r))) if r > 0 else math.inf
    return float(math.atan2(s, c) * period / (2 * math.pi)), float(std * period / (2 * math.pi))


def stat(key, values):
    return circ_mean_std(values, 1e3 * GAIT_PERIOD) if key == "fase_ms" else mean_std(values)


def mean_std(values):
    v = np.asarray(values, dtype=float)
    return float(v.mean()), float(v.std(ddof=1)) if len(v) > 1 else 0.0


# ---------- gráficos ----------

COLORS = {"mujoco": "tab:blue", "unity": "tab:orange"}
LABELS = {"mujoco": "MuJoCo", "unity": "Unity"}


def plots(out, data, grids, results):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.3})

    def legend_once(ax):
        h, lab = ax.get_legend_handles_labels()
        uniq = dict(zip(lab, h))
        ax.legend(uniq.values(), uniq.keys(), fontsize=8)

    # trajetória x-y (frame do robô no início)
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.3))
    for ax, mov in zip(axes, MOVES):
        for sim in SIMS:
            for s in data[mov][sim]:
                ax.plot(s["pos"][:, 0], s["pos"][:, 1], color=COLORS[sim], lw=1, alpha=0.7, label=LABELS[sim])
        ax.plot(0, 0, "k+", ms=10)
        ax.set_title(mov)
        ax.set_xlabel("x (frente no início) [m]")
        ax.set_ylabel("y (esquerda no início) [m]")
        ax.set_aspect("equal", adjustable="datalim")
        legend_once(ax)
    fig.suptitle("Trajetória da base, 5 rodadas por simulador (origem e rumo do início do comando)")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "trajetoria_xy.png"), dpi=130)
    plt.close(fig)

    # altura z no tempo
    fig, axes = plt.subplots(1, 3, figsize=(13, 3.8))
    for ax, mov in zip(axes, MOVES):
        for sim in SIMS:
            for s in data[mov][sim]:
                ax.plot(grids[mov], s["pos"][:, 2], color=COLORS[sim], lw=0.8, alpha=0.6, label=LABELS[sim])
        ax.set_title(mov)
        ax.set_xlabel("tempo desde o comando [s]")
        ax.set_ylabel("z da base [m]")
        legend_once(ax)
    fig.suptitle("Altura da base, 5 rodadas por simulador")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "altura_z.png"), dpi=130)
    plt.close(fig)

    # juntas representativas: coxa e joelho da frente esquerda; janela de 2 s no andar e no girar
    windows = {"andar": (5.0, 7.0), "girar": (1.0, 3.0), "sentar": (None, None)}
    shown = ("FL_thigh_joint", "FL_calf_joint")
    fig, axes = plt.subplots(3, 2, figsize=(12, 9))
    for row, mov in enumerate(MOVES):
        g = grids[mov]
        lo, hi = windows[mov]
        m = np.ones_like(g, bool) if lo is None else (g >= lo) & (g <= hi)
        ref = results[mov]["ref"]
        for col, jn in enumerate(shown):
            ax = axes[row, col]
            j = JOINTS.index(jn)
            ax.plot(g[m], ref["joints"][m, j], color=COLORS["mujoco"], lw=2, label="MuJoCo (média das 5)")
            for k, s in enumerate(data[mov]["unity"]):
                ax.plot(g[m], s["joints"][m, j], color=COLORS["unity"], lw=0.8, alpha=0.7,
                        label="Unity (5 rodadas)" if k == 0 else None)
            ax.set_title(f"{mov}: {jn}")
            ax.set_xlabel("tempo desde o comando [s]")
            ax.set_ylabel("posição [rad]")
            ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "juntas.png"), dpi=130)
    plt.close(fig)

    # barras de RMSE por movimento (Unity x piso de ruído do MuJoCo)
    keys = ["pos_xy_m", "z_m", "ang_deg", "tilt_deg", "juntas_rad", "juntas_fase_rad"]
    fig, axes = plt.subplots(1, len(keys), figsize=(19, 3.8))
    x = np.arange(len(MOVES))
    for ax, key in zip(axes, keys):
        for i, (sim, lab) in enumerate((("unity", "Unity x MuJoCo"), ("mujoco", "MuJoCo x MuJoCo (ruído)"))):
            ms = [mean_std([r[key] for r in results[mov][sim]]) for mov in MOVES]
            ax.bar(x + (i - 0.5) * 0.38, [a for a, _ in ms], 0.38, yerr=[b for _, b in ms], capsize=3,
                   color=COLORS[sim], label=lab)
        name, unit, _ = METRICS[key]
        ax.set_title(f"{name} [{unit}]", fontsize=9)
        ax.set_xticks(x, MOVES)
    axes[0].legend(fontsize=8)
    fig.suptitle("RMSE contra a média do MuJoCo (média ± desvio das 5 rodadas)")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "rmse_barras.png"), dpi=130)
    plt.close(fig)

    # RMSE por junta
    fig, ax = plt.subplots(figsize=(13, 4))
    x = np.arange(len(JOINTS))
    for i, mov in enumerate(MOVES):
        pj = np.array([r["per_joint"] for r in results[mov]["unity"]])
        ax.bar(x + (i - 1) * 0.27, pj.mean(0), 0.27, yerr=pj.std(0, ddof=1), capsize=2, label=mov)
    ax.set_xticks(x, [j.replace("_joint", "") for j in JOINTS], rotation=45)
    ax.set_ylabel("RMSE [rad]")
    ax.set_title("RMSE por junta, Unity x média do MuJoCo (média ± desvio das 5 rodadas)")
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(out, "rmse_juntas.png"), dpi=130)
    plt.close(fig)


# ---------- principal ----------

def main():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--dir", default=os.path.join(root, "logs", "experiments"))
    ap.add_argument("--out", default=os.path.join(root, "docs", "analise"))
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    data, grids, results, info = {}, {}, {}, {}
    for mov in MOVES:
        runs = {}
        for sim in SIMS:
            files = sorted(glob.glob(os.path.join(args.dir, sim, f"{mov}_rep*.csv")),
                           key=lambda p: int(re.search(r"rep(\d+)", p).group(1)))
            if not files:
                raise SystemExit(f"sem rodadas de {sim}/{mov} em {args.dir}")
            runs[sim] = [(int(re.search(r"rep(\d+)", f).group(1)), load(f)) for f in files]
        t_end = min(min(r["t_end"], r["ts"][-1]) for sim in SIMS for _, r in runs[sim])
        grid = np.arange(0.0, t_end + 1e-9, 1.0 / RATE)
        grids[mov] = grid
        data[mov] = {sim: [on_grid(r, grid) for _, r in runs[sim]] for sim in SIMS}
        ref = mean_series(data[mov]["mujoco"])
        results[mov] = {"ref": ref}
        for sim in SIMS:
            results[mov][sim] = []
            for (rep, r), s in zip(runs[sim], data[mov][sim]):
                c = compare(s, ref)
                c["juntas_fase_rad"], c["fase_ms"], c["per_joint_fase"] = phase_aligned(r, grid, ref["joints"])
                c.update(sim=sim, movimento=mov, rep=rep, repetidas_pct=r["repeated_pct"], atraso_ms=r["lag_ms"])
                results[mov][sim].append(c)
        info[mov] = (len(grid), t_end)

    keys = list(METRICS)

    # por rodada
    with open(os.path.join(args.out, "rmse_por_rodada.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["sim", "movimento", "rep", *keys, "repetidas_pct", "atraso_mediano_ms", *JOINTS])
        for mov in MOVES:
            for sim in ("unity", "mujoco"):
                for c in results[mov][sim]:
                    w.writerow([sim, mov, c["rep"], *(f"{c[k]:.6g}" for k in keys), f"{c['repetidas_pct']:.2f}",
                                f"{c['atraso_ms']:.1f}", *(f"{v:.6g}" for v in c["per_joint"])])

    # resumo movimento x métrica
    with open(os.path.join(args.out, "rmse_resumo.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["comparacao", "movimento", "metrica", "unidade", "media", "desvio", "n"])
        for sim, cmp_name in (("unity", "unity_x_mujoco_media"), ("mujoco", "mujoco_x_mujoco_media")):
            for mov in MOVES:
                for k in keys:
                    a, b = stat(k, [c[k] for c in results[mov][sim]])
                    w.writerow([cmp_name, mov, k, METRICS[k][1], f"{a:.6g}", f"{b:.6g}", len(results[mov][sim])])

    # por junta
    with open(os.path.join(args.out, "rmse_juntas.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["movimento", "junta", "unity_media_rad", "unity_desvio_rad", "unity_fase_alinhada_media_rad",
                    "unity_fase_alinhada_desvio_rad", "mujoco_ruido_media_rad"])
        for mov in MOVES:
            pu = np.array([c["per_joint"] for c in results[mov]["unity"]])
            pa = np.array([c["per_joint_fase"] for c in results[mov]["unity"]])
            pm = np.array([c["per_joint"] for c in results[mov]["mujoco"]])
            for j, jn in enumerate(JOINTS):
                w.writerow([mov, jn, f"{pu[:, j].mean():.6g}", f"{pu[:, j].std(ddof=1):.6g}", f"{pa[:, j].mean():.6g}",
                            f"{pa[:, j].std(ddof=1):.6g}", f"{pm[:, j].mean():.6g}"])

    # Markdown
    def cell(mov, sim, k):
        a, b = stat(k, [c[k] for c in results[mov][sim]])
        fmt = METRICS[k][2]
        return f"{fmt.format(a)} ± {fmt.format(b)}".replace(".", ",")

    lines = ["# RMSE Unity x MuJoCo (gerado por `scripts/analyze_rmse.py`, não edite à mão)", "",
             "Cada rodada comparada com a **média das 5 rodadas do MuJoCo**, na grade comum de 50 Hz a "
             "partir do primeiro comando. Valores: média ± desvio padrão das 5 rodadas. A coluna "
             "\"ruído MuJoCo\" compara cada rodada do MuJoCo com a mesma média (piso de repetibilidade).", ""]
    lines.append("| Métrica | Unidade | " + " | ".join(f"{m} Unity | {m} ruído MuJoCo" for m in MOVES) + " |")
    lines.append("|---|---|" + "---|---|" * len(MOVES))
    for k in keys:
        name, unit, _ = METRICS[k]
        lines.append(f"| {name} | {unit} | " + " | ".join(f"{cell(m, 'unity', k)} | {cell(m, 'mujoco', k)}"
                                                       for m in MOVES) + " |")
    lines += ["", "A defasagem de fase é periódica (0,30 s): média e desvio circulares. Por rodada da Unity (ms): "
              + "; ".join(f"{m} " + ", ".join(f"{c['fase_ms']:.0f}" for c in results[m]["unity"]) for m in MOVES) + "."]
    lines += ["", "## Robô parado, em pé (média das 15 rodadas de cada simulador)", "",
              "Início: amostra em tau = 0 (5 s depois do primeiro estado). Fim: média do último 1 s da rodada, "
              "depois de parar ou levantar.", "",
              "| Sim | Momento | z da base [m] | Inclinação (tamanho) [°] | Diferença de postura para o MuJoCo (vertical no frame do corpo) [°] "
              "| Juntas: diferença para o MuJoCo, RMS das 12 [rad] |",
              "|---|---|---|---|---|---|"]
    tail = int(RATE)
    rest, zax = {}, {}
    for sim in SIMS:
        zax[sim, "início"] = np.mean([up_in_body(s["quat"][0]) for mov in MOVES for s in data[mov][sim]], axis=0)
        zax[sim, "fim"] = np.mean([up_in_body(s["quat"][-tail:]).mean(0) for mov in MOVES for s in data[mov][sim]], axis=0)
        rest[sim, "início"] = np.array([[s["pos"][0, 2], math.degrees(s["tilt"][0]), *s["joints"][0]]
                                        for mov in MOVES for s in data[mov][sim]]).mean(0)
        rest[sim, "fim"] = np.array([[s["pos"][-tail:, 2].mean(), math.degrees(s["tilt"][-tail:].mean()),
                                      *s["joints"][-tail:].mean(0)] for mov in MOVES for s in data[mov][sim]]).mean(0)
    for when in ("início", "fim"):
        for sim in SIMS:
            v = rest[sim, when]
            dj = rms(v[2:] - rest["mujoco", when][2:])
            a, b = zax[sim, when], zax["mujoco", when]
            dz = math.degrees(math.acos(min(1.0, float(np.dot(a, b) / np.linalg.norm(a) / np.linalg.norm(b)))))
            lines.append(f"| {LABELS[sim]} | {when} | {v[0]:.4f} | {v[1]:.2f} | {dz:.2f} | {dj:.4f} |".replace(".", ","))
    lines += ["", "## RMSE por junta, Unity x média do MuJoCo [rad]", "",
              "Cru e com a fase do trote alinhada (a mesma defasagem para as 12 juntas da rodada).", "",
              "| Junta | " + " | ".join(f"{m} | {m} fase alinhada" for m in MOVES) + " |",
              "|---|" + "---|---|" * len(MOVES)]
    for j, jn in enumerate(JOINTS):
        vals = []
        for mov in MOVES:
            for key in ("per_joint", "per_joint_fase"):
                pj = np.array([c[key][j] for c in results[mov]["unity"]])
                vals.append(f"{pj.mean():.4f} ± {pj.std(ddof=1):.4f}".replace(".", ","))
        lines.append(f"| {jn} | " + " | ".join(vals) + " |")
    lines += ["", "Grade comum: " + ", ".join(f"{m} {n} amostras (0 a {t:.2f} s)".replace(".", ",")
                                             for m, (n, t) in info.items()) + "."]
    with open(os.path.join(args.out, "rmse_resumo.md"), "w") as f:
        f.write("\n".join(lines) + "\n")

    if not args.no_plot:
        plots(args.out, data, grids, results)

    for mov in MOVES:
        u = {k: stat(k, [c[k] for c in results[mov]["unity"]])[0] for k in keys}
        print(f"{mov:7s} pos_xy {u['pos_xy_m']:.3f} m  z {u['z_m']:.4f} m  ang {u['ang_deg']:.1f}°  "
              f"yaw {u['yaw_deg']:.1f}°  tilt {u['tilt_deg']:.2f}°  juntas {u['juntas_rad']:.4f} rad  "
              f"juntas_fase {u['juntas_fase_rad']:.4f} rad ({u['fase_ms']:.0f} ms)")
    print(f"saída em {args.out}")


if __name__ == "__main__":
    main()
