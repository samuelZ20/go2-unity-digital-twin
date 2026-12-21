# Resumo das rodadas (média ± desvio padrão)

Gerado por `scripts/summarize_experiments.py` a partir de `logs/experiments/*/*.csv`. Frente/lado: deslocamento do início ao fim da rodada no frame do robô no início. Rumo: guinada no fim do trecho com comando. Ver `docs/experimentos.md`.

| movimento | sim | n | frente [m] | lado [m] | distância [m] | giro [°] | rumo fim cmd [°] | z mín [m] | z final [m] | repetidas [%] |
|---|---|---|---|---|---|---|---|---|---|---|
| andar | mujoco | 5 | 2.035 ± 0.003 | 0.023 ± 0.017 | 2.036 ± 0.003 | 0.752 ± 0.519 | -0.479 ± 0.477 | 0.276 ± 0.000 | 0.304 ± 0.000 | 0.025 ± 0.056 |
| andar | unity | 5 | 2.385 ± 0.038 | 0.460 ± 0.097 | 2.430 ± 0.032 | 28.232 ± 7.535 | 27.891 ± 7.007 | 0.270 ± 0.001 | 0.303 ± 0.000 | 5.543 ± 5.213 |
| girar | mujoco | 5 | -0.133 ± 0.002 | -0.423 ± 0.002 | 0.444 ± 0.001 | 94.407 ± 0.424 | 87.955 ± 0.346 | 0.278 ± 0.000 | 0.303 ± 0.000 | 0.000 ± 0.000 |
| girar | unity | 5 | -0.099 ± 0.038 | -0.330 ± 0.018 | 0.346 ± 0.024 | 119.038 ± 2.116 | 108.877 ± 2.618 | 0.272 ± 0.002 | 0.300 ± 0.000 | 2.344 ± 2.015 |
| sentar | mujoco | 5 | 0.005 ± 0.000 | -0.000 ± 0.000 | 0.005 ± 0.000 | -0.000 ± 0.000 | -0.000 ± 0.000 | 0.106 ± 0.000 | 0.303 ± 0.000 | 0.080 ± 0.109 |
| sentar | unity | 5 | 0.012 ± 0.000 | -0.000 ± 0.000 | 0.012 ± 0.000 | 0.058 ± 0.012 | 0.058 ± 0.012 | 0.107 ± 0.000 | 0.303 ± 0.000 | 3.952 ± 2.918 |
