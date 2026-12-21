# RMSE Unity x MuJoCo (gerado por `scripts/analyze_rmse.py`, não edite à mão)

Cada rodada comparada com a **média das 5 rodadas do MuJoCo**, na grade comum de 50 Hz a partir do primeiro comando. Valores: média ± desvio padrão das 5 rodadas. A coluna "ruído MuJoCo" compara cada rodada do MuJoCo com a mesma média (piso de repetibilidade).

| Métrica | Unidade | andar Unity | andar ruído MuJoCo | girar Unity | girar ruído MuJoCo | sentar Unity | sentar ruído MuJoCo |
|---|---|---|---|---|---|---|---|
| Posição x-y | m | 0,348 ± 0,043 | 0,010 ± 0,002 | 0,078 ± 0,014 | 0,002 ± 0,001 | 0,007 ± 0,000 | 0,000 ± 0,000 |
| Altura z | m | 0,0031 ± 0,0003 | 0,0001 ± 0,0000 | 0,0058 ± 0,0006 | 0,0002 ± 0,0000 | 0,0031 ± 0,0001 | 0,0006 ± 0,0005 |
| Posição x-y-z | m | 0,348 ± 0,043 | 0,010 ± 0,002 | 0,078 ± 0,014 | 0,002 ± 0,001 | 0,007 ± 0,000 | 0,001 ± 0,000 |
| Orientação (erro angular) | ° | 18,0 ± 4,5 | 0,4 ± 0,1 | 18,0 ± 1,6 | 0,3 ± 0,1 | 1,0 ± 0,0 | 0,0 ± 0,0 |
| Guinada | ° | 17,9 ± 4,5 | 0,4 ± 0,1 | 18,0 ± 1,6 | 0,2 ± 0,1 | 0,1 ± 0,0 | 0,0 ± 0,0 |
| Inclinação (ângulo entre os eixos z do corpo) | ° | 1,89 ± 0,28 | 0,05 ± 0,01 | 1,60 ± 0,19 | 0,09 ± 0,02 | 0,98 ± 0,00 | 0,01 ± 0,01 |
| Juntas (12, agregado) | rad | 0,1044 ± 0,0292 | 0,0014 ± 0,0002 | 0,0694 ± 0,0290 | 0,0017 ± 0,0003 | 0,0220 ± 0,0005 | 0,0019 ± 0,0016 |
| Juntas, fase do trote alinhada | rad | 0,0273 ± 0,0007 | 0,0014 ± 0,0002 | 0,0224 ± 0,0010 | 0,0017 ± 0,0003 | 0,0187 ± 0,0001 | 0,0002 ± 0,0001 |
| Deslocamento de fase aplicado | ms | 86 ± 72 | 0 ± 0 | 63 ± 47 | 0 ± 0 | 38 ± 3 | 0 ± 8 |
| Erro x-y no fim | m | 0,564 ± 0,070 | 0,015 ± 0,003 | 0,104 ± 0,023 | 0,002 ± 0,001 | 0,007 ± 0,000 | 0,000 ± 0,000 |
| Erro de guinada no fim | ° | 27,5 ± 7,5 | -0,0 ± 0,5 | 24,6 ± 2,1 | 0,0 ± 0,4 | 0,1 ± 0,0 | -0,0 ± 0,0 |

A defasagem de fase é periódica (0,30 s): média e desvio circulares. Por rodada da Unity (ms): andar 92, -70, 148, 72, 30; girar 128, 52, 88, 52, -8; sentar 40, 36, 36, 36, 44.

## Robô parado, em pé (média das 15 rodadas de cada simulador)

Início: amostra em tau = 0 (5 s depois do primeiro estado). Fim: média do último 1 s da rodada, depois de parar ou levantar.

| Sim | Momento | z da base [m] | Inclinação (tamanho) [°] | Diferença de postura para o MuJoCo (vertical no frame do corpo) [°] | Juntas: diferença para o MuJoCo, RMS das 12 [rad] |
|---|---|---|---|---|---|
| MuJoCo | início | 0,3024 | 2,04 | 0,00 | 0,0000 |
| Unity | início | 0,2933 | 4,68 | 2,64 | 0,0410 |
| MuJoCo | fim | 0,3033 | 1,32 | 0,00 | 0,0000 |
| Unity | fim | 0,3019 | 1,65 | 0,36 | 0,0084 |

## RMSE por junta, Unity x média do MuJoCo [rad]

Cru e com a fase do trote alinhada (a mesma defasagem para as 12 juntas da rodada).

| Junta | andar | andar fase alinhada | girar | girar fase alinhada | sentar | sentar fase alinhada |
|---|---|---|---|---|---|---|
| FL_hip_joint | 0,0317 ± 0,0058 | 0,0199 ± 0,0008 | 0,0153 ± 0,0042 | 0,0084 ± 0,0010 | 0,0209 ± 0,0002 | 0,0208 ± 0,0002 |
| FL_thigh_joint | 0,1577 ± 0,0479 | 0,0261 ± 0,0023 | 0,0503 ± 0,0227 | 0,0136 ± 0,0012 | 0,0180 ± 0,0005 | 0,0108 ± 0,0003 |
| FL_calf_joint | 0,0997 ± 0,0251 | 0,0186 ± 0,0026 | 0,0715 ± 0,0312 | 0,0190 ± 0,0006 | 0,0209 ± 0,0014 | 0,0109 ± 0,0005 |
| FR_hip_joint | 0,0314 ± 0,0051 | 0,0199 ± 0,0011 | 0,0241 ± 0,0102 | 0,0079 ± 0,0009 | 0,0210 ± 0,0003 | 0,0208 ± 0,0003 |
| FR_thigh_joint | 0,1541 ± 0,0486 | 0,0282 ± 0,0029 | 0,1193 ± 0,0567 | 0,0240 ± 0,0034 | 0,0181 ± 0,0005 | 0,0109 ± 0,0004 |
| FR_calf_joint | 0,0998 ± 0,0226 | 0,0253 ± 0,0037 | 0,0740 ± 0,0305 | 0,0185 ± 0,0042 | 0,0209 ± 0,0014 | 0,0110 ± 0,0005 |
| RL_hip_joint | 0,0413 ± 0,0046 | 0,0309 ± 0,0012 | 0,0430 ± 0,0097 | 0,0267 ± 0,0027 | 0,0335 ± 0,0000 | 0,0332 ± 0,0000 |
| RL_thigh_joint | 0,1509 ± 0,0464 | 0,0276 ± 0,0024 | 0,0834 ± 0,0392 | 0,0250 ± 0,0024 | 0,0188 ± 0,0006 | 0,0144 ± 0,0003 |
| RL_calf_joint | 0,0669 ± 0,0187 | 0,0260 ± 0,0022 | 0,0623 ± 0,0217 | 0,0306 ± 0,0027 | 0,0148 ± 0,0013 | 0,0107 ± 0,0007 |
| RR_hip_joint | 0,0412 ± 0,0042 | 0,0332 ± 0,0014 | 0,0302 ± 0,0030 | 0,0264 ± 0,0026 | 0,0334 ± 0,0000 | 0,0331 ± 0,0000 |
| RR_thigh_joint | 0,1561 ± 0,0465 | 0,0321 ± 0,0026 | 0,1133 ± 0,0539 | 0,0230 ± 0,0042 | 0,0190 ± 0,0005 | 0,0146 ± 0,0002 |
| RR_calf_joint | 0,0686 ± 0,0171 | 0,0337 ± 0,0025 | 0,0496 ± 0,0124 | 0,0294 ± 0,0029 | 0,0148 ± 0,0013 | 0,0109 ± 0,0007 |

Grade comum: andar 750 amostras (0 a 14,98 s), girar 349 amostras (0 a 6,97 s), sentar 450 amostras (0 a 8,99 s).
