# Análise (etapa 7): RMSE entre MuJoCo e Unity

Compara os 30 logs da etapa 6 (`logs/experiments/`, ver `docs/experimentos.md`): o MuJoCo é a
referência e a Unity (modo Sim) é o gêmeo. Todos os números deste documento foram calculados dos
CSVs por `scripts/analyze_rmse.py`.

```bash
~/venvs/go2-ros/bin/python scripts/analyze_rmse.py   # ~3 s; só numpy e matplotlib, sem simulador
```

Saídas em `docs/analise/`:

- `rmse_resumo.md` e `rmse_resumo.csv`: média ± desvio padrão por movimento e métrica;
- `rmse_por_rodada.csv`: todas as métricas de cada rodada, incluindo o RMSE de cada junta;
- `rmse_juntas.csv`: RMSE por junta;
- `trajetoria_xy.png`, `altura_z.png`, `juntas.png`, `rmse_barras.png` e `rmse_juntas.png`.

## Método

1. **Tempo comum.**
   - `tau = 0` é a primeira amostra com comando não nulo da rodada. Os arquivos de comando põem isso
     em `t = 1 s`.
   - Cada estado vai para o instante do seu `header.stamp`, convertido para o relógio do runner pelo
     menor atraso `t - stamp` da rodada.
   - Só entram amostras com `stamp` novo, porque na Unity até 11,6% das amostras repetem o estado
     anterior.
   - Cada série é interpolada linearmente numa grade de 50 Hz, de `tau = 0` até o fim mais curto das
     10 rodadas do movimento: andar 0 a 14,98 s, girar 0 a 6,97 s, sentar 0 a 8,99 s.
   - Para interpolar o quaternion, o sinal é mantido contínuo e o resultado é normalizado.
2. **Posição inicial e frame.**
   - O `odom` de cada simulador tem a sua própria origem. Por isso a posição é o deslocamento desde
     `tau = 0`, girado para o rumo inicial do robô: x para a frente, y para a esquerda.
   - `z` é a altura absoluta da base. O chão é o mesmo, então a diferença de altura em pé conta como
     erro.
   - Do quaternion só sai a guinada inicial. Rolamento e arfagem ficam absolutos, porque a gravidade
     é a mesma. O erro angular é o ângulo da rotação entre as duas orientações, `2·acos|q₁·q₂|`, que
     não muda com o sinal do quaternion.
3. **Referência.**
   - Cada rodada é comparada com a **média das 5 rodadas do MuJoCo** na grade, não com a rodada de
     mesmo número: a rodada k da Unity não tem nenhuma relação com a rodada k do MuJoCo.
   - O MuJoCo é quase determinístico. A coluna "ruído MuJoCo" compara cada rodada dele com a mesma
     média e serve de piso.
4. **Métricas.**
   - Posição: RMSE da distância x-y, de z e da distância x-y-z.
   - Orientação: erro angular total, só guinada e só inclinação. A inclinação é o ângulo entre os
     eixos z do corpo nos dois simuladores: rolamento e arfagem juntos, com direção, sem a guinada.
   - Juntas: RMSE de cada uma das 12 juntas e o agregado (raiz da média dos quadrados das 12).
   - Erro no fim da janela, para separar o que se acumula ao longo do tempo.
5. **O que é comparável.**
   - Guinada e posição x-y se acumulam: um rumo que desvia no começo faz o erro de posição crescer
     até o fim. Por isso z, inclinação e juntas aparecem separados.
   - As juntas aparecem também com a **fase do trote alinhada**. A fase vem do tempo de simulação do
     MuJoCo desde que o processo subiu, módulo 0,30 s (`go2_gait.py`). Na rodada da Unity esse
     instante depende de quanto a Unity demorou a abrir, então a fase no início do comando é
     aleatória.
   - O script testa deslocamentos de até ±0,15 s (meio período, em passos de 2 ms) e fica com o de
     menor RMSE. É um parâmetro ajustado, então essa métrica é um **limite inferior** do erro: ela
     mostra só a diferença de forma e amplitude.
   - A defasagem é periódica (+150 ms equivale a -150 ms). Por isso a média e o desvio dela são
     circulares.

## Resultado

Unity contra a média do MuJoCo, média ± desvio padrão das 5 rodadas. As linhas "ruído MuJoCo"
comparam cada rodada do MuJoCo com a mesma média.

| Movimento | Posição x-y [m] | z [m] | Orientação [°] | Guinada [°] | Inclinação [°] | Juntas [rad] | Juntas, fase alinhada [rad] |
|---|---|---|---|---|---|---|---|
| andar | 0,348 ± 0,043 | 0,0031 ± 0,0003 | 18,0 ± 4,5 | 17,9 ± 4,5 | 1,89 ± 0,28 | 0,1044 ± 0,0292 | 0,0273 ± 0,0007 |
| girar | 0,078 ± 0,014 | 0,0058 ± 0,0006 | 18,0 ± 1,6 | 18,0 ± 1,6 | 1,60 ± 0,19 | 0,0694 ± 0,0290 | 0,0224 ± 0,0010 |
| sentar | 0,007 ± 0,000 | 0,0031 ± 0,0001 | 1,0 ± 0,0 | 0,1 ± 0,0 | 0,98 ± 0,00 | 0,0220 ± 0,0005 | 0,0187 ± 0,0001 |
| andar, ruído MuJoCo | 0,010 ± 0,002 | 0,0001 ± 0,0000 | 0,4 ± 0,1 | 0,4 ± 0,1 | 0,05 ± 0,01 | 0,0014 ± 0,0002 | 0,0014 ± 0,0002 |
| girar, ruído MuJoCo | 0,002 ± 0,001 | 0,0002 ± 0,0000 | 0,3 ± 0,1 | 0,2 ± 0,1 | 0,09 ± 0,02 | 0,0017 ± 0,0003 | 0,0017 ± 0,0003 |
| sentar, ruído MuJoCo | 0,000 ± 0,000 | 0,0006 ± 0,0005 | 0,0 ± 0,0 | 0,0 ± 0,0 | 0,01 ± 0,01 | 0,0019 ± 0,0016 | 0,0002 ± 0,0001 |

**Erro no fim da janela (Unity):**

- andar: 0,564 ± 0,070 m em x-y e 27,5 ± 7,5° de guinada.
- girar: 0,104 ± 0,023 m e 24,6 ± 2,1°.
- sentar: 0,007 m e 0,1°.

**Defasagem que melhor alinha as juntas (Unity, média e desvio circulares):**

| Movimento | Média ± desvio | Por rodada |
|---|---|---|
| andar | 86 ± 72 ms | 92, -70, 148, 72, 30 ms |
| girar | 63 ± 47 ms | 128, 52, 88, 52, -8 ms |
| sentar | 38 ± 3 ms | 40, 36, 36, 36, 44 ms |

No sentar não há trote, então essa defasagem estima o atraso da cadeia de comando até a Unity. A
incerteza é da ordem de 17 ms, porque o `stamp` da Unity pode estar até ~17 ms depois do passo de
física.

**Robô parado, em pé** (média das 15 rodadas de cada simulador):

| Sim | Momento | z da base | Inclinação (tamanho) | Diferença de postura para o MuJoCo | Juntas, diferença para o MuJoCo (RMS das 12) |
|---|---|---|---|---|---|
| MuJoCo | início (`tau = 0`) | 0,3024 m | 2,04° | — | — |
| Unity | início (`tau = 0`) | 0,2933 m | 4,68° | 2,64° | 0,041 rad |
| MuJoCo | fim (último 1 s) | 0,3033 m | 1,32° | — | — |
| Unity | fim (último 1 s) | 0,3019 m | 1,65° | 0,36° | 0,008 rad |

A diferença de postura é o ângulo entre as verticais vistas no frame do corpo: rolamento e arfagem, sem
a guinada. O "início" é só 5 s depois do primeiro estado. Nesse momento a Unity ainda não assentou: no fim da
rodada, parada de novo, a diferença cai para 1,4 mm, 0,36° de postura e 0,008 rad nas juntas.

O RMSE de cada junta, cru e com a fase alinhada, está em `docs/analise/rmse_resumo.md`:

- Antes de alinhar a fase, a coxa (`*_thigh_joint`) tem o maior erro no andar: 0,15 a 0,16 rad.
- Depois de alinhar, todas as juntas ficam entre 0,019 e 0,034 rad no andar.

![Trajetória x-y](analise/trajetoria_xy.png)

![Altura da base](analise/altura_z.png)

![Juntas representativas](analise/juntas.png)

![RMSE por movimento](analise/rmse_barras.png)

![RMSE por junta](analise/rmse_juntas.png)

## Interpretação

- **Onde bate:**
  - **Sentar e levantar.** A altura segue a do MuJoCo com RMSE de 3 mm, a inclinação com 1,0° e as
    juntas com 0,022 rad (1,3°).
  - Parte do erro vem do começo da rodada: em `tau = 0` a Unity ainda não assentou. Está 9 mm mais
    baixa, com 2,64° de diferença de postura e 0,041 rad nas juntas (`altura_z.png`). Parada no fim, a
    diferença cai para 1,4 mm, 0,36° e 0,008 rad.
  - Outra parte é um atraso de ~38 ms (± ~17 ms) na cadeia de comando.
  - O alinhamento quase não muda o RMSE dos quadris (`*_hip_joint`). Nos de trás (0,033 rad), o
    erro vem quase todo desse começo ainda não assentado. Nos da frente (0,021 rad), o desvio é perto
    de constante, ~0,02 rad.
- **Juntas no trote.**
  - O RMSE cru (0,10 rad no andar, 0,07 no girar) vem quase todo da fase aleatória do trote, não do
    gêmeo.
  - Com a fase alinhada, cai para 0,027 e 0,022 rad (~1,5°), com todas as juntas entre 0,008 e
    0,034 rad: a forma e a amplitude das juntas são parecidas (`juntas.png`).
- **Altura no trote.** O RMSE de z fica abaixo de 6 mm nos três movimentos. No girar, a Unity oscila
  mais fundo (`altura_z.png`). O RMSE de inclinação fica entre 1,6° e 1,9°.
- **Onde não bate: o rumo.**
  - No andar, a Unity puxa para a esquerda e termina com 27,5° de guinada a mais. Isso dá 0,35 m de
    RMSE de posição e 0,56 m de erro no fim.
  - No girar, ela gira 24,6° a mais.
  - O erro de orientação (18°) é quase todo de guinada.
  - O trote é em malha aberta, sem correção de rumo. Uma pequena diferença de contato pé-chão entre o
    PhysX e o MuJoCo vira um desvio que se acumula. O atrito calibrado em `docs/velocidade.md` acerta
    a velocidade para a frente, não o rumo.
  - O RMSE de posição cresce com a duração da janela. Ele não é inflado pelo frame, porque a origem e
    o rumo foram alinhados em `tau = 0`.
- **Limitações:**
  - São só 5 rodadas por movimento.
  - A Unity varia bem mais entre rodadas que o MuJoCo. No andar, o RMSE de posição da Unity varia
    ±0,043 m entre rodadas e o de orientação ±4,5°. Já cada rodada do MuJoCo fica a só 0,010 m e
    0,4° da média dele.
  - O `stamp` da Unity pode estar até ~17 ms depois do passo de física.
  - O RMSE com a fase alinhada é otimista, porque é um ajuste.
  - A comparação é entre dois simuladores, sem o robô real.
