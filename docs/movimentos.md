# Cena Movimentos: Levantar, Deitar e Parar

Cena da Unity em que o Go2 levanta, deita e para com botões na tela. Roda só no Play da Unity,
**sem ROS 2 e sem MuJoCo**: a física é a mesma do modo Sim (`go2_physics.json`), mas os alvos das
juntas vêm de um catálogo de poses dentro da própria Unity.

![Cena Movimentos depois do Levantar](img/movimentos.png)

## Como abrir e usar

1. Unity Hub > projeto `Go2DigitalTwin` (Unity 2022.3.62f3).
2. Na janela *Project*, abra `Assets/Scenes/Movimentos.unity` (duplo clique).
3. Aperte **Play** (triângulo no topo). O robô começa deitado.
4. No painel do canto superior esquerdo, clique:
   - **Levantar (aproximado)**: fica em pé (corpo a ~0,30 m) em 1,5 s;
   - **Deitar (aproximado)**: deita com o corpo apoiado no chão (~0,10 m) em 1,5 s;
   - **Parar**: interrompe o movimento e trava as juntas onde estão os alvos naquele instante.
5. Abaixo dos botões aparecem o movimento atual, a altura do corpo e a inclinação.

Não precisa abrir terminal nem óculos VR. O XR (OpenXR) não é iniciado no Play desta cena: o
`Go2MovimentosSemXR` desliga o *Initialize XR on Startup* só na memória durante esse Play e devolve
o valor ao sair (a cena VR continua igual).

Para regerar a cena: menu *Go2 > Montar cena Movimentos* ou, em batch,
`unity run Go2DigitalTwin -- -nographics -executeMethod Go2Movimentos.BuildBatch` (depois de um
`Go2Importer.ImportBatch`, se a cena `Go2Twin` mudou).

## Movimentos

"Aproximado" quer dizer que os ângulos vêm de fontes abertas e do nosso simulador, não do controle
oficial do Go2 (o `sport_mode` da Unitree é fechado). A interface mostra "(aproximado)" no botão.

| Movimento | Aproximado | Pose final (hip, thigh, calf) [rad], nas 4 pernas | Duração | Fonte |
|---|---|---|---|---|
| Levantar | sim | (0; 0,7894649; -1,5789297) | 1,5 s, smoothstep | `sim/simulate_python/go2_gait.py:76` (`body_height = 0.30`) e `:133` (`leg_ik(0.0, -body_height)`), coxa e canela de 0,213 m em `:35-36` |
| Deitar | sim | (0; 1,9; -2,60) | 1,5 s, smoothstep | `SIT_POSE` de `sim/simulate_python/go2_gait.py:47` (0; 1,36; -2,65), ajustada (ver abaixo) |
| Parar | não | mantém os alvos atuais | imediato | sem ângulos |

- Duração e interpolação: as mesmas do deitar/levantar do trote (`go2_gait.py:48`, `SIT_BLEND_S = 1.5`,
  e o smoothstep de `:228`). Cada passo interpola dos alvos atuais até a pose final e corta nos limites
  do URDF.
- **Por que o Deitar não é a `SIT_POSE` exata:** com (1,36; -2,65) as pernas sustentam o corpo e, com o
  kp 60 do `go2_physics.json`, o joelho cede ~0,07 rad e passava do limite do URDF (`calf` mínimo
  -2,7227 rad, `go2_description.urdf:160`) em até 0,005 rad no teste. Com a coxa em 1,9 e o joelho em
  -2,60, os pés ficam ~6 cm para trás, o corpo apoia no chão (como o Go2 real deitado) e o joelho fica
  com pelo menos 0,02 rad de folga. O corpo fica a 0,104 m (a `SIT_POSE` dava 0,107 m,
  `docs/velocidade.md:66`).
- **Divergência de fonte:** o comentário de `go2_gait.py:46` diz que a `SIT_POSE` vem do `stand_go2.py`
  da Unitree, mas lá a pose deitada é (±0,0473455; 1,22187; -2,44375)
  (`unitree_mujoco/example/python/stand_go2.py:17-20`, commit `1eb6642`), com o corpo bem mais alto, e
  a pose em pé é (±0,00571868; 0,608813; -1,21763) (`:11-14`). Não usamos essas poses porque a tarefa
  pede o corpo a ~0,11 m deitado e ~0,30 m em pé, as alturas medidas no nosso simulador; a pose deitada
  ajustada dá 0,104 m.

### Acrescentar um movimento

O catálogo fica em `Go2DigitalTwin/Assets/Scripts/Movimentos/Movimento.cs`
(`MovimentosCatalogo.Todos`). Cada entrada tem `nome`, `descricao`, `aproximado`, `fonte` e uma lista de
`quadros` (duração em s e os 12 alvos em rad, na ordem FL, FR, RL, RR × hip, thigh, calf). Depois de
acrescentar, rode `Go2Movimentos.BuildBatch` (cria o botão) e `Go2Movimentos.VerifyBatch` (confere os
limites do URDF e a fonte).

## Teste automático

```bash
export LD_LIBRARY_PATH=$HOME/.local/lib/unity-compat   # só no Ubuntu 26.04
unity run Go2DigitalTwin -- -nographics -executeMethod Go2Movimentos.VerifyBatch
# Play em batch (o "unity run" põe -quit, então chame o editor direto):
~/Unity/Hub/Editor/2022.3.62f3/Editor/Unity -batchmode -nographics -projectPath Go2DigitalTwin \
  -logFile /tmp/movimentos.log -executeMethod Go2Movimentos.TestBatch
# sem -nographics e com -captureOut <png> ele também salva a captura de tela (usa a GPU)
```

O `TestBatch` entra em Play e clica os botões pela própria UI (`Button.onClick`), 5 ciclos de:
Levantar (interrompido em 0,75 s), Parar, Levantar, Parar em pé, Deitar (interrompido em 0,75 s),
Parar e Deitar. Ele falha (código de saída 1) se:

- a altura do corpo sair de [0,28; 0,32] m em pé ou de [0,09; 0,12] m deitado (o robô nasce a 0,13 m,
  então a pose inicial só passa se ele pousar);
- depois de um Parar, os alvos mudarem ou, passados 0,5 s para o embalo acabar, a altura mudar mais de
  5 mm em 1 s;
- um pé ou outro colisor ficar mais de 2 mm abaixo do chão, ou o corpo inclinar mais de 10°;
- uma junta passar mais de 0,001 rad do limite do URDF;
- aparecer qualquer erro ou aviso no Console desde a entrada em Play.

As medidas valem para o pouso inicial e para os movimentos, separadas. Ele grava
`logs/movimentos_unity.csv` (20 Hz: tempo, último botão, altura, inclinação e os 12 alvos).

Resultado (2026-12-22, com e sem GPU, iguais):

| Medida | Valor |
|---|---|
| Deitado (início e fim de cada ciclo) | z = 0,104 m |
| Em pé (5 ciclos) | z = 0,304 m |
| Parar no meio do Levantar | z ~0,21 m, dz = 0,0000 m em 1 s, alvos sem mudança |
| Parar em pé | z 0,304 m, dz = 0,0000 m em 1 s, alvos sem mudança |
| Parar no meio do Deitar | z ~0,21 m, dz = 0,0000 m em 1 s, alvos sem mudança |
| Menor folga até um limite do URDF | 0,023 rad (pouso) e 0,034 rad (movimentos), `calf` |
| Menor folga pé-chão e corpo-chão | 0,0000 m (encostado, sem penetração) |
| Inclinação máxima | 2,7° |
| Cliques | Levantar 10, Parar 15, Deitar 10; 61 s de física |
| Console | 0 erros e 0 avisos |

## Limitações

- Poses aproximadas (ver acima); nenhuma veio do controle oficial do Go2.
- Sem ROS 2: esta cena não publica nem lê tópicos. Para o robô seguindo o MuJoCo, use Mirror ou Sim.
- No Ubuntu 26.04, o Play desta cena (e de qualquer cena com o URDF Importer) precisa do link
  `libdl.so` na pasta `unity-compat` (ver o passo 4 da instalação no README); sem ele, o Console mostra
  `DllNotFoundException: libdl.so`.
