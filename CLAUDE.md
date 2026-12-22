# Go2 Unity Digital Twin

Gêmeo digital do quadrúpede Unitree Go2 na Unity, para a Iniciação Científica PIBIC/FAPEMIG
(UFLA, edital PRPI nº 05/2025, vigência até 28/02/2027). Escreva em português do Brasil.

## Ambiente

- Notebook Ubuntu 26.04, Ryzen 7, ~5 GB de RAM livres. Evite abrir mais de um processo pesado
  (Unity, MuJoCo, Gazebo) ao mesmo tempo.
- Unity 2022.3.62f3, Built-in Render Pipeline, Quality Low, sem sombras.
- Pacotes Unity: URDF Importer v0.5.2, ROS-TCP-Connector v0.7.0, OpenXR 1.14.3 e XR Interaction
  Toolkit 3.0.10 (Active Input Handling = Both).
- ROS 2 Lyrical e MuJoCo no mesmo computador.
- Sem acesso ao robô real nem a óculos VR por enquanto: valide em simulação (VR com o XR Device
  Simulator).

## Estrutura

- `Go2DigitalTwin/`: projeto Unity.
  - `Assets/Editor/Go2Importer.cs`: importa o URDF e monta a cena (modo batch).
  - `Assets/Editor/Go2Mirror.cs`: configura o ROS 2, monta e verifica a cena Mirror e roda o teste em Play.
  - `Assets/Scripts/Mirror/`: `MirrorController.cs` (espelho de /joint_states e /odom) e câmera.
  - `Assets/Editor/Go2Sim.cs`: monta e verifica a cena Sim e roda em Play o teste de degrau e o de trote.
  - `Assets/Scripts/Sim/`: `SimController.cs` (modo Sim: física própria seguindo /joint_commands;
    exclusivo com o MirrorController), `SimPhysicsConfig.cs` (lê e aplica o JSON de física),
    `SimStepTest.cs` (degrau com a base fixa) e `SimStatePublisher.cs` (pose da base e juntas em
    /unity/odom e /unity/joint_states, para os experimentos).
  - `Assets/Editor/Go2Sensors.cs`: põe a câmera RGB-D, o LIDAR e os pilares nas cenas Mirror e Sim
    (chamado pelos `Build*Batch`), confere os sensores nos `Verify*Batch` e roda o teste em Play.
  - `Assets/Scripts/Sensors/`: `RgbdCameraPublisher.cs` (/camera/color/image_raw rgb8 e
    /camera/depth/image_raw 32FC1 em metros, 320x240, 10 Hz), `Go2DepthMeters.shader` (profundidade),
    `LidarScanPublisher.cs` (/scan, 360 raios, 10 Hz) e `SensorStamp.cs` (header com o relógio do
    sistema). Ver `docs/sensores.md`.
  - `Assets/Editor/Go2Experiments.cs`: Sim em Play para os experimentos (`RunBatch`, chamado pelo
    `scripts/run_experiments.sh`; acrescenta o `SimStatePublisher` sem mudar a cena).
  - `Assets/Editor/Go2Package.cs`: verifica e exporta o `.unitypackage` (`VerifyBatch`,
    `ExportBatch [-go2Out <arquivo>]`, padrão `dist/Go2DigitalTwin.unitypackage`): todo o `Assets/`
    menos a `SampleScene`, confere dependências das cenas e scripts/malhas ausentes.
  - `Assets/Editor/Go2VR.cs`: liga o OpenXR (XR Management), monta e verifica a cena VR e roda o
    teste em Play com o XR Device Simulator (teclado e mouse virtuais).
  - `Assets/Scripts/VR/`: `Go2Teleop.cs` (stick esquerdo -> /cmd_vel, botão primário -> /go2/sit) e
    `Go2XRSimulatorGate.cs` (liga o simulador só sem headset). Ver `docs/vr.md`.
  - `Assets/Editor/Go2Movimentos.cs`: monta e verifica a cena Movimentos (`BuildBatch`, `VerifyBatch`) e
    roda o teste em Play (`TestBatch [-movOut <csv>] [-captureOut <png>]`, 5x Levantar/Parar/Deitar);
    desliga o XR só no Play dessa cena.
  - `Assets/Scripts/Movimentos/`: `Movimento.cs` (catálogo de movimentos: nome, quadros, duração,
    `aproximado` e fonte) e `MovimentosController.cs` (física do modo Sim sem ROS, interpola os alvos e
    mede altura, folgas e limites). Ver `docs/movimentos.md`.
  - `Assets/Samples/XR Interaction Toolkit/3.0.10/XR Device Simulator/`: amostra do XRIT. Não edite.
  - `Assets/XR/`: configuração do XR Management/OpenXR (gerada pelo `Go2VR.BuildVRBatch`).
  - `Assets/StreamingAssets/go2_physics.json`: gerado de `config/go2_physics.yaml` por
    `scripts/gen_unity_physics.py`. Não edite à mão.
  - `Assets/Physics/`: PhysicMaterial do pé, do robô e do chão (regravados pelo `BuildSimBatch`).
  - `Assets/Resources/ROSConnectionPrefab.prefab`: ROS Settings (ROS2, 127.0.0.1:10000).
  - `Assets/URDF/go2_description/`: descrição do robô (cópia de `unitree_ros`). Não edite.
  - `Assets/Scenes/Go2Twin.unity`: cena principal.
  - `Assets/Scenes/Mirror.unity`: cena do modo Mirror (regere com `Go2Mirror.BuildMirrorBatch`
    depois de um `ImportBatch`).
  - `Assets/Scenes/Sim.unity`: cena do modo Sim (regere com `Go2Sim.BuildSimBatch` depois de um
    `ImportBatch`).
  - `Assets/Scenes/VR.unity`: cena Sim + XR Origin na cabeça do robô, XR Device Simulator e
    teleoperação (regere com `Go2VR.BuildVRBatch` depois de regerar a Sim).
  - `Assets/Scenes/Movimentos.unity`: robô com botões Levantar, Deitar e Parar, sem ROS nem MuJoCo
    (regere com `Go2Movimentos.BuildBatch` depois de um `ImportBatch`).
  - As cenas Mirror, Sim e VR têm os sensores; depois de mudar `Go2Sensors.cs`, regere as três.
- `sim/simulate_python/`: fork do simulate_python do unitree_mujoco, com publisher rclpy
  (/joint_states, /odom e /joint_commands a 50 Hz), trote embutido e `step_test.py` (degrau com a
  base fixa). Roda no Python 3.14 sem o unitree_sdk2py. `--gait teleop` troca o trote fixo pelo
  comando de /cmd_vel e /go2/sit (`teleop_ros2.py`).
- `ros2_ws/`: workspace ROS 2; `src/go2_bridge` tem o launch do ROS-TCP-Endpoint e o nó
  `experiment_runner` (toca os comandos dos experimentos e grava o CSV). O clone do
  endpoint e `build/`, `install/` e `log/` não são versionados.
- `config/go2_physics.yaml`: parâmetros físicos do MJCF (cada um com a linha de origem) e a seção
  `unity_tuning` do modo Sim. Fonte única de verdade da física da Unity.
- `logs/`: `step_mujoco.csv` e `step_mujoco_meta.json` (degrau no MuJoCo), `step_unity.csv` (degrau
  na Unity), `sim_trot_unity.csv` (trote de 30 s na Unity), `movimentos_unity.csv` (teste da cena Movimentos) e `experiments/` (etapa 6:
  `{mujoco,unity}/{andar,girar,sentar}_rep{1..5}.csv`, `resumo.csv` e `resumo.md`).
- `experiments/commands/`: arquivos de comandos dos experimentos (`t,linear_x,angular_z,sit`), os
  mesmos para o MuJoCo e a Unity.
- `scripts/`: `setup_mirror.sh` (venv, clone e colcon), `run_mirror.sh` (endpoint + MuJoCo),
  `run_sim.sh` (gera o JSON de física e chama o `run_mirror.sh`), `test_sensors.sh` (endpoint +
  teste dos sensores em Play + `ros2 topic hz/echo`), `test_vr.sh` (Sim em teleop + teste da VR em
  Play + `ros2 topic echo`), `gen_unity_physics.py`
  (YAML -> JSON da Unity), `diag_gait_friction.py` (trote de teleop no MuJoCo sozinho: avanço e
  altura do pé por variante), `run_experiments.sh` (experimentos da etapa 6, um simulador por vez),
  `summarize_experiments.py` (resumo das rodadas), `test_unitypackage.sh` (importa o
  `.unitypackage` num projeto 2022.3 vazio em `/tmp` e verifica; ~1 min), `analyze_rmse.py` (etapa 7: RMSE Unity x MuJoCo,
  tabelas e gráficos em `docs/analise/`) e `compare_step.py` (compara os degraus e salva `docs/img/step_compare.png`).
- `README.md`: página pública (PT + resumo em inglês: instalação, uso, resultados, limitações,
  citação). Detalhes de implementação ficam em `docs/tecnico.md` (o antigo README).
- `LICENSE` (MIT, código original), `THIRD_PARTY_NOTICES.md` (URDF/malhas e fork do unitree_mujoco
  em BSD-3, amostra do XRIT na Unity Companion License, dependências não redistribuídas) e
  `CITATION.cff`. Ao trazer conteúdo de terceiros, registre-o no `THIRD_PARTY_NOTICES.md`.
- `dist/`: saída do `Go2Package.ExportBatch` (arquivo de release, ignorado pelo git).
- `docs/`: documentação e imagens (`tecnico.md`: ponte ROS 2, Mirror, Sim e física;
  `img/demo_mirror.webm` e `img/demo_sim.webm`: vídeos curtos; `sensores.md`: tópicos, montagem e resultado dos sensores;
  `vr.md`: VR, controles, resultado e limitações; `movimentos.md`: cena Movimentos, poses e fontes,
  teste e resultado; `velocidade.md`: Unity x MuJoCo com o mesmo
  comando e a calibração do atrito do pé; `experimentos.md`: protocolo, formato dos logs, como
  reproduzir e resultado da etapa 6; `analise.md`: método, tabela de RMSE e interpretação da etapa 7,
  com as saídas geradas em `docs/analise/`).
- `agentes/`: orquestrador com o Claude Agent SDK.
- `.claude/agents/`: subagentes do Claude Code.

## Comandos

```bash
export LD_LIBRARY_PATH=$HOME/.local/lib/unity-compat   # libxml2.so.2 e libdl.so para a Unity no Ubuntu 26.04
unity run Go2DigitalTwin -- -nographics -executeMethod Go2Importer.ImportBatch
unity run Go2DigitalTwin -- -nographics -executeMethod Go2Importer.VerifyBatch
unity run Go2DigitalTwin -- -executeMethod Go2Importer.CaptureBatch    # usa a GPU
unity run Go2DigitalTwin -- -nographics -executeMethod Go2Mirror.VerifyMirrorBatch
unity run Go2DigitalTwin -- -nographics -executeMethod Go2Sim.VerifySimBatch
unity run Go2DigitalTwin -- -nographics -executeMethod Go2VR.VerifyVRBatch
unity run Go2DigitalTwin -- -nographics -executeMethod Go2Movimentos.VerifyBatch
~/Unity/Hub/Editor/2022.3.62f3/Editor/Unity -batchmode -nographics -projectPath Go2DigitalTwin -logFile /tmp/mov.log -executeMethod Go2Movimentos.TestBatch   # Play, ~1 min
scripts/run_mirror.sh    # endpoint + MuJoCo headless; encerre com Ctrl+C ou SIGTERM
scripts/run_sim.sh       # o mesmo, para o modo Sim (regenera o go2_physics.json)
scripts/test_sensors.sh  # sensores em ROS 2 (Unity com GPU, ~1 min); SCENE=Sim para a cena Sim
scripts/run_sim.sh -- --gait teleop   # MuJoCo seguindo /cmd_vel e /go2/sit (cena VR)
scripts/test_vr.sh       # VR em ROS 2 (MuJoCo teleop + Unity com GPU, ~2,5 min)
scripts/run_experiments.sh   # etapa 6: 3 movimentos x 5 rodadas, MuJoCo e depois Unity (~15 min)
python3 scripts/summarize_experiments.py   # refaz logs/experiments/resumo.{csv,md}
~/venvs/go2-ros/bin/python scripts/analyze_rmse.py   # etapa 7: RMSE, tabelas e gráficos em docs/analise/
python3 scripts/gen_unity_physics.py     # depois de editar config/go2_physics.yaml
unity run Go2DigitalTwin -- -nographics -executeMethod Go2Package.ExportBatch   # -> dist/Go2DigitalTwin.unitypackage
scripts/test_unitypackage.sh   # importa o pacote num projeto vazio e verifica (~1 min)
```

Depois de mudar código C# ou a cena, rode o `VerifyBatch` e confira a saída antes de dizer que terminou.

## Regras

- Scripts de editor ficam em `Assets/Editor/`; scripts de runtime em `Assets/Scripts/`.
- Mantenha os arquivos `.meta` junto com os assets e nunca apague um `.meta` sozinho.
- Não faça commit de `Library/`, `Temp/`, `Logs/`, `.venv/`, `dist/` nem de chaves de API.
- Não versione e-mails pessoais nem caminhos `/home/...`; o maintainer do `go2_bridge` usa o e-mail
  noreply do GitHub.
