# Go2 Unity Digital Twin: documentação técnica

Detalhes de implementação do gêmeo digital (ponte ROS 2, modos Mirror e Sim, física). A visão
geral, a instalação e os resultados estão no [README](../README.md).

![Go2 importado na Unity](img/go2_importado.png)

## Conteúdo

- `Go2DigitalTwin/`: projeto Unity **2022.3.62f3** (Built-in Render Pipeline, Quality Low, sem sombras)
  - `Assets/URDF/go2_description/`: descrição do robô (cópia de `unitree_ros/robots/go2_description`)
  - `Assets/Editor/Go2Importer.cs`: importa o URDF (eixo Y, Mesh Decomposer Unity), deixa a base imóvel, cria o chão e salva a cena
  - `Assets/Scenes/Go2Twin.unity`: cena com o Go2
  - `Assets/Editor/Go2Mirror.cs`, `Assets/Scripts/Mirror/` e `Assets/Scenes/Mirror.unity`: modo Mirror (ver abaixo)
  - `Assets/Editor/Go2Sim.cs`, `Assets/Scripts/Sim/`, `Assets/Physics/`, `Assets/StreamingAssets/go2_physics.json`
    e `Assets/Scenes/Sim.unity`: modo Sim (ver abaixo)
- Pacotes: URDF Importer v0.5.2 e ROS-TCP-Connector v0.7.0
- `sim/simulate_python/`: fork do `unitree_mujoco/simulate_python` que publica `/joint_states` e `/odom` em ROS 2
- `ros2_ws/src/go2_bridge/`: launch do ROS-TCP-Endpoint (`endpoint.launch.py`)
- `config/go2_physics.yaml`: parâmetros físicos do MJCF (com a linha de origem) e ajuste da Unity
- `logs/`: testes de degrau (`step_mujoco.csv`, `step_unity.csv`) e trote na Unity (`sim_trot_unity.csv`)
- `scripts/`: `setup_mirror.sh` (instala), `run_mirror.sh` (endpoint + MuJoCo), `run_sim.sh`
  (o mesmo, regenerando o JSON de física), `gen_unity_physics.py` (YAML -> JSON da Unity) e
  `compare_step.py` (gráfico e métricas do degrau)

## Uso pelo Unity CLI (modo batch)

```bash
# Necessário no Ubuntu 26.04: a Unity 2022.3 pede libxml2.so.2 (ver abaixo)
export LD_LIBRARY_PATH=$HOME/.local/lib/unity-compat

# Reimportar o robô e regravar a cena
unity run Go2DigitalTwin -- -nographics -executeMethod Go2Importer.ImportBatch

# Conferir a cena (malhas, scripts, base imóvel)
unity run Go2DigitalTwin -- -nographics -executeMethod Go2Importer.VerifyBatch

# Capturar a câmera da cena para docs/img/go2_importado.png (usa a GPU)
unity run Go2DigitalTwin -- -executeMethod Go2Importer.CaptureBatch
```

### Compatibilidade com Ubuntu 26.04

O Ubuntu 26.04 só traz `libxml2.so.16`. A pasta `~/.local/lib/unity-compat` contém
`libxml2.so.2` (2.9.14) e `libicu*.so.74`, extraídas dos pacotes oficiais do Ubuntu 24.04
(`libxml2_2.9.14+dfsg-1.3ubuntu3.10`, `libicu74_74.2-1ubuntu3.3`). Não mexe no sistema.

## Ponte ROS 2 e modo Mirror (Parte A: MuJoCo -> ROS 2 -> endpoint)

O MuJoCo simula o Go2 trotando e publica, a partir do próprio `mjData`:

| Tópico | Tipo | Taxa | Conteúdo |
|---|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | 50 Hz | 12 juntas com os nomes do URDF (`FL_hip_joint` ... `RR_calf_joint`), `position` = qpos [rad], `velocity` = qvel [rad/s], `effort` = torque do atuador [N.m] |
| `/odom` | `nav_msgs/Odometry` | 50 Hz | `frame_id: odom`, `child_frame_id: base`; pose do freejoint da base; twist no frame `base` |
| `/tf` | `tf2_msgs/TFMessage` | 50 Hz | `odom -> base` (para o RViz) |
| `/joint_commands` | `sensor_msgs/JointState` | 50 Hz | comando do PD do trote: `position` = alvo [rad], `velocity` = kd, `effort` = kp (ver abaixo) |

O ROS-TCP-Endpoint (branch `main-ros2`, v0.7.0) repassa esses tópicos para a Unity em
`127.0.0.1:10000`.

### Dependências

- ROS 2 Lyrical em `/opt/ros/lyrical` (Python 3.14, RMW padrão `rmw_cyclonedds_cpp`) e `colcon`.
- `~/unitree_mujoco` (só o modelo `unitree_robots/go2` é usado; o caminho muda com `UNITREE_MUJOCO_DIR`).
- venv `~/venvs/go2-ros`: Python 3.14 do sistema com `--system-site-packages` (para enxergar o
  `rclpy`) + `mujoco==4.2.0` e `matplotlib` do PyPI. É criado pelo `scripts/setup_mirror.sh`.
- [ROS-TCP-Endpoint](https://github.com/Unity-Technologies/ROS-TCP-Endpoint/tree/main-ros2),
  clonado em `ros2_ws/src/ROS-TCP-Endpoint` pelo script de setup (fica fora do git, no `.gitignore`).
  Funciona sem alterações no Lyrical (só mostra avisos de depreciação do setuptools e
  "MultiThreadedExecutor is used with a single thread").

### Como compilar e rodar

```bash
scripts/setup_mirror.sh      # uma vez: venv, clone do endpoint, colcon build do ros2_ws
scripts/run_mirror.sh        # endpoint (127.0.0.1:10000) + MuJoCo headless com o Go2 trotando
```

- `scripts/run_mirror.sh --viewer` abre o viewer do MuJoCo (evite com a Unity aberta: ~5 GB de RAM).
- `scripts/run_mirror.sh --no-endpoint` sobe só o simulador.
- Argumentos depois de `--` vão para o simulador, por exemplo
  `scripts/run_mirror.sh -- --steer 0` (anda reto) ou `-- --gait stand` (só fica em pé).
- Variáveis: `ROS_DOMAIN_ID` (padrão 0), `ROS_IP` (padrão 127.0.0.1), `ROS_TCP_PORT` (padrão 10000).
- Ctrl+C encerra o endpoint e o simulador (cada um roda no próprio grupo de processos).
  Fora de um terminal (script em segundo plano, `timeout`), encerre com SIGTERM: o bash lançado
  em segundo plano por outro shell não interativo herda o SIGINT ignorado.
- A descoberta DDS fica restrita à máquina (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`).

Para conferir, em outro terminal (`source /opt/ros/lyrical/setup.bash`):

```bash
ros2 topic hz /joint_states          # ~50 Hz
ros2 topic hz /odom                  # ~50 Hz
ros2 topic echo /joint_states --once # 12 nomes do URDF
ros2 topic hz /joint_commands        # ~50 Hz
ros2 topic echo /joint_commands --once
ss -ltnp | grep 10000                # endpoint escutando
```

### Arquitetura e escolha de DDS / ROS_DOMAIN_ID

- O simulador é um fork de `unitree_mujoco/simulate_python` em `sim/simulate_python/`
  (`unitree_mujoco_ros2.py`). O publisher rclpy fica **dentro do loop de simulação**: a cada
  passo (dt = 5 ms, sincronizado com o relógio de parede) ele confere o tempo de simulação e
  publica a cada 20 ms (50 Hz). As juntas são resolvidas por nome (`mj_name2id`,
  `jnt_qposadr`, `jnt_dofadr`); os nomes do `go2.xml` já são iguais aos do URDF, e a
  tradução fica explícita em `config.URDF_TO_MJCF_JOINT`.
- **Por que o simulador não carrega o unitree_sdk2py:** o `rclpy` do Lyrical só existe para o
  Python 3.14, e o unitree_sdk2py exige o `cyclonedds` Python 0.10.2, que não funciona no 3.14:
  a compilação falha por causa de `_Py_IsFinalizing` (removido no 3.13) e, mesmo contornando
  isso, o import quebra (`TypeError: Member TRY_CONSTRUCT1 is not defined`), porque as anotações
  de classe passaram a ser avaliadas de forma adiada no 3.14 (PEP 649/749). O venv antigo do SDK
  (`~/venvs/go2`, Python 3.11) não consegue importar o `rclpy`. Então o fork roda no 3.14 sem o
  SDK, e o `LowCmd` vira um controlador embutido (`go2_gait.py`) com a mesma lei PD do
  `unitree_sdk2py_bridge` (`tau = kp (q_des - q) + kd (dq_des - dq)`). Como não há DDS do SDK no
  processo, não existe conflito de DDS.
- **ROS_DOMAIN_ID = 0** (padrão do ROS) para o simulador e o endpoint. O SDK da Unitree no
  `unitree_mujoco` original usa o domínio 1 (`config.DOMAIN_ID = 1`, interface `lo`), então os dois
  podem coexistir sem misturar tópicos. A Unity não usa DDS: ela fala TCP com o endpoint, que
  precisa estar no mesmo `ROS_DOMAIN_ID` do simulador.

### Controlador de marcha

O `unitree_mujoco` não tem controlador de caminhada (o `example/python/stand_go2.py` só levanta e
abaixa). O `go2_gait.py` faz um trote em malha aberta: começa no keyframe `home` (agachado; o
qpos0 do MJCF tem o joelho fora do limite e o robô tomba), levanta até a pose do `stand_go2.py`,
e depois trota com pares diagonais (FL+RR / FR+RL), período 0,30 s, passo 0,12 m, altura do
corpo 0,30 m, IK analítica de 2 elos e PD com kp = 60, kd = 2. Com `--steer 0.25` (padrão) os
passos do lado direito são maiores e o robô anda em círculo (raio de ~0,5 m, ~0,17 m/s, ~18°/s),
o que faz o yaw passar por todos os ângulos e ajuda a validar o quaternion na Unity. A cena
remove os degraus da `scene.xml` original (`config.FLAT_GROUND`).

### Tópico /joint_commands (comandos do trote para o modo Sim)

O controlador de trote embutido publica, a 50 Hz e no mesmo instante (`header.stamp`) do
`/joint_states`, o comando que ele aplicou no último passo de física. Tipo:
[`sensor_msgs/JointState`](https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/JointState.msg),
com `name` igual ao do `/joint_states` (mesmos 12 nomes do URDF, mesma ordem):

| Campo | Conteúdo | Unidade |
|---|---|---|
| `name[i]` | nome da junta (`FL_hip_joint` ... `RR_calf_joint`) | |
| `position[i]` | alvo `q_des` da junta | rad |
| `velocity[i]` | **kd** (ganho derivativo) da junta | N.m.s/rad |
| `effort[i]` | **kp** (ganho proporcional) da junta | N.m/rad |

Lei de controle no MuJoCo: `tau = kp (q_des - q) + kd (0 - dq)`, saturada no `ctrlrange` do
`go2.xml` (23,7 N.m no quadril e na coxa, 45,43 N.m no joelho). Valores atuais: kp = 60 e
kd = 2 em todas as juntas; durante o levantar (primeiros 1,2 s) o kp sobe de 20 a 60.

Por que `JointState` e não `trajectory_msgs/JointTrajectoryPoint`: o
[`JointTrajectoryPoint`](https://github.com/ros2/common_interfaces/blob/rolling/trajectory_msgs/msg/JointTrajectoryPoint.msg)
não tem os nomes das juntas (eles ficam no `JointTrajectory` que o contém), e nenhum dos dois tem
campo de ganho. O `JointState` traz os nomes, já é usado pela Unity no `/joint_states` e tem os três
vetores de mesmo tamanho exigidos pela mensagem. Como a velocidade desejada e o torque de
feedforward do trote são sempre zero, `velocity` e `effort` foram reaproveitados para kd e kp
(mnemônico: kd multiplica o erro de velocidade). Atenção: não leia `velocity`/`effort` do
`/joint_commands` como velocidade/torque. Com `--gait none` o tópico não é publicado.

### Parâmetros físicos e teste de degrau (referência para o modo Sim)

- `config/go2_physics.yaml`: limites de torque, damping, armature, frictionloss, atritos do pé e do
  chão, passo de tempo, integrador, massas e o kp/kd do trote, cada um com o arquivo e a linha do
  `go2.xml`/`scene.xml` (ou do código) de onde saiu. A seção `unity_tuning` é preenchida na Parte B.
- Teste de degrau com a base fixa (não precisa do ROS 2 nem do endpoint):

  ```bash
  cd sim/simulate_python
  ~/venvs/go2-ros/bin/python unitree_mujoco_ros2.py --step-test FL_thigh_joint 0.3
  ```

  O tronco fica soldado ao mundo a 0,8 m (o freejoint é removido numa cópia do modelo, via
  `MjSpec`), todas as juntas começam na pose nominal do trote (hip 0, thigh 0,7895, calf -1,5790 rad)
  com o mesmo PD (kp = 60, kd = 2) e, em t = 0,2 s, o alvo da junta escolhida passa para
  pose nominal + amplitude; o teste dura 1,2 s. `logs/step_mujoco.csv` (cabeçalho
  `t,target,position`, em s e rad) tem uma linha por passo de física (dt = 5 ms, 200 Hz; mude com
  `--timestep`), e `logs/step_mujoco_meta.json` guarda os parâmetros e as métricas (valor final,
  overshoot, tempo de subida 10-90 %, acomodação 2 %). Outro arquivo: `--step-out ARQ.csv`.

### Convenções de frame

- O mundo do MuJoCo já é z para cima e x para a frente (igual ao FLU/ENU do ROS), então
  `odom` é o próprio mundo do MuJoCo, sem rotação extra.
- Quaternion: o MuJoCo guarda `qpos[3:7]` como `(w, x, y, z)`; a mensagem ROS usa `(x, y, z, w)`.
  A conversão é feita em `sim/simulate_python/ros2_state_publisher.py`.
- Twist (REP 105): no freejoint, `qvel[0:3]` é linear no frame do mundo (rotacionada para `base`)
  e `qvel[3:6]` é angular já no frame do corpo.
- Juntas: radianos, mesmo sentido do URDF (thigh positivo leva o pé para trás; calf é negativo).

## Modo Mirror (Unity)

![Go2 espelhando o MuJoCo na Unity](img/mirror.png)

A cena `Assets/Scenes/Mirror.unity` recebe `/joint_states` e `/odom` pelo ROS-TCP-Connector e faz o
gêmeo repetir o Go2 do MuJoCo.

### Reprodução em 3 comandos

```bash
scripts/setup_mirror.sh      # 1) uma vez: venv, ROS-TCP-Endpoint, colcon build
scripts/run_mirror.sh        # 2) endpoint 127.0.0.1:10000 + MuJoCo headless (deixe rodando)
# 3) Unity Hub > abrir Go2DigitalTwin > cena Assets/Scenes/Mirror.unity > Play
```

No canto superior direito aparece a taxa recebida de cada tópico (~50 Hz). Para o passo 3 sem
interface gráfica, há um teste de integração que entra em Play, compara a Unity com as mensagens
e salva `docs/img/mirror.png`. Ele chama o editor direto porque o `unity run` acrescenta `-quit`,
que fecha a Unity antes de o Play começar:

```bash
export LD_LIBRARY_PATH=$HOME/.local/lib/unity-compat
~/Unity/Hub/Editor/2022.3.62f3/Editor/Unity -batchmode -projectPath "$PWD/Go2DigitalTwin" \
  -logFile - -executeMethod Go2Mirror.PlayTestBatch -mirrorSeconds 14   # "TESTE OK" no fim
```

### Montagem e verificação (batch)

```bash
unity run Go2DigitalTwin -- -nographics -executeMethod Go2Mirror.BuildMirrorBatch   # regrava a cena Mirror
unity run Go2DigitalTwin -- -nographics -executeMethod Go2Mirror.VerifyMirrorBatch  # confere cena e ROS
```

- `Assets/Editor/Go2Mirror.cs`: põe o define `ROS2` no PlayerSettings (Standalone), o mesmo que o
  menu *Robotics > ROS Settings* faz ao escolher o protocolo ROS2; cria
  `Assets/Resources/ROSConnectionPrefab.prefab` (127.0.0.1:10000, conecta ao iniciar, sem `/tf`);
  abre a `Go2Twin`, acrescenta o `ROSConnection`, o `MirrorController` e a câmera que segue o robô,
  e salva como `Mirror.unity` (no Build Settings, depois da `Go2Twin`). Se a `Go2Twin` for
  reimportada, rode o `BuildMirrorBatch` de novo.
- As mensagens `sensor_msgs/JointState`, `nav_msgs/Odometry`, `geometry_msgs`, `std_msgs/Header` e
  `builtin_interfaces/Time` já vêm no ROS-TCP-Connector v0.7.0; com o define `ROS2` o `Header` fica
  sem `seq`. Nenhuma mensagem precisou ser gerada.
- `Assets/Scripts/Mirror/MirrorController.cs`: assina os dois tópicos, guarda a última mensagem e
  aplica no `FixedUpdate`. A flag `mirrorMode` liga e desliga o espelho.
- `Assets/Scripts/Mirror/MirrorCameraFollow.cs`: câmera com deslocamento fixo que acompanha o `base`.

### Convenções

- **Pose (FLU -> Unity):** só pelo ROSGeometry (`position.From<FLU>()`, `orientation.From<FLU>()`),
  o que dá posição Unity = (−y, z, x) e quaternion Unity = (−qy, qz, qx, −qw).
- **Raiz:** o `ArticulationBody` raiz é o link `base` (filho do GameObject `go2_description` criado
  pelo URDF Importer), o mesmo frame do `child_frame_id` do `/odom`. Ele fica `immovable` e é
  movido com `TeleportRoot`, que usa coordenadas de mundo; por isso o deslocamento do GameObject pai
  não interfere e não há offset a compensar. O importador converte cada link com `Ros2Unity`, então
  o quaternion identidade do ROS deixa o robô olhando para +z na Unity (sem giro de 90°). Para pôr
  o frame `odom` em outro lugar da cena, use o campo `odomFrame`.
- **Juntas:** o nome da junta URDF fica em `UrdfJoint.jointName`, no GameObject do link filho
  (`FL_thigh_joint` está em `FL_thigh`). O mapa nome -> `ArticulationBody` é gravado na cena. O
  ângulo em rad vai direto para `jointPosition` (com `jointVelocity = 0`). O importador usa
  `anchorRotation = FromToRotation(X, −eixo_unity)`, o que já compensa a troca de mão (ROS destro,
  Unity canhoto). Por isso `jointPosition` positivo é a rotação positiva do URDF e
  `MirrorController.JointSign = +1`, sem inverter nenhuma junta.
- **Drives e física:** o espelho não depende dos drives. O alvo do `xDrive` recebe o mesmo ângulo só
  para não puxar a junta de volta. Com `mirrorMode` ligado, a gravidade e os colisores do robô ficam
  desligados, para o chão não empurrar os pés. O `Controller` (teclado) do URDF Importer fica
  desativado.

### Validação (teste de integração em batch, com o `run_mirror.sh` rodando)

| Item | Resultado |
|---|---|
| Taxa recebida na Unity | `/joint_states` 50 Hz, `/odom` 50 Hz (mínimo de 6 amostras) |
| Posição do `base` x `/odom` convertido à mão | erro 0,0 mm |
| Rotação do `base` | erro 0,00°; yaw ROS = yaw Unity (−92,9°, −53,4°, ..., 96,6°) |
| Cabeça (`Head_upper`) na direção certa | erro 0,0 mm (corpo não está girado) |
| 12 juntas: `jointPosition` e ângulo medido nos Transforms x `/joint_states` | erro máx 0,0000 rad, mesmo sinal |
| Pé mais baixo durante o trote | y ≈ 0,02 m (raio da esfera do pé) |

## Modo Sim (Unity com física própria)

![Teste de degrau: Unity x MuJoCo](img/step_compare.png)

Na cena `Assets/Scenes/Sim.unity` o Go2 da Unity anda com a física do PhysX: a raiz é móvel, a
gravidade e os contatos estão ligados e cada junta segue, com o próprio `xDrive`, os alvos e ganhos
que o trote do MuJoCo publica em `/joint_commands`. O MuJoCo serve só de "controlador"; a Unity não
recebe pose nem ângulos medidos.

### Reprodução em 3 comandos

```bash
scripts/setup_mirror.sh      # 1) uma vez: venv (com matplotlib), ROS-TCP-Endpoint, colcon build
scripts/run_sim.sh           # 2) gera o JSON de física + endpoint + MuJoCo headless (deixe rodando)
# 3) Unity Hub > abrir Go2DigitalTwin > cena Assets/Scenes/Sim.unity > Play
```

No canto superior direito aparecem o modo, a taxa de `/joint_commands` (~50 Hz), a altura do corpo
e, como referência, a altura do Go2 no MuJoCo (`/odom`). Sem interface gráfica, o passo 3 vira um
teste que fica 30 s em Play e grava `logs/sim_trot_unity.csv`:

```bash
export LD_LIBRARY_PATH=$HOME/.local/lib/unity-compat
~/Unity/Hub/Editor/2022.3.62f3/Editor/Unity -batchmode -nographics -projectPath "$PWD/Go2DigitalTwin" \
  -logFile - -executeMethod Go2Sim.PlayTestBatch -simSeconds 30     # "TESTE OK" no fim
```

### Teste de degrau e calibração

```bash
(cd sim/simulate_python && ~/venvs/go2-ros/bin/python unitree_mujoco_ros2.py --step-test FL_thigh_joint 0.3)  # -> logs/step_mujoco.csv
~/Unity/Hub/Editor/2022.3.62f3/Editor/Unity -batchmode -nographics -projectPath "$PWD/Go2DigitalTwin" \
  -logFile - -executeMethod Go2Sim.StepTestBatch                    # -> logs/step_unity.csv
~/venvs/go2-ros/bin/python scripts/compare_step.py                  # -> docs/img/step_compare.png
```

O teste da Unity (`Assets/Scripts/Sim/SimStepTest.cs`) repete o do MuJoCo: base soldada a 0,8 m,
12 juntas paradas na pose nominal do trote com kp = 60 e kd = 2, degrau de +0,3 rad na
`FL_thigh_joint` em t = 0,2 s, 1,2 s de duração (parâmetros lidos do `logs/step_mujoco_meta.json`),
avançando com `Physics.Simulate` no passo do YAML. Para varrer ajustes numa única execução da Unity:
`-stepVariants "nome:campo=valor,campo=valor;..." -stepSweepDir DIR` (campos do `go2_physics.json`).

| | MuJoCo (dt 5 ms) | Unity PhysX (dt 2 ms) |
|---|---|---|
| Tempo de subida 10-90 % | 55,6 ms | 61,0 ms |
| Overshoot | 0,53 % | 1,30 % |
| Erro em regime (gravidade) | 0,0097 rad | 0,0096 rad |
| RMSE Unity x MuJoCo (0-1,2 s) | | 0,0039 rad (0,23°) |

A mesma comparação no quadril e na canela valida a armature dessas juntas (opções
`-stepJoint <junta> -stepAmp <rad> -stepOut <csv>` do `StepTestBatch` e
`compare_step.py --mujoco ... --meta ... --unity ... --out ...`):

| Degrau | Subida MuJoCo | Subida Unity | Overshoot MuJoCo / Unity | RMSE |
|---|---|---|---|---|
| `FL_hip_joint` +0,3 rad | 54,6 ms | 57,4 ms | 1,5 % / 2,0 % | 0,0040 rad |
| `FL_calf_joint` −0,3 rad | 67,6 ms | 69,1 ms | 0 % / 0 % | 0,0042 rad |

Gráficos: `docs/img/step_compare_hip.png` e `docs/img/step_compare_calf.png`. Limitação: na
Unity a armature vira inércia do link, então com a base livre ela também pesa na rolagem e na
arfagem do tronco, o que não acontece no MuJoCo (detalhes em `config/go2_physics.yaml`).

### Parâmetros físicos: uma fonte só

`config/go2_physics.yaml` é a única fonte de verdade. A Unity não lê YAML, então
`scripts/gen_unity_physics.py` (chamado pelo `run_sim.sh`) gera
`Assets/StreamingAssets/go2_physics.json`, que o `SimController` lê no `Awake`. O JSON guarda o
SHA-256 do YAML e o `Go2Sim.VerifySimBatch` acusa um JSON desatualizado. Os valores escolhidos para
a Unity, com o motivo de cada um, estão na seção `unity_tuning` do YAML. Resumo:

- **Unidades da `ArticulationDrive` (2022.3):** `target` em graus
  ([doc](https://docs.unity3d.com/2022.3/Documentation/ScriptReference/ArticulationDrive-target.html)),
  `stiffness` em N.m/rad
  ([doc](https://docs.unity3d.com/2022.3/Documentation/ScriptReference/ArticulationDrive-stiffness.html)),
  `damping` em N.m.s/rad
  ([doc](https://docs.unity3d.com/2022.3/Documentation/ScriptReference/ArticulationDrive-damping.html)).
  Só o alvo é convertido (rad -> grau); kp e kd entram sem conversão. O degrau confirma: com
  stiffness = kp·π/180 a coxa cede 0,36 rad sob o próprio peso; com stiffness = kp o erro em regime
  é igual ao do MuJoCo. Sinal e eixo das juntas: os mesmos do Mirror (`JointSign = +1`).
- **Drive:** stiffness = kp, damping = kd + damping da junta do MJCF (0,1), forceLimit = limite de
  torque do MJCF (23,7 / 23,7 / 45,43 N.m).
- **Passo:** `fixedDeltaTime` = 0,002 s (500 Hz); solver 6/1 (o padrão; 20/4 não mudou nada no degrau).
- **Armature (0,01):** a `ArticulationBody` da 2022.3 não tem; é somada à inércia do link filho em
  torno do eixo da junta, no quadril e no joelho (na coxa não, porque a inércia somada ao joelho já
  gira com a coxa).
- **frictionloss (0,2 N.m):** a `jointFriction` da Unity é outro tipo de atrito; o atrito seco é
  emulado com um par de torques por passo (`SimPhysicsConfig.ApplyFrictionLoss`).
- **Massas:** os 9 links sem `<inertial>` no URDF (`*_calflower`, `*_calflower1`, `front_camera`)
  recebiam do URDF Importer 1 kg e inércia 1 kg.m² cada; ficam com 0,001 kg. O amortecimento de
  corpo do importador (0,05) foi zerado.
- **Atrito:** pé 0,3 com `frictionCombine = Minimum`, chão 1,0 (`Average`): a Unity usa o modo de
  maior prioridade (Minimum), dando 0,3. O MuJoCo usa 0,4 (o pé tem `priority`), mas com o mesmo
  0,4 a Unity andava metade da distância: o 0,3 foi calibrado para as duas andarem o mesmo com o
  mesmo comando (ver [docs/velocidade.md](velocidade.md)). Os demais colisores do robô têm
  atrito 0 (`condim 1` no MJCF).
- **Comandos de 50 Hz no passo de 500 Hz:** o último alvo é mantido (`command_mode: hold`); o modo
  `linear` interpola entre os dois últimos (com 20 ms de atraso). Ao chegar o primeiro comando o
  robô vai da pose atual ao alvo em 1 s.

### Montagem e verificação (batch)

```bash
unity run Go2DigitalTwin -- -nographics -executeMethod Go2Sim.BuildSimBatch    # regrava a cena Sim
unity run Go2DigitalTwin -- -nographics -executeMethod Go2Sim.VerifySimBatch   # cena, JSON, materiais, drives
```

- `Assets/Editor/Go2Sim.cs`: monta a cena a partir da `Go2Twin` (raiz móvel, `ROSConnection`,
  `SimController`, câmera que segue o robô, `PhysicMaterial` de `Assets/Physics/` no chão e no robô),
  verifica, e roda o degrau e o trote em Play.
- `Assets/Scripts/Sim/SimController.cs`: modo Sim. Assina `/joint_commands` (e `/odom`, só para a
  tela), aplica os alvos nos `xDrive` no `FixedUpdate` e mostra modo, Hz e altura na tela.
- `Assets/Scripts/Sim/SimPhysicsConfig.cs`: lê o JSON e aplica drives, massas, armature, atrito e
  materiais. `Assets/Scripts/Sim/SimStepTest.cs`: teste de degrau.
- **Sim e Mirror são exclusivos:** com um `SimController` ativo, ele desliga qualquer
  `MirrorController` da cena e o `MirrorController` também se desliga no próprio `Awake`.

### Validação (trote de 30 s em batch, com o `run_sim.sh` rodando)

| Item | Resultado |
|---|---|
| Taxa de `/joint_commands` na Unity | 49-51 Hz |
| Altura do corpo (Unity) | mín 0,270 / média 0,279 / máx 0,284 m, desvio 0,0032 m |
| Altura no MuJoCo no mesmo período (`/odom`) | mín 0,279 / média 0,282 / máx 0,284 m |
| Deriva da altura (5 s iniciais x finais) | 0,279 -> 0,279 m |
| Inclinação máxima do tronco | 6,4° (não caiu) |
| Caminho percorrido | 5,5 m (anda em círculo, como no MuJoCo com `--steer 0.25`; MuJoCo 5,1 m, ver [docs/velocidade.md](velocidade.md)) |
| Tempo físico / tempo real | 1,000 |

## Agentes de IA

O projeto usa subagentes do Claude Code (`.claude/agents/`) e um orquestrador com o
Claude Agent SDK (`agentes/`). Veja [agentes/README.md](../agentes/README.md).

## Licença

Código original sob [MIT](../LICENSE). Conteúdo de terceiros (URDF e malhas da Unitree, fork do
`unitree_mujoco`, amostra do XR Interaction Toolkit) mantém a licença própria: ver
[THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md).
