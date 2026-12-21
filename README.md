# Go2 Unity Digital Twin

Gêmeo digital do quadrúpede **Unitree Go2** na Unity, parte do projeto que já
integra ROS 2 e MuJoCo.

![Go2 importado na Unity](docs/img/go2_importado.png)

## Conteúdo

- `Go2DigitalTwin/`: projeto Unity **2022.3.62f3** (Built-in Render Pipeline, Quality Low, sem sombras)
  - `Assets/URDF/go2_description/`: descrição do robô (cópia de `unitree_ros/robots/go2_description`)
  - `Assets/Editor/Go2Importer.cs`: importa o URDF (eixo Y, Mesh Decomposer Unity), deixa a base imóvel, cria o chão e salva a cena
  - `Assets/Scenes/Go2Twin.unity`: cena com o Go2
  - `Assets/Editor/Go2Mirror.cs`, `Assets/Scripts/Mirror/` e `Assets/Scenes/Mirror.unity`: modo Mirror (ver abaixo)
- Pacotes: URDF Importer v0.5.2 e ROS-TCP-Connector v0.7.0
- `sim/simulate_python/`: fork do `unitree_mujoco/simulate_python` que publica `/joint_states` e `/odom` em ROS 2
- `ros2_ws/src/go2_bridge/`: launch do ROS-TCP-Endpoint (`endpoint.launch.py`)
- `scripts/`: `setup_mirror.sh` (instala) e `run_mirror.sh` (endpoint + MuJoCo)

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

O ROS-TCP-Endpoint (branch `main-ros2`, v0.7.0) repassa esses tópicos para a Unity em
`127.0.0.1:10000`.

### Dependências

- ROS 2 Lyrical em `/opt/ros/lyrical` (Python 3.14, RMW padrão `rmw_cyclonedds_cpp`) e `colcon`.
- `~/unitree_mujoco` (só o modelo `unitree_robots/go2` é usado; o caminho muda com `UNITREE_MUJOCO_DIR`).
- venv `~/venvs/go2-ros`: Python 3.14 do sistema com `--system-site-packages` (para enxergar o
  `rclpy`) + `mujoco==4.2.0` do PyPI. É criado pelo `scripts/setup_mirror.sh`.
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

### Convenções de frame

- O mundo do MuJoCo já é z para cima e x para a frente (igual ao FLU/ENU do ROS), então
  `odom` é o próprio mundo do MuJoCo, sem rotação extra.
- Quaternion: o MuJoCo guarda `qpos[3:7]` como `(w, x, y, z)`; a mensagem ROS usa `(x, y, z, w)`.
  A conversão é feita em `sim/simulate_python/ros2_state_publisher.py`.
- Twist (REP 105): no freejoint, `qvel[0:3]` é linear no frame do mundo (rotacionada para `base`)
  e `qvel[3:6]` é angular já no frame do corpo.
- Juntas: radianos, mesmo sentido do URDF (thigh positivo leva o pé para trás; calf é negativo).

## Modo Mirror (Unity)

![Go2 espelhando o MuJoCo na Unity](docs/img/mirror.png)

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

## Agentes de IA

O projeto usa subagentes do Claude Code (`.claude/agents/`) e um orquestrador com o
Claude Agent SDK (`agentes/`). Veja [agentes/README.md](agentes/README.md).

## Licença

[Apache 2.0](LICENSE). A descrição do robô em `Assets/URDF/go2_description` vem do
repositório `unitree_ros` da Unitree e mantém a licença original dele (BSD, segundo o `package.xml`).
