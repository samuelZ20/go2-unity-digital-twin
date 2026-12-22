# Go2 Unity Digital Twin

Gêmeo digital do quadrúpede **Unitree Go2** na Unity 2022.3, ligado ao **MuJoCo** por **ROS 2**.
Feito na Iniciação Científica PIBIC/FAPEMIG (UFLA). Licença [MIT](LICENSE).

![Go2 espelhando o MuJoCo na Unity](docs/img/mirror.png)

> **English summary.** A Unity 2022.3 digital twin of the Unitree Go2 quadruped, connected to a
> MuJoCo simulation through ROS 2 (ROS-TCP-Connector/Endpoint). It has two modes: **Mirror** (Unity
> replays the MuJoCo robot's joints and pose) and **Sim** (Unity runs its own PhysX physics and follows
> the MuJoCo trot controller's joint targets and gains). It also includes simulated sensors (RGB-D
> camera and 2D LIDAR published to ROS 2), a VR scene with egocentric view and teleoperation (OpenXR,
> tested only with the XR Device Simulator), and a reproducible experiment comparing Unity against
> MuJoCo (walk, turn, sit). Main result: joint RMSE of 0.019 to 0.027 rad after phase alignment, but the
> Unity robot's heading drifts (about 18° RMSE while walking). Everything was validated in simulation
> only: no real robot and no VR headset. Tested on Ubuntu 26.04 with Unity 2022.3.62f3, ROS 2 Lyrical
> and MuJoCo 4.2.0. The Unity project can also be imported as a `.unitypackage` (see below). Code is
> MIT; third-party assets keep their own licenses (see `THIRD_PARTY_NOTICES.md`).

## O que é

- **Modo Mirror:** o MuJoCo simula o Go2 trotando e publica `/joint_states` e `/odom` a 50 Hz; a
  Unity recebe pelo ROS-TCP-Connector e repete a pose e as 12 juntas (erro medido de 0,0 mm e
  0,0000 rad).
- **Modo Sim:** a Unity tem física própria (PhysX, `ArticulationBody`) e só recebe do MuJoCo os
  alvos e ganhos do controlador de trote (`/joint_commands`). Os parâmetros físicos saem de uma fonte
  única, `config/go2_physics.yaml`, com a linha de origem de cada valor no MJCF.
- **Sensores:** câmera RGB-D (`/camera/color/image_raw`, `/camera/depth/image_raw`, 320x240, 10 Hz)
  e LIDAR 2D (`/scan`, 360 raios, 10 Hz) publicados pela Unity em ROS 2.
- **VR:** cena com a câmera na cabeça do robô e teleoperação pelos controles (`/cmd_vel` e
  `/go2/sit`), com o MuJoCo seguindo os comandos.
- **Experimentos:** andar, girar e sentar, 5 rodadas cada, no MuJoCo e na Unity, com o mesmo arquivo
  de comandos, e análise de RMSE entre os dois.

Fluxo dos dados:

```mermaid
flowchart LR
  M[MuJoCo<br/>sim/simulate_python] -- /joint_states /odom /joint_commands --> E[ROS-TCP-Endpoint<br/>ROS 2]
  E -- TCP 10000 --> U[Unity<br/>Mirror / Sim / VR]
  U -- /camera/* /scan /unity/* --> E
  U -- /cmd_vel /go2/sit --> E
  E -- /cmd_vel /go2/sit --> M
```

## Requisitos

| Item | Versão testada | Observação |
|---|---|---|
| Ubuntu | 26.04 (x86_64) | outras versões não foram testadas; no 26.04 a Unity precisa de bibliotecas extras (ver abaixo) |
| Unity | 2022.3.62f3 | instale pelo Unity Hub |
| ROS 2 | Lyrical (`/opt/ros/lyrical`, Python 3.14) | com `colcon` |
| MuJoCo | 4.2.0 (pip) | instalado num venv pelo `scripts/setup_mirror.sh` |
| unitree_mujoco | commit `1eb6642` | só o modelo `unitree_robots/go2` é usado |
| Memória | ~5 GB livres | rode um processo pesado por vez (Unity ou viewer do MuJoCo) |

Os pacotes Unity (ROS-TCP-Connector v0.7.0, URDF Importer v0.5.2, XR Interaction Toolkit 3.0.10 e
OpenXR 1.14.3) são baixados sozinhos pelo Package Manager ao abrir o projeto.

## Instalação

1. **Clone este repositório e o unitree_mujoco:**

   ```bash
   git clone https://github.com/samuelZ20/go2-unity-digital-twin.git
   git clone https://github.com/unitreerobotics/unitree_mujoco.git ~/unitree_mujoco
   # outro caminho: export UNITREE_MUJOCO_DIR=/caminho/do/unitree_mujoco
   ```

2. **Prepare o lado ROS 2 e MuJoCo** (uma vez): cria o venv `~/venvs/go2-ros` (Python do sistema
   com `--system-site-packages` + `mujoco==4.2.0` e `matplotlib`), clona o ROS-TCP-Endpoint em
   `ros2_ws/src/` e compila o `ros2_ws`.

   ```bash
   cd go2-unity-digital-twin
   scripts/setup_mirror.sh
   ```

3. **Abra o projeto Unity:** Unity Hub > *Add* > pasta `Go2DigitalTwin/`, com a versão 2022.3.62f3.
   A primeira abertura baixa os pacotes e importa os assets (alguns minutos).

4. **Só no Ubuntu 26.04:** a Unity 2022.3 pede `libxml2.so.2` e `libicu*.so.74`, que o 26.04 não
   tem. Extraia esses arquivos dos pacotes do Ubuntu 24.04 (`libxml2_2.9.14+dfsg-1.3ubuntu3.10`,
   `libicu74_74.2-1ubuntu3.3`) numa pasta, por exemplo `~/.local/lib/unity-compat`, e rode a Unity com
   `LD_LIBRARY_PATH=$HOME/.local/lib/unity-compat`. Para o Play com o URDF Importer (Assimp), crie
   também o link `ln -s /usr/lib/x86_64-linux-gnu/libdl.so.2 ~/.local/lib/unity-compat/libdl.so`.
   Nada no sistema é alterado.

5. **Confira** (modo batch, sem interface):

   ```bash
   export LD_LIBRARY_PATH=$HOME/.local/lib/unity-compat   # só no 26.04
   unity run Go2DigitalTwin -- -nographics -executeMethod Go2Importer.VerifyBatch
   ```

   Os scripts de teste chamam o editor em `~/Unity/Hub/Editor/2022.3.62f3/Editor/Unity`; alguns
   aceitam outro caminho na variável `UNITY_EDITOR`.

### Alternativa: importar o `.unitypackage`

O arquivo `Go2DigitalTwin.unitypackage` (anexo da release; gerado em `dist/`) traz cenas, scripts,
URDF, física e a amostra do XR Device Simulator. Um `.unitypackage` não leva pacotes nem
configurações do projeto, então, num projeto 2022.3 novo:

1. Em `Packages/manifest.json`, acrescente:

   ```json
   "com.unity.robotics.ros-tcp-connector": "https://github.com/Unity-Technologies/ROS-TCP-Connector.git?path=/com.unity.robotics.ros-tcp-connector#v0.7.0",
   "com.unity.robotics.urdf-importer": "https://github.com/Unity-Technologies/URDF-Importer.git?path=/com.unity.robotics.urdf-importer#v0.5.2",
   "com.unity.xr.interaction.toolkit": "3.0.10",
   "com.unity.xr.openxr": "1.14.3"
   ```

2. *Assets > Import Package > Custom Package* e escolha o arquivo.
3. *Robotics > ROS Settings > Protocol: ROS2* (põe o define `ROS2`, necessário para falar com o ROS 2).
4. *Project Settings > Player > Active Input Handling: Both*.
5. Para VR, ligue o OpenXR em *Project Settings > XR Plug-in Management* (aba Standalone) e
   acrescente as cenas `Go2Twin`, `Mirror`, `Sim` e `VR` em *File > Build Settings*.

`scripts/test_unitypackage.sh` testa esse caminho: cria um projeto vazio, faz os passos 1 a 4 em
batch, importa o pacote, confere que compila sem erro e que as quatro cenas não têm scripts
ausentes, malhas nulas nem dependências fora do pacote. Ele não testa o Play com ROS 2.

Fora deste repositório, só o Play das cenas, `Go2Importer.VerifyBatch` e `Go2Package.VerifyBatch`
funcionam. Os outros métodos de editor (`Go2Mirror`, `Go2Sim`, `Go2VR`, `Go2Sensors`) leem arquivos
do repositório, como `config/go2_physics.yaml`, e falham num projeto que só importou o pacote.

## Como rodar

Em todos os casos o lado ROS 2/MuJoCo fica num terminal e a Unity abre depois. Pare tudo com Ctrl+C.

| O quê | Terminal (ROS 2 + MuJoCo) | Unity |
|---|---|---|
| **Mirror** | `scripts/run_mirror.sh` | cena `Assets/Scenes/Mirror.unity` > Play |
| **Sim** | `scripts/run_sim.sh` | cena `Assets/Scenes/Sim.unity` > Play |
| **Sensores** | `scripts/run_mirror.sh` (ou `run_sim.sh`) | cena Mirror ou Sim > Play; veja com `ros2 topic hz /scan` |
| **VR** | `scripts/run_sim.sh -- --gait teleop` | cena `Assets/Scenes/VR.unity` > Play |
| **Movimentos** | (nenhum: sem ROS 2 nem MuJoCo) | cena `Assets/Scenes/Movimentos.unity` > Play > botões Levantar, Deitar e Parar ([docs/movimentos.md](docs/movimentos.md)) |
| **Experimentos** | `scripts/run_experiments.sh` (chama a Unity em batch, ~15 min) | (não abra a Unity) |

- No Mirror e no Sim, o canto superior direito mostra a taxa dos tópicos (~50 Hz).
- **VR sem óculos:** o XR Device Simulator liga sozinho. Left Shift + W/S anda, Left Shift + A/D
  gira, Left Shift + B deita/levanta, botão direito do mouse + arrastar mexe a cabeça.
- **Testes automáticos em batch** (sem interface): `scripts/test_sensors.sh`, `scripts/test_vr.sh`
  e os testes de Play descritos em [docs/tecnico.md](docs/tecnico.md).
- **Análise:** depois dos experimentos, `~/venvs/go2-ros/bin/python scripts/analyze_rmse.py` refaz as
  tabelas e os gráficos em `docs/analise/`.

Vídeos curtos: [Mirror](docs/img/demo_mirror.webm) e [Sim](docs/img/demo_sim.webm).

## Principais resultados

RMSE da Unity (modo Sim) contra a média do MuJoCo, média ± desvio padrão de 5 rodadas por movimento
([docs/analise.md](docs/analise.md)):

| Movimento | Posição x-y [m] | z [m] | Orientação [°] | Guinada [°] | Inclinação [°] | Juntas [rad] | Juntas, fase alinhada [rad] |
|---|---|---|---|---|---|---|---|
| andar | 0,348 ± 0,043 | 0,0031 ± 0,0003 | 18,0 ± 4,5 | 17,9 ± 4,5 | 1,89 ± 0,28 | 0,1044 ± 0,0292 | 0,0273 ± 0,0007 |
| girar | 0,078 ± 0,014 | 0,0058 ± 0,0006 | 18,0 ± 1,6 | 18,0 ± 1,6 | 1,60 ± 0,19 | 0,0694 ± 0,0290 | 0,0224 ± 0,0010 |
| sentar | 0,007 ± 0,000 | 0,0031 ± 0,0001 | 1,0 ± 0,0 | 0,1 ± 0,0 | 0,98 ± 0,00 | 0,0220 ± 0,0005 | 0,0187 ± 0,0001 |
| andar, ruído MuJoCo | 0,010 ± 0,002 | 0,0001 ± 0,0000 | 0,4 ± 0,1 | 0,4 ± 0,1 | 0,05 ± 0,01 | 0,0014 ± 0,0002 | 0,0014 ± 0,0002 |

![RMSE por movimento](docs/analise/rmse_barras.png)

O que isso quer dizer:

- **Altura e inclinação batem bem:** z dentro de ~6 mm e inclinação abaixo de 2°.
- **O rumo é o ponto fraco:** a Unity gira diferente do MuJoCo no trote, e o erro de guinada cresce
  com o tempo (no fim do andar: 0,564 ± 0,070 m em x-y e 27,5 ± 7,5° de guinada). É esse erro que
  domina o RMSE de posição.
- **Juntas:** cru, até ~0,10 rad no andar, porque o trote da Unity sai de fase; alinhando a fase, o
  RMSE fica em 0,027 rad no andar, 0,022 no girar e 0,019 no sentar.
- **Atraso da cadeia de comando** MuJoCo -> ROS 2 -> Unity: ~38 ms (incerteza da ordem de 17 ms).

Limitações desta comparação:

- São só 5 rodadas por movimento, e a Unity varia bem mais entre rodadas que o MuJoCo.
- O RMSE com fase alinhada é otimista, porque é um ajuste.
- O `stamp` da Unity pode estar até ~17 ms depois do passo de física.
- É uma comparação entre dois simuladores; não há medida no robô real.

Outros resultados (teste de degrau Unity x MuJoCo com RMSE de 0,004 rad, sensores, VR) estão em
[docs/tecnico.md](docs/tecnico.md), [docs/sensores.md](docs/sensores.md) e [docs/vr.md](docs/vr.md).

## Estrutura

```
Go2DigitalTwin/              projeto Unity 2022.3
  Assets/Editor/             scripts de editor em modo batch (importar, montar e verificar cenas, pacote)
  Assets/Scripts/            runtime: Mirror/, Sim/, Sensors/, VR/
  Assets/Scenes/             Go2Twin, Mirror, Sim, VR
  Assets/URDF/               descrição do Go2 (unitree_ros, BSD-3) e materiais
  Assets/Samples/            XR Device Simulator (XR Interaction Toolkit, Unity Companion License)
sim/simulate_python/         MuJoCo + publisher ROS 2 (fork do unitree_mujoco) e trote embutido
ros2_ws/src/go2_bridge/      launch do ROS-TCP-Endpoint e nó experiment_runner
config/go2_physics.yaml      parâmetros físicos (fonte única da física da Unity)
experiments/commands/        comandos dos experimentos (t, linear_x, angular_z, sit)
logs/                        degraus, trote e experimentos (CSV)
scripts/                     instalação, execução, testes e análise
docs/                        documentação técnica, resultados e imagens
agentes/                     orquestrador com o Claude Agent SDK usado no desenvolvimento
```

Documentação:

- [docs/tecnico.md](docs/tecnico.md): ponte ROS 2, convenções de frame, modos Mirror e Sim, física.
- [docs/sensores.md](docs/sensores.md): câmera RGB-D e LIDAR.
- [docs/vr.md](docs/vr.md): VR, controles e limitações.
- [docs/velocidade.md](docs/velocidade.md): calibração do atrito do pé.
- [docs/experimentos.md](docs/experimentos.md): protocolo e logs dos experimentos.
- [docs/analise.md](docs/analise.md): método e resultado do RMSE.

## Limitações

- **Sem robô real:** tudo foi validado só em simulação (Unity contra MuJoCo). Não há conexão com o
  Go2 físico nem medida dele.
- **Sem óculos VR:** a VR foi testada só com o XR Device Simulator (teclado e mouse).
- **OpenXR Standalone só tem suporte em Windows x64 e macOS.** No Linux a cena VR roda com o
  simulador; para óculos reais, abra o projeto num Windows com o runtime do headset.
- O trote é um controlador simples em malha aberta, sem realimentação de equilíbrio.
- No modo Sim a Unity diverge no rumo (ver resultados); a física da Unity e a do MuJoCo não são
  equivalentes (por exemplo, a armature vira inércia do link na Unity).
- Testado só em Ubuntu 26.04 com ROS 2 Lyrical.

## Como citar

```bibtex
@software{samuel_go2_unity_digital_twin_2026,
  author  = {Samuel},
  title   = {Go2 Unity Digital Twin: gêmeo digital do Unitree Go2 na Unity com ROS 2 e MuJoCo},
  year    = {2026},
  url     = {https://github.com/samuelZ20/go2-unity-digital-twin},
  note    = {Iniciação Científica PIBIC/FAPEMIG, UFLA}
}
```

Os mesmos dados estão em [CITATION.cff](CITATION.cff) (o GitHub mostra o botão "Cite this
repository").

## Licença

Código e documentação originais: [MIT](LICENSE). A descrição do robô (URDF e malhas da Unitree), o
fork do `unitree_mujoco` e a amostra do XR Interaction Toolkit mantêm as próprias licenças; ver
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
