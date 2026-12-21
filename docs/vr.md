# VR: visão egocêntrica e teleoperação (etapa 5)

OpenXR + XR Interaction Toolkit na Unity, com a câmera do operador na cabeça do Go2 e os controles
de VR comandando o robô por ROS 2. Sem óculos: tudo foi validado com o XR Device Simulator.

## Pacotes

| Pacote | Versão | Para quê |
| --- | --- | --- |
| `com.unity.xr.openxr` | 1.14.3 | runtime OpenXR (loader ligado para Standalone, perfis Oculus Touch e Khronos Simple) |
| `com.unity.xr.interaction.toolkit` | 3.0.10 | XR Device Simulator e XR Origin (o 3.0.11 pede `com.unity.ugui` 2.0.0, que não existe na 2022.3) |
| dependências | Input System 1.14.0, XR Management 4.4.0, XR Core Utils 2.5.2 | entrada, loader e XR Origin |

- `Active Input Handling` = Both (Input System para o XR, o legado continua para o resto).
- A amostra "XR Device Simulator" do XRIT está copiada em
  `Go2DigitalTwin/Assets/Samples/XR Interaction Toolkit/3.0.10/XR Device Simulator/` (versionada).
- Configuração do XR em `Go2DigitalTwin/Assets/XR/` e `ProjectSettings/XRPackageSettings.asset`,
  gerada pelo `Go2VR.ConfigureXR` (chamado pelo `BuildVRBatch`).

## Cena VR (`Assets/Scenes/VR.unity`)

Gerada por `Go2VR.BuildVRBatch` a partir da `Sim.unity` (física da Unity seguindo o
`/joint_commands` do MuJoCo, sensores e pilares iguais). Diferenças:

- A câmera de terceira pessoa sai. Entra um **XR Origin** filho do link `base`, na posição da câmera
  frontal do Go2, ROS (0,33; 0; 0,045) m = Unity (0; 0,045; 0,33). A câmera principal tem um
  `TrackedPoseDriver` **só de rotação** (`<XRHMD>/centerEyeRotation`): o operador olha em volta com a
  cabeça, e a posição é sempre a do robô (anda, balança e deita com ele). `CameraYOffset` = 0.
- **XR Device Simulator** (prefab da amostra), salvo desligado. O `Go2XRSimulatorGate` liga o
  simulador no Play só se nenhum loader XR iniciou; com óculos e runtime OpenXR ele fica desligado,
  para não remover o HMD real nem tomar o teclado.
- **Go2Teleop** (`Assets/Scripts/VR/Go2Teleop.cs`):

| Controle | Simulador (teclado) | ROS 2 |
| --- | --- | --- |
| stick esquerdo, frente/trás | Left Shift + W / S | `/cmd_vel` `linear.x` = y × 0,5 m/s |
| stick esquerdo, lados | Left Shift + A / D | `/cmd_vel` `angular.z` = −x × 1,0 rad/s (direita = girar à direita) |
| botão primário (A/X) | Left Shift + B | `/go2/sit` (`std_msgs/Bool`) alterna deitar/levantar |
| cabeça | botão direito do mouse + arrastar | (só a vista) |

  Zona morta de 0,15 no stick. `/cmd_vel` sai a 20 Hz (zero com o stick solto); `/go2/sit` sai na
  troca e a cada 1 s.

## MuJoCo em teleoperação

`scripts/run_sim.sh -- --gait teleop` sobe o endpoint e o MuJoCo com o trote embutido em modo
teleop (`sim/simulate_python/teleop_ros2.py` + `go2_gait.py`):

- `/cmd_vel` vira o comprimento do passo de cada lado: esquerdo = L·(v − 0,5·w), direito =
  L·(v + 0,5·w), com v e w normalizados por `--max-vx 0.5` e `--max-wz 1.0`; a altura do passo
  acompanha max(|v|, |w|), então com o stick solto o robô fica parado em pé.
- Rampa de 2/s no comando. Sem `/cmd_vel` por `--cmd-timeout 0.5` s, o comando volta a zero.
- `/go2/sit` true leva em 1,5 s à pose deitada (coxa 1,36 rad, panturrilha −2,65 rad); false levanta.
- A Unity (cena VR) segue o `/joint_commands` que o MuJoCo publica, como na cena Sim.

## Como rodar

```bash
export LD_LIBRARY_PATH=$HOME/.local/lib/unity-compat
unity run Go2DigitalTwin -- -nographics -executeMethod Go2VR.BuildVRBatch    # precisa da Sim.unity
unity run Go2DigitalTwin -- -nographics -executeMethod Go2VR.VerifyVRBatch
scripts/test_vr.sh    # endpoint + MuJoCo teleop + Play com o simulador + ros2 topic echo (~2,5 min)
```

Uso manual (com a interface da Unity): `scripts/run_sim.sh -- --gait teleop`, abra a `VR.unity`,
dê Play e use as teclas da tabela.

## Resultado (21/12/2026)

`Go2VR.VerifyVRBatch`:

```
[Go2VR] XR: loaders=OpenXRLoader perfis=KHRSimpleControllerProfile,OculusTouchControllerProfile initOnStart=True
[Go2VR] XR Origin: base(0.000, 0.045, 0.330) câmera near/far=0,1/100 fov=60 tracking=RotationOnly
[Go2VR] Go2Teleop: /cmd_vel (máx 0,5 m/s, 1 rad/s, zona morta 0,15, 20 Hz) /go2/sit; stick <XRController>{LeftHand}/{Primary2DAxis}
[Go2VR] Verificação VR OK
```

`scripts/test_vr.sh` (o teste aperta as teclas do simulador por um teclado e um mouse virtuais do
Input System; os `echo` rodam em segundo plano no próprio script enquanto isso):

```
== ros2 topic echo --once /cmd_vel (primeiro com linear.x != 0)
linear:
  x: 0.5
  y: 0.0
  z: 0.0
angular:
  x: 0.0
  y: 0.0
  z: -0.0
---
== ros2 topic echo --once /go2/sit (primeiro verdadeiro)
data: true
---
== /odom do MuJoCo antes do stick
x: -0.04603031156593692
y: 1.0901624036358693e-07
z: 0.3020475029429776
---
== /odom do MuJoCo depois de 8 s de stick
x: 1.4190595277544122
y: -0.11113511485375083
z: 0.2741204026091503
---
== MuJoCo (teleop)
[go2_mujoco_sim]: /cmd_vel: vx=0.500 m/s wz=-0.000 rad/s
[go2_mujoco_sim]: /go2/sit: deitar
[go2_mujoco_sim]: /cmd_vel: vx=0.000 m/s wz=-0.000 rad/s
[go2_mujoco_sim]: /go2/sit: levantar
== Unity
[Go2VR] Sem runtime XR ativo: XR Device Simulator ligado
[Go2VR] Em Play (gráficos: OpenGLCore); XR ativo: nenhum (sem runtime OpenXR)
[Go2VR] [6,0 s] Left Shift + W: stick esquerdo para a frente
[Go2VR] [15,0 s] Left Shift + B: deitar
[Go2VR] [20,0 s] Left Shift + B: levantar
[Go2VR] [24,0 s] botão direito do mouse + arrasto: girar a cabeça
[Go2VR] Teleop: 420 /cmd_vel publicados (20.0 Hz), maior linear.x = 0.500 m/s, 28 /go2/sit; deitou=True sit final=False
[Go2VR] Robô na Unity: avançou 0.711 m em 8 s de stick (de (0.00,-0.08) para (0.16,0.63)); altura em pé 0.291 m, mínima deitado 0.107 m, depois de levantar 0.303 m
[Go2VR] Cabeça: yaw da câmera 0.0° -> 12.0°
[Go2VR] TESTE OK
== MuJoCo avançou 1.465089839320349 m em x
```

Vista egocêntrica durante o stick para a frente (`docs/img/vr_ego.png`) e depois de girar a cabeça
simulada 12° para a direita (`docs/img/vr_ego_head.png`):

![Vista egocêntrica](img/vr_ego.png)
![Vista egocêntrica com a cabeça girada](img/vr_ego_head.png)

## Limitações

- **Sem óculos nem runtime OpenXR**: no Play o XR Management tenta o OpenXR e desiste (o log da
  Unity avisa que o OpenXR Standalone só tem suporte em Windows x64 e macOS). Por isso o teste usa
  o XR Device Simulator. Para óculos reais, rode o projeto num Windows com o runtime do headset
  (Meta Quest Link, SteamVR); a cena já tem o loader e os perfis de controle, e o simulador se
  desliga sozinho. Não testado com hardware.
- **Velocidade em malha aberta**: o trote não tem controle de velocidade. Com 0,5 m/s pedidos, o
  MuJoCo anda ~0,18 m/s. A saída acima é de antes da calibração do atrito do pé (Unity 0,71 m);
  depois dela a Unity anda 1,565 m em média contra 1,48 m do MuJoCo (+5,8%, 6 rodadas, ver
  [velocidade.md](velocidade.md)). Na Unity o rumo deriva até ~40° em 8 s conforme a rodada (no MuJoCo ~0,11 m de desvio lateral). O `/cmd_vel` é
  um comando de passo, não uma velocidade garantida.
- **Vista presa ao corpo**: a câmera balança e inclina com o trote. Em óculos reais pode causar
  enjoo; uma opção futura é estabilizar o roll/pitch da origem.
- O teste roda num único MuJoCo: `scripts/test_vr.sh` recusa começar se já houver outro MuJoCo ou
  endpoint no ar (dois publicando `/joint_commands` embaralham o robô da Unity).
