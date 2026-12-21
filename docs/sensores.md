# Sensores do Go2 em ROS 2 (etapa 4)

Câmera RGB-D e LIDAR 2D simulados na Unity, publicados no ROS 2 pelo ROS-TCP-Connector. Estão nas
cenas Mirror e Sim (montados pelo `Go2Sensors.AddSensors`, chamado pelos `Build*Batch`).

| Tópico | Tipo | Conteúdo | frame_id |
|---|---|---|---|
| `/camera/color/image_raw` | sensor_msgs/Image | rgb8, 320x240, 10 Hz | `camera_optical_frame` |
| `/camera/depth/image_raw` | sensor_msgs/Image | 32FC1 em metros, 320x240, 10 Hz (0 = sem retorno) | `camera_optical_frame` |
| `/scan` | sensor_msgs/LaserScan | 360 raios (1°), -π a π-1°, 0,1 a 10 m, +Inf = sem retorno, 10 Hz | `lidar_frame` |

- **Montagem** (frame do link `base`, ROS): câmera em (0,33; 0; 0,045) m olhando para a frente, FOV
  vertical 45°, 0,1 a 10 m; LIDAR em (0; 0; 0,15) m, no plano horizontal do corpo.
- **Stamp**: relógio do sistema (UTC), o mesmo dos nós ROS 2 sem `use_sim_time`. Cor e profundidade
  de um mesmo quadro saem com o mesmo stamp.
- **Profundidade**: segunda renderização da mesma câmera com o shader `Hidden/Go2/DepthMeters`
  (distância no eixo óptico). Cor e profundidade ficam alinhadas pixel a pixel.
- **Cena**: 8 pilares (0,2 m x 1 m) num anel de 2,5 m em volta da origem, para os sensores terem
  o que ver.
- **Sem GPU** (`-nographics`) a câmera não publica (avisa no log); o LIDAR funciona.
- Ainda não há TF de `base` para `camera_optical_frame` e `lidar_frame`.

## Como testar

```bash
scripts/test_sensors.sh              # cena Mirror; SCENE=Sim scripts/test_sensors.sh para a Sim
```

Sobe o endpoint, roda `Go2Sensors.PlayTestBatch` (Unity em batch com GPU, 50 s), mede os tópicos
com `ros2 topic hz` e `ros2 topic echo --once --no-arr` e salva as imagens abaixo.

## Resultado (21/12/2026, cena Mirror, só o endpoint, sem MuJoCo)

```
== hz /camera/color/image_raw
average rate: 10.000
	min: 0.098s max: 0.102s std dev: 0.00070s window: 69
== hz /camera/depth/image_raw
average rate: 10.001
	min: 0.097s max: 0.102s std dev: 0.00085s window: 69
== hz /scan
average rate: 10.000
	min: 0.100s max: 0.100s std dev: 0.00016s window: 69

/camera/color/image_raw: frame_id camera_optical_frame, height 240, width 320, rgb8, step 960, data 230400 bytes
/camera/depth/image_raw: frame_id camera_optical_frame, height 240, width 320, 32FC1, step 1280, data 307200 bytes
/scan: frame_id lidar_frame, angle_min -3.1416, angle_max 3.1241, angle_increment 0.017453,
       range_min 0.1, range_max 10.0, scan_time 0.1, ranges 360

[Go2Sensors] Câmera: 500 pares cor+profundidade em 50,0 s = 10,00 Hz
[Go2Sensors] Profundidade: 35812 de 76800 pixels com retorno, mín=1.200 máx=9.250 m, centro=2.071 m
[Go2Sensors] LIDAR: 500 varreduras em 50.0 s = 10.00 Hz; 360 ranges, 40 com retorno (mín=2.400 m); frente (0°)=2.400 m
[Go2Sensors] TESTE OK
```

Conferência das distâncias: o pilar da frente está a 2,5 m da origem com raio 0,1 m, logo a face
fica a 2,4 m do LIDAR (lido: 2,400 m) e a 2,4 - 0,33 = 2,07 m da câmera (lido no centro: 2,071 m).

| RGB | Profundidade (claro = perto, preto = sem retorno) |
|---|---|
| ![RGB](img/sensor_rgb.png) | ![Profundidade](img/sensor_depth.png) |

Na cena Sim o teste também passou (10,004 / 10,001 / 10,000 Hz, 320x240, 360 ranges). Sem o
MuJoCo não chegam `/joint_commands` e o robô tomba para trás, por isso a câmera aponta para o céu
(`img/sensor_rgb_sim.png`, `img/sensor_depth_sim.png`): os sensores acompanham o corpo, como devem.
