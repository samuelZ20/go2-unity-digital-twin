# Avisos de terceiros / Third-party notices

O código e a documentação originais deste repositório estão sob a licença MIT (ver `LICENSE`).
Os itens abaixo são de terceiros e mantêm as próprias licenças.

> Nota: até a Tarefa 8 (dezembro de 2026) o repositório era publicado sob Apache-2.0. As versões
> já publicadas naquela licença continuam valendo nela; a partir desta versão o código original
> passa a ser MIT.

## 1. Redistribuídos neste repositório

| Conteúdo | Onde está aqui | Origem | Licença |
|---|---|---|---|
| Descrição do Go2 (URDF, malhas `.dae`, configs, launch) | `Go2DigitalTwin/Assets/URDF/go2_description/` e os materiais gerados a partir das malhas em `Go2DigitalTwin/Assets/URDF/Materials/` | [unitreerobotics/unitree_ros](https://github.com/unitreerobotics/unitree_ros), `robots/go2_description`, commit `37e8cf5` | BSD-3-Clause, © 2016-2022 HangZhou YuShu TECHNOLOGY CO.,LTD. ("Unitree Robotics") |
| Fork do simulador Python | `sim/simulate_python/unitree_mujoco_ros2.py` e `sim/simulate_python/config.py` (derivados de `simulate_python/unitree_mujoco.py` e `config.py`); poses em pé/deitada e lei de torque em `go2_gait.py` tiradas de `example/python/stand_go2.py` e `unitree_sdk2py_bridge.py` | [unitreerobotics/unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco), commit `1eb6642` | BSD-3-Clause, © 2016-2024 HangZhou YuShu TECHNOLOGY CO.,LTD. ("Unitree Robotics") |
| Amostra "XR Device Simulator" do XR Interaction Toolkit 3.0.10 | `Go2DigitalTwin/Assets/Samples/XR Interaction Toolkit/3.0.10/XR Device Simulator/` | pacote Unity `com.unity.xr.interaction.toolkit` 3.0.10 | [Unity Companion License](https://unity.com/legal/licenses/unity-companion-license): uso permitido em projetos que dependem da Unity; **não** fica sob MIT |

O modelo MJCF do Go2 (`unitree_mujoco/unitree_robots/go2`) **não** é redistribuído: é lido de
`~/unitree_mujoco` (variável `UNITREE_MUJOCO_DIR`).

Nada do que é redistribuído aqui tem licença que proíba a redistribuição. O pacote
`dist/Go2DigitalTwin.unitypackage` contém dois dos itens acima (URDF/malhas e amostra do XRIT; o fork do
`unitree_mujoco` não vai no pacote) mais o código original da Unity, e segue as mesmas licenças.

### Texto da licença BSD-3-Clause (unitree_ros e unitree_mujoco)

```
BSD 3-Clause License

Copyright (c) 2016-2022 HangZhou YuShu TECHNOLOGY CO.,LTD. ("Unitree Robotics")   [unitree_ros]
Copyright (c) 2016-2024 HangZhou YuShu TECHNOLOGY CO.,LTD. ("Unitree Robotics")   [unitree_mujoco]
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
```

## 2. Usados, mas não redistribuídos

Baixados pelo Package Manager da Unity, por `pip` ou por `scripts/setup_mirror.sh`; não ficam no git.

| Componente | Como entra | Licença |
|---|---|---|
| ROS-TCP-Connector v0.7.0 (`com.unity.robotics.ros-tcp-connector`) | `Packages/manifest.json` (git) | Apache-2.0 |
| URDF Importer v0.5.2 (`com.unity.robotics.urdf-importer`) | `Packages/manifest.json` (git) | Apache-2.0 |
| ROS-TCP-Endpoint (`main-ros2`) | clonado em `ros2_ws/src/` por `scripts/setup_mirror.sh` (ignorado pelo git) | Apache-2.0 |
| XR Interaction Toolkit 3.0.10, OpenXR Plugin 1.14.3 e demais pacotes Unity | Package Manager | Unity Companion License / termos da Unity |
| MuJoCo (Python; testado com 4.2.0) | `pip` | Apache-2.0 |
| unitree_mujoco (modelo MJCF) e unitree_ros | clonados fora do repositório | BSD-3-Clause |
| ROS 2, numpy, matplotlib, PyYAML | sistema / `pip` | licenças próprias (Apache-2.0, BSD, PSF/MIT) |
