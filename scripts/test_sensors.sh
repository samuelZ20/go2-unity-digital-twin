#!/usr/bin/env bash
# Teste dos sensores em ROS 2: sobe o ROS-TCP-Endpoint, roda o Go2Sensors.PlayTestBatch (Unity com
# GPU, sem -nographics) e mede /camera/color/image_raw, /camera/depth/image_raw e /scan com
# ros2 topic hz e ros2 topic echo --once. Uso: [SCENE=Mirror|Sim] scripts/test_sensors.sh
# Salva docs/img/sensor_rgb.png e sensor_depth.png. Não rode junto com o MuJoCo (RAM).
set +u
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/lyrical/setup.bash; source $REPO/ros2_ws/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=0
export LD_LIBRARY_PATH=$HOME/.local/lib/unity-compat:$LD_LIBRARY_PATH
O="${OUT:-/tmp/go2_sensors}"; mkdir -p "$O"
setsid ros2 launch go2_bridge endpoint.launch.py > $O/endpoint.log 2>&1 & EP=$!
sleep 6
setsid $HOME/Unity/Hub/Editor/2022.3.62f3/Editor/Unity -batchmode -projectPath $REPO/Go2DigitalTwin -logFile $O/play.log \
  -executeMethod Go2Sensors.PlayTestBatch -sensorScene ${SCENE:-Mirror} -sensorSeconds 50 & UN=$!
for i in $(seq 180); do grep -q "Em Play" $O/play.log 2>/dev/null && break; sleep 1; done
sleep 8
ros2 topic list
for t in /camera/color/image_raw /camera/depth/image_raw /scan; do echo "== hz $t"; timeout 9 ros2 topic hz $t 2>&1 | tail -3; done
echo "== echo color"; timeout 10 ros2 topic echo --once --no-arr /camera/color/image_raw
echo "== echo depth"; timeout 10 ros2 topic echo --once --no-arr /camera/depth/image_raw
echo "== echo scan"; timeout 10 ros2 topic echo --once --no-arr /scan
wait $UN; echo "unity exit=$?"
kill -INT -- -$EP 2>/dev/null; sleep 2; kill -KILL -- -$EP 2>/dev/null
grep -E "Go2Sensors\]" $O/play.log
