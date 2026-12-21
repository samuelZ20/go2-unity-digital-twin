#!/usr/bin/env bash
# Teste da VR em ROS 2: sobe o modo Sim com o MuJoCo em teleoperação (scripts/run_sim.sh -- --gait
# teleop: ROS-TCP-Endpoint + MuJoCo headless assinando /cmd_vel e /go2/sit), roda o
# Go2VR.PlayTestBatch (Unity com GPU, sem -nographics, cena VR com o XR Device Simulator) e, enquanto
# o teste aperta Left Shift + W e Left Shift + B, captura com ros2 topic echo --once o primeiro
# /cmd_vel com linear.x diferente de zero e o primeiro /go2/sit verdadeiro, e a /odom do MuJoCo antes
# e depois do stick. Uso: scripts/test_vr.sh   (saída em $OUT, padrão /tmp/go2_vr)
# Salva docs/img/vr_ego.png e vr_ego_head.png. Feche outras Unity antes (RAM).
set +u
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/lyrical/setup.bash; source "$REPO/ros2_ws/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=0
export LD_LIBRARY_PATH=$HOME/.local/lib/unity-compat:$LD_LIBRARY_PATH
O="${OUT:-/tmp/go2_vr}"; mkdir -p "$O"; rm -f "$O"/*.txt "$O"/*.log

# Nada de outra simulação no ar: dois MuJoCo publicando /joint_commands embaralham o robô da Unity.
if pgrep -f "unitree_mujoco_ros2.py|default_server_endpoint" >/dev/null; then
  echo "já há MuJoCo ou ROS-TCP-Endpoint rodando; encerre antes" >&2; exit 2
fi
UN=; L1=; L2=; SIM=
# O run_mirror.sh (via run_sim.sh) só encerra os filhos com SIGTERM quando roda em segundo plano.
cleanup() {
  [[ -n $L1 ]] && kill $L1 $L2 2>/dev/null
  [[ -n $UN ]] && kill -TERM -- -$UN 2>/dev/null
  if [[ -n $SIM ]]; then
    kill -TERM -- -$SIM 2>/dev/null
    for _ in $(seq 100); do kill -0 -- -$SIM 2>/dev/null || break; sleep 0.1; done
    kill -KILL -- -$SIM 2>/dev/null
  fi
  pkill -f "unitree_mujoco_ros2.py --gait teleop" 2>/dev/null
}
trap cleanup EXIT
trap 'exit 130' INT TERM
setsid "$REPO/scripts/run_sim.sh" -- --gait teleop > "$O/sim.log" 2>&1 & SIM=$!
sleep 8
setsid "$HOME/Unity/Hub/Editor/2022.3.62f3/Editor/Unity" -batchmode -projectPath "$REPO/Go2DigitalTwin" \
  -logFile "$O/play.log" -executeMethod Go2VR.PlayTestBatch & UN=$!
for i in $(seq 240); do grep -q "Em Play" "$O/play.log" 2>/dev/null && break; kill -0 $UN 2>/dev/null || break; sleep 1; done
grep -q "Em Play" "$O/play.log" 2>/dev/null || { echo "a Unity não entrou em Play (veja $O/play.log)" >&2; exit 1; }
timeout 5 ros2 topic echo --once --field pose.pose.position /odom > "$O/odom_antes.txt" 2>&1

# Repete o echo --once até pegar o valor do stick e o do botão (no máximo ~40 s).
( for i in $(seq 40); do
    timeout 3 ros2 topic echo --once /cmd_vel > "$O/cmd_vel_try.txt" 2>&1
    if grep -A1 "^linear:" "$O/cmd_vel_try.txt" | grep -qE "x: 0\.[1-9]|x: [1-9]"; then mv "$O/cmd_vel_try.txt" "$O/cmd_vel.txt"; break; fi
  done ) & L1=$!
( for i in $(seq 40); do
    timeout 3 ros2 topic echo --once /go2/sit > "$O/sit_try.txt" 2>&1
    if grep -q "data: true" "$O/sit_try.txt"; then mv "$O/sit_try.txt" "$O/sit.txt"; break; fi
  done ) & L2=$!
for i in $(seq 60); do grep -q "soltou o stick" "$O/play.log" && break; sleep 0.5; done
timeout 5 ros2 topic echo --once --field pose.pose.position /odom > "$O/odom_depois.txt" 2>&1
wait $UN; UEXIT=$?; echo "unity exit=$UEXIT" | tee "$O/unity_exit.txt"
wait $L1 $L2

echo "== ros2 topic echo --once /cmd_vel (primeiro com linear.x != 0)"; cat "$O/cmd_vel.txt" 2>/dev/null || echo "NÃO CAPTUROU"
echo "== ros2 topic echo --once /go2/sit (primeiro verdadeiro)"; cat "$O/sit.txt" 2>/dev/null || echo "NÃO CAPTUROU"
echo "== /odom do MuJoCo antes do stick"; cat "$O/odom_antes.txt"
echo "== /odom do MuJoCo depois de 8 s de stick"; cat "$O/odom_depois.txt"
echo "== MuJoCo (teleop)"; grep -E "/cmd_vel|/go2/sit" "$O/sim.log" | head -10
echo "== Unity"; grep -E "Go2VR\]|Go2Teleop\]" "$O/play.log"
# O MuJoCo também precisa ter andado para a frente com o stick.
ADV=$(python3 -c "import re,sys;f=lambda p:float(re.search(r'^x: (\S+)',open(p).read(),re.M).group(1));print(f(sys.argv[2])-f(sys.argv[1]))" "$O/odom_antes.txt" "$O/odom_depois.txt" 2>/dev/null)
echo "== MuJoCo avançou ${ADV:-?} m em x"
python3 -c "import sys;sys.exit(0 if float(sys.argv[1])>0.3 else 1)" "${ADV:-0}" || { echo "MuJoCo não andou com o /cmd_vel" >&2; UEXIT=1; }
[[ -f "$O/cmd_vel.txt" && -f "$O/sit.txt" ]] || { echo "echo --once não capturou /cmd_vel ou /go2/sit" >&2; UEXIT=1; }
exit $UEXIT
