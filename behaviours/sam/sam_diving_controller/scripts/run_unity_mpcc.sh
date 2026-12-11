#!/usr/bin/env bash
# One MPCC run in the Unity sim: start the controller and the path client,
# send the start trigger, wait for completion or timeout, shut down.
#
#   run_unity_mpcc.sh [--config FILE] [--override 'a.b=1;c.d=false'] [--name NAME] [--mode path|area_turn]
#                     [--mission FILE|NAME]   (smarc_modelling control/missions/; replaces --mode/--config)
#                     [--trajectory CSV] [--interp X Y Z] [--timeout SEC] [--platform sim]
#                     [--reset [X Y Z YAW_DEG]] [--model-params default|sim|FILE] [--post SEC]
#
# --post SEC: after completion keep the controller up SEC seconds (it sends the
# platform's end_of_mission state and writes state-only trace rows, ctrl_state
# ENDED), to see the hold at the end.
#
# --reset: before the run, teleport the vehicle (sim_reset.py) to the platform's
# spawn pose, or to the given mocap pose, with neutral actuators, and wait until
# it has settled. Without --reset the vehicle starts wherever it is.
#
# Leaves in ~/dev/traces/unity/<name>_<YYYYmmdd_HHMMSS>/:
#   trace.csv        the controller's per-tick trace
#   controller.log   path_client.log   run.txt (settings, outcome, times)
#
# Needs Unity running and connected (ROS-TCP-Endpoint up, ROS_DOMAIN_ID 42).
# Without --reset the vehicle is not reset between runs.
set -u

CONFIG=""
OVERRIDES=""
NAME=""
TRAJ=""
INTERP=(cubic pchip cubic)   # the 360 path needs pchip on y
TIMEOUT=400
PLATFORM=sim
RESET=""
MODEL_PARAMS=""
MODE=""
RESET_POSE=()
POST=0
DOMAIN=${ROS_DOMAIN_ID:-42}

while [ $# -gt 0 ]; do
  case "$1" in
    --config) CONFIG=$(readlink -f "$2"); shift 2 ;;
    --override) OVERRIDES="$2"; shift 2 ;;
    --mode) MODE="$2"; shift 2 ;;
    --mission) MISSION="$2"; shift 2 ;;
    --name) NAME="$2"; shift 2 ;;
    --trajectory) TRAJ=$(readlink -f "$2"); shift 2 ;;
    --interp) INTERP=("$2" "$3" "$4"); shift 4 ;;
    --timeout) TIMEOUT="$2"; shift 2 ;;
    --platform) PLATFORM="$2"; shift 2 ;;
    --model-params) MODEL_PARAMS="$2"; shift 2 ;;
    --post) POST="$2"; shift 2 ;;
    --reset)
      RESET=1; shift
      if [ $# -ge 4 ] && [[ "$1" =~ ^-?[0-9.]+$ ]]; then RESET_POSE=("$1" "$2" "$3" "$4"); shift 4; fi ;;
    -h|--help) sed -n 2,20p "$0"; exit 0 ;;
    *) echo "unknown argument $1"; exit 2 ;;
  esac
done

if [ -z "$NAME" ]; then
  NAME=${CONFIG:+$(basename "${CONFIG%.*}")}
  NAME=${NAME:-default}
  [ -n "$OVERRIDES" ] && NAME="${NAME}+$(echo "$OVERRIDES" | tr ';=/ ' '__-_' | cut -c1-60)"
fi
STAMP=$(date +%Y%m%d_%H%M%S)
OUT="$HOME/dev/traces/unity/${NAME}_${STAMP}"
mkdir -p "$OUT"

set +u
source /opt/ros/humble/setup.bash
source "$HOME/dev/ros2_ws/install/setup.bash"
set -u
export ACADOS_SOURCE_DIR=$HOME/dev/acados
export LD_LIBRARY_PATH=${LD_LIBRARY_PATH:-}:$HOME/dev/acados/lib
export ROS_DOMAIN_ID=$DOMAIN

ROBOT=$(python3 -c "import yaml,sys; print(yaml.safe_load(open(sys.argv[1]))['robot_name'])" \
  "$(ros2 pkg prefix sam_diving_controller)/share/sam_diving_controller/config/platform_${PLATFORM}.yaml")

{
  echo "name: $NAME"
  echo "start: $(date -Is)"
  echo "platform: $PLATFORM  robot: $ROBOT  domain: $DOMAIN"
  echo "config: ${CONFIG:-default}"
  echo "mission: ${MISSION:-none}"
  echo "smarc_modelling import: $(python3 -c 'import smarc_modelling.control as c, os; print(list(c.__path__)[0])' 2>/dev/null)"
  echo "overrides: ${OVERRIDES:-none}"
  echo "trajectory: ${TRAJ:-path_client default}"
  echo "interpolators: ${INTERP[*]}"
  echo "model params: ${MODEL_PARAMS:-from platform file}"
  echo "timeout: $TIMEOUT s"
  echo "git smarc2: $(git -C "$HOME/dev/ros2_ws/src/smarc2" rev-parse --short HEAD)$(git -C "$HOME/dev/ros2_ws/src/smarc2" diff --quiet HEAD -- behaviours || echo '+dirty')"
  echo "git smarc_modelling: $(git -C "$HOME/dev/smarc_modelling" rev-parse --short HEAD)$(git -C "$HOME/dev/smarc_modelling" diff --quiet HEAD || echo '+dirty')"
} > "$OUT/run.txt"

if ! ros2 topic list 2>/dev/null | grep -q "^/$ROBOT/"; then
  echo "No /$ROBOT topics on domain $DOMAIN: is Unity running and connected?" | tee -a "$OUT/run.txt"
  exit 1
fi

if [ -n "$RESET" ]; then
  echo "reset: ${RESET_POSE[*]:-spawn}" >> "$OUT/run.txt"
  python3 -u "$(dirname "$(readlink -f "$0")")/sim_reset.py" --platform "$PLATFORM" \
    ${RESET_POSE[*]:+--pose ${RESET_POSE[*]}} 2>&1 | tee "$OUT/reset.log"
  if [ "${PIPESTATUS[0]}" != 0 ]; then
    echo "reset failed: see reset.log" | tee -a "$OUT/run.txt"; exit 1
  fi
  grep "^read" "$OUT/reset.log" | sed 's/^/reset /' >> "$OUT/run.txt"
fi

cleanup() {
  for pid in ${CTRL_PID:-} ${CLIENT_PID:-}; do
    kill -INT -- -"$pid" 2>/dev/null
  done
  for _ in $(seq 20); do
    alive=0
    for pid in ${CTRL_PID:-} ${CLIENT_PID:-}; do kill -0 "$pid" 2>/dev/null && alive=1; done
    [ $alive = 0 ] && break
    sleep 0.5
  done
  for pid in ${CTRL_PID:-} ${CLIENT_PID:-}; do kill -KILL -- -"$pid" 2>/dev/null; done
}
trap cleanup EXIT INT TERM

cd "$OUT"   # the acados sim integrator writes c_generated_code to the working directory
setsid ros2 launch sam_diving_controller mpc_trajectory_tracking.launch.py \
  platform:="$PLATFORM" ${CONFIG:+mpcc_config:="$CONFIG"} ${OVERRIDES:+mpcc_overrides:="$OVERRIDES"} \
  ${MODE:+mpcc_mode:="$MODE"} ${MISSION:+mission:="$MISSION"} \
  mpcc_x_interpolator:="${INTERP[0]}" mpcc_y_interpolator:="${INTERP[1]}" mpcc_z_interpolator:="${INTERP[2]}" \
  debug_trace_csv_path:="$OUT/trace.csv" mission_timeout_sec:="$TIMEOUT" \
  ${MODEL_PARAMS:+model_params:="$MODEL_PARAMS"} \
  > "$OUT/controller.log" 2>&1 &
CTRL_PID=$!

# Wait for the controller to finish building/loading the solver.
for _ in $(seq 600); do
  grep -q "Dive Controller created" "$OUT/controller.log" && break
  kill -0 $CTRL_PID 2>/dev/null || { echo "controller exited during start-up" | tee -a "$OUT/run.txt"; exit 1; }
  sleep 0.5
done

setsid ros2 launch sam_path_following path_client.launch.py platform:="$PLATFORM" \
  ${TRAJ:+trajectory:="$TRAJ"} > "$OUT/path_client.log" 2>&1 &
CLIENT_PID=$!
sleep 4

ros2 topic pub --once /sam/uwgps/nachos std_msgs/msg/Bool "{data: true}" > /dev/null
T0=$(date +%s)
echo "trigger: $(date -Is)" >> "$OUT/run.txt"

OUTCOME=timeout
while :; do
  if grep -q "Trajectory complete\|--> COMPLETED\|Area turn complete" "$OUT/controller.log"; then OUTCOME=completed; break; fi
  if grep -q "Mission Cancelled\|cancelled by timeout" "$OUT/controller.log" "$OUT/path_client.log"; then
    OUTCOME=aborted; break
  fi
  kill -0 $CTRL_PID 2>/dev/null || { OUTCOME=controller_died; break; }
  [ $(( $(date +%s) - T0 )) -ge "$TIMEOUT" ] && break
  sleep 1
done
ELAPSED=$(( $(date +%s) - T0 ))
[ "$OUTCOME" = completed ] && [ "$POST" != 0 ] && { echo "post: $POST s" >> "$OUT/run.txt"; sleep "$POST"; }
sleep 2   # let the last trace rows flush

{
  echo "outcome: $OUTCOME"
  echo "wall time from trigger: $ELAPSED s"
  echo "trace rows: $(( $(wc -l < "$OUT/trace.csv" 2>/dev/null || echo 1) - 1 ))"
  echo "solver failures logged: $(grep -c 'Solver failed' "$OUT/controller.log")"
} >> "$OUT/run.txt"
cat "$OUT/run.txt"
echo "$OUT"
