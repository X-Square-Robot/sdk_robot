#!/bin/bash
SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" &> /dev/null && pwd)
CLIENT_ROOT=$(dirname "$SCRIPT_DIR")

export PYTHONPATH="$CLIENT_ROOT${PYTHONPATH:+:$PYTHONPATH}"

# Configuration
MODEL_ADDRESS=${1:-"39.101.65.229"}
MODEL_PORT=${2:-1174}
INSTRUCTION=${3:-""}
CONTROL_MODE=${4:-"end_pose"}
INTERPOLATE_MULTIPLIER=${5:-8}
ROBOT_SDK_URL=${6:-"192.168.10.1:55051"}
DEBUG_STEP=${DEBUG_STEP:-0}
WAIT_FOR_CHASSIS_TARGET=${WAIT_FOR_CHASSIS_TARGET:-0}
USE_MAP_NAVIGATION=${USE_MAP_NAVIGATION:-0}

echo "Starting EX001 Robot Client..."
echo "Model: $MODEL_ADDRESS:$MODEL_PORT"
echo "Instruction: $INSTRUCTION"
echo "Control Mode: $CONTROL_MODE"
echo "Interpolate: x$INTERPOLATE_MULTIPLIER"

CMD=(
    python3 "$SCRIPT_DIR/start_sdk_ex001.py"
    --model-address "$MODEL_ADDRESS"
    --port "$MODEL_PORT"
    --instruction "$INSTRUCTION"
    --control-mode "$CONTROL_MODE"
    --camera-capture-hz 30
    --interpolate-multiplier "$INTERPOLATE_MULTIPLIER"
    --robot_sdk_url "$ROBOT_SDK_URL"
)

if [[ "$DEBUG_STEP" == "1" ]]; then
    CMD+=(--debug-step)
fi

if [[ "$WAIT_FOR_CHASSIS_TARGET" == "1" ]]; then
    CMD+=(--wait-for-chassis-target)
fi

if [[ "$USE_MAP_NAVIGATION" == "1" ]]; then
    CMD+=(--use-map-navigation)
fi

"${CMD[@]}"
