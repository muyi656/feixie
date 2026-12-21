#!/usr/bin/env bash

# Orange Pi 5 CUADC launcher for an OV13855 on CAM2 through RKISP/GStreamer.
# Environment variables may override the defaults below from the systemd unit.

set -Ee -o pipefail

ROS_SETUP="${ROS_SETUP:-/opt/ros/noetic/setup.bash}"
WORKSPACE_SETUP="${WORKSPACE_SETUP:-/home/orangepi/yolo_ws/devel/setup.bash}"
PX4_DEVICE="${PX4_DEVICE:-/dev/serial/by-id/usb-CUAV_PX4_CUAV_7_Nano_0-if00}"
CAMERA_DEVICE="${CAMERA_DEVICE:-/dev/video11}"
CAMERA_WIDTH="${CAMERA_WIDTH:-1920}"
CAMERA_HEIGHT="${CAMERA_HEIGHT:-1080}"
CAMERA_FPS="${CAMERA_FPS:-30}"
DEVICE_WAIT_SECONDS="${DEVICE_WAIT_SECONDS:-60}"
ROS_PACKAGE="${ROS_PACKAGE:-vision_uav}"
ROS_LAUNCH_FILE="${ROS_LAUNCH_FILE:-vision_fullframe_rknn.launch}"
RKNN_MODEL_PATH="${RKNN_MODEL_PATH:-/home/orangepi/yolo_ws/src/vision_uav/scripts/task1_v4m_best.rknn}"
# Optional YAML list such as [[6,7],[12,13]].  When empty, use the launch
# file's vision_windows default.  This keeps mission waypoint selection in
# configuration rather than in the controller algorithm.
VISION_WINDOWS="${VISION_WINDOWS:-}"

log() {
    printf '%s %s\n' "$(date '+%F %T')" "$*"
}

wait_for_path() {
    local label="$1"
    local path="$2"
    local timeout_seconds="$3"
    local deadline=$((SECONDS + timeout_seconds))

    log "Waiting for ${label}: ${path}"
    while [[ ! -e "$path" ]]; do
        if (( SECONDS >= deadline )); then
            log "ERROR: timed out waiting for ${label}: ${path}"
            return 1
        fi
        sleep 1
    done
    log "${label} detected: $(readlink -f "$path")"
}

[[ -r "$ROS_SETUP" ]] || {
    log "ERROR: ROS setup not found: $ROS_SETUP"
    exit 1
}
[[ -r "$WORKSPACE_SETUP" ]] || {
    log "ERROR: workspace setup not found: $WORKSPACE_SETUP"
    exit 1
}
[[ -r "$RKNN_MODEL_PATH" ]] || {
    log "ERROR: Task1 RKNN model not found: $RKNN_MODEL_PATH"
    exit 1
}

# ROS setup scripts are not guaranteed to be nounset-safe, so do not enable
# `set -u` around these source operations.
source "$ROS_SETUP"
source "$WORKSPACE_SETUP"

wait_for_path "PX4 serial device" "$PX4_DEVICE" "$DEVICE_WAIT_SECONDS"
wait_for_path "OV13855 RKISP mainpath" "$CAMERA_DEVICE" "$DEVICE_WAIT_SECONDS"

[[ -r "$CAMERA_DEVICE" && -w "$CAMERA_DEVICE" ]] || {
    log "ERROR: current user cannot read/write $CAMERA_DEVICE"
    ls -l "$CAMERA_DEVICE" || true
    exit 1
}

if command -v fuser >/dev/null 2>&1 && fuser "$CAMERA_DEVICE" >/dev/null 2>&1; then
    log "ERROR: camera is already owned by another process"
    fuser -v "$CAMERA_DEVICE" || true
    exit 1
fi

command -v gst-launch-1.0 >/dev/null 2>&1 || {
    log "ERROR: gst-launch-1.0 is not installed"
    exit 1
}
command -v python3 >/dev/null 2>&1 || {
    log "ERROR: python3 is not installed"
    exit 1
}

python3 - <<'PY'
import cv2
import sys

lines = [
    line.strip()
    for line in cv2.getBuildInformation().splitlines()
    if "GStreamer" in line
]
print("OpenCV {}: {}".format(cv2.__version__, lines or ["GStreamer: unknown"]))
if not any("YES" in line.upper() for line in lines):
    print("ERROR: OpenCV was built without GStreamer support", file=sys.stderr)
    raise SystemExit(1)
PY

log "Testing OV13855 frames: ${CAMERA_WIDTH}x${CAMERA_HEIGHT}@${CAMERA_FPS}/NV12"
camera_test_ok=false
for attempt in 1 2 3; do
    if timeout 12s gst-launch-1.0 -q \
        v4l2src device="$CAMERA_DEVICE" io-mode=4 num-buffers=5 \
        ! "video/x-raw,format=NV12,width=${CAMERA_WIDTH},height=${CAMERA_HEIGHT},framerate=${CAMERA_FPS}/1" \
        ! fakesink; then
        camera_test_ok=true
        break
    fi
    log "Camera frame test attempt ${attempt}/3 failed"
    sleep 2
done

if [[ "$camera_test_ok" != true ]]; then
    log "ERROR: OV13855 camera frame test failed"
    exit 1
fi
log "OV13855 camera frame test passed"

# Allow the short GStreamer test pipeline to release the RKISP mainpath before
# the ROS vision process opens it.
sleep 1

launch_args=(start_vision:=True model_path:="$RKNN_MODEL_PATH")
if [[ -n "$VISION_WINDOWS" ]]; then
    launch_args+=(vision_windows:="$VISION_WINDOWS")
    log "Using configured vision windows: ${VISION_WINDOWS}"
fi

log "Starting roslaunch ${ROS_PACKAGE} ${ROS_LAUNCH_FILE}"
exec roslaunch "$ROS_PACKAGE" "$ROS_LAUNCH_FILE" "${launch_args[@]}"
