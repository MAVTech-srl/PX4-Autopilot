#!/usr/bin/env bash
# Run inside the PX4 SITL container after make px4_sitl_default. Does not arm.
set -eo pipefail
cd "$(dirname "$0")/../.."
build="$PWD/build/px4_sitl_default"
source "$build/rootfs/gz_env.sh"
export GZ_PARTITION="${GZ_PARTITION:-sim}"
export PX4_SIM_MODEL=gz_indoor_5 PX4_GZ_WORLD=warehouse PX4_GZ_STANDALONE=1
export PX4_PARAM_UXRCE_DDS_SYNCT=0 PX4_PARAM_UXRCE_DDS_DOM_ID="${ROS_DOMAIN_ID:-71}"
export PX4_PARAM_EKF2_EV_CTRL=11 PX4_PARAM_EKF2_GPS_CTRL=0 PX4_PARAM_SYS_HAS_GPS=0
export PX4_PARAM_EKF2_HGT_REF=3 PX4_PARAM_EKF2_BARO_CTRL=0 PX4_PARAM_EKF2_MAG_TYPE=5
export PX4_PARAM_CP3_ENABLE=1 PX4_PARAM_CP_DIST=-1 PX4_PARAM_CP3_DIST=0.5 PX4_PARAM_CP3_GUIDE_ANG=30
export PX4_PARAM_MPC_VEL_MANUAL=1.2 PX4_PARAM_MPC_Z_VEL_MAX_UP=1.0 PX4_PARAM_MPC_Z_VEL_MAX_DN=0.7
export PX4_PARAM_SDLOG_MODE=1
# Each session has fresh parameters, its own logs and no ideal odometry source.
session=$(mktemp -d "${INDOOR5_RUN_DIR:-$build}/indoor5-sitl.XXXXXXXX")
echo "SITL session: $session"
cp -r "$build/etc" "$session/"
mkdir -p "$session/models/indoor_5"
python3 - "$PX4_GZ_MODELS/indoor_5/model.sdf" "$session" <<'PY'
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
model = ET.parse(sys.argv[1])
body = model.find("model")
ideal = body.findall("plugin[@name='gz::sim::systems::OdometryPublisher']")
if len(ideal) != 1:
    raise SystemExit("Expected one ideal Gazebo odometry publisher")
body.remove(ideal[0])
model.write(Path(sys.argv[2]) / "models/indoor_5/model.sdf")
PY
export PX4_GZ_MODELS="$session/models"
cd "$session"
sed -i -e 's/EKF2_EV_CTRL 15/EKF2_EV_CTRL 11/' -e 's/EKF2_GPS_CTRL 7/EKF2_GPS_CTRL 0/' -e 's/EKF2_HGT_REF 1/EKF2_HGT_REF 3/' etc/init.d-posix/airframes/22005_gz_indoor_5
mkdir -p etc/logging
printf '%s\n' vehicle_status vehicle_local_position vehicle_land_detected vehicle_attitude vehicle_attitude_setpoint manual_control_setpoint trajectory_setpoint vehicle_local_position_setpoint collision_shadow obstacle_sphere vehicle_visual_odometry estimator_aid_src_ev_pos estimator_aid_src_ev_hgt estimator_aid_src_ev_yaw estimator_status_flags vehicle_constraints takeoff_status >etc/logging/logger_topics.txt
if gz topic -l | grep -q '^/world/.*/clock$'; then
    echo "A Gazebo world is already running on $GZ_PARTITION. Stop it first." >&2
    exit 1
fi
gz sim -r -s --headless-rendering "$PX4_GZ_WORLDS/warehouse.sdf" >gz.log 2>&1 &
server=$!
trap 'kill -TERM "$server" 2>/dev/null || true' EXIT
"$build/bin/px4" -w "$session" -i 0 "$@"
