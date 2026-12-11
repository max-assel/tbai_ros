#!/usr/bin/env bash

if [[ $# -lt 2 ]]; then
    echo "Usage: $0 <envname> <baseline> [--no-controller] [--direct-goal]"
    exit 1
fi

source "$(catkin locate)/devel/setup.bash" || exit 1


ENV_NAME=$1
BASELINE=$2
shift 2
NO_CONTROLLER=false
USE_WAYPOINTS=true
for option in "$@"; do
    case "$option" in
        --no-controller) NO_CONTROLLER=true ;;
        --direct-goal) USE_WAYPOINTS=false ;;
        *) echo "Unknown option: $option"; exit 1 ;;
    esac
done

if [[ "$BASELINE" != MPC && "$BASELINE" != RL && "$BASELINE" != DTC ]]; then
    echo "Unknown baseline: $BASELINE"
    exit 1
fi

# Load the shared routes; the generator selects the current world's entry.
UTILS_PATH=$(rospack find tbai_ros_utils) || exit 1
rosparam load "$UTILS_PATH/config/world_waypoints.yaml" /global_path_velocity_generator || exit 1
if [ "$USE_WAYPOINTS" = true ]; then
    rosparam get "/global_path_velocity_generator/waypoint_routes/$ENV_NAME" > /dev/null || exit 1
fi

# Automated trials select the controller and gait in their persistent executor.
if [ "$NO_CONTROLLER" = false ]; then
    if [ "$BASELINE" == "MPC" ]; then
        GAIT_NAME=trot
        if [ "$(rosparam get /robot_name)" = "go2" ]; then
            GAIT_NAME=go2_trot
        fi
        rostopic pub /anymal_d/change_controller std_msgs/String "data: WBC" --once
        sleep 1
        rostopic pub /gait_command std_msgs/String "data: $GAIT_NAME" --once
    elif [ "$BASELINE" == "RL" ]; then
        rostopic pub /anymal_d/change_controller std_msgs/String "data: BOB" --once
    elif [ "$BASELINE" == "DTC" ]; then
        rostopic pub /anymal_d/change_controller std_msgs/String "data: DTC" --once
        sleep 1
        rostopic pub /gait_command std_msgs/String "data: trot" --once
    fi
    sleep 1
fi

rosrun tbai_ros_utils global_path_velocity_generator.py __name:=global_path_velocity_generator \
    "_world:=$ENV_NAME" "_planner:=$BASELINE" "_use_waypoints:=$USE_WAYPOINTS"
