#!/bin/bash

# This script will run all ros2 launch files in a tmux session for easy debugging

IMAGE="ghcr.io/ucmercedrobotics/amiga-ros2-bridge"
SESSION="amiga"
WINDOW_INDEX=1

# -- Get project path from script
SCRIPT_DIR="$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"
PROJECT_PATH="$(cd -- "$SCRIPT_DIR/.." && pwd)"

# -- Utilities
start_tmux_session() {
    echo "Starting tmux session: $SESSION"
    tmux set -g mouse on
    tmux new-session -d -s "$SESSION"
}

start_container() {
    echo "Running 'make bash' to start container"
    tmux send-keys -t "$SESSION" "cd $PROJECT_PATH; make -C $PROJECT_PATH bash" C-m
}

attach_tmux() {
    tmux attach -t "$SESSION"
}

wait_for_container() {
    echo "Waiting for container from image ${IMAGE} to start..."

    # The tag depends on more than the CPU arch (e.g. arm64-jetson vs
    # arm64-thor), so take it from the Makefile rather than re-deriving it.
    IMAGE_TAG=$(make -s -C "$PROJECT_PATH" image-tag 2>/dev/null)
    if [ -z "$IMAGE_TAG" ]; then
        echo "Error: could not determine image tag from Makefile."
        exit 1
    fi
    echo "Using image tag: ${IMAGE_TAG}"

    for i in $(seq 30); do
        CONTAINER_ID=$(docker ps -q --filter ancestor="${IMAGE}:${IMAGE_TAG}" | head -n 1)
        if [ -n "$CONTAINER_ID" ]; then
            echo "Container started: $CONTAINER_ID"
            export CONTAINER_ID
            return 0
        fi
        sleep 1
    done
    echo "Error: Timed out waiting for container."
    exit 1
}

run() {
    local CMD="$1"
    local WINDOW_NAME="exec-${WINDOW_INDEX}"
    echo "Creating new tmux window '$WINDOW_NAME'..."

    tmux new-window -t "$SESSION" -n "$WINDOW_NAME" "docker exec -it $CONTAINER_ID bash"
    tmux send-keys -t "$SESSION:$WINDOW_NAME" "$CMD" C-m

    WINDOW_INDEX=$((WINDOW_INDEX + 1))
}

# Ask the user for optional parameters before launching:
#   - robot preset (Carpin vs Reza)
#   - GPS source (Amiga built-in GPS -> gps_antenna, ublox RTK module -> gps_link)
ask_parameters() {
    # Single environment question: Carpin vs Reza
    while true; do
        read -r -p "Is this Carpin Amiga? [y/N]: " ans
        case "$ans" in
            [Yy]* )
                # Carpin preset: VectorNav IMU, no sensor tower
                USE_SENSOR_TOWER="use_lidar:=False"
                VECTOR_NAV="use_vectornav:=True"
                CAM_CONFIG="camera_config:=amiga_cameras.yaml"
                YAW_OFFSET="-p yaw_offset:=1.57"
                KINOVA_IP="192.168.1.10"
                break ;;
            [Nn]* | "" )
                # Reza preset: VectorNav IMU, sensor tower
                USE_SENSOR_TOWER="use_lidar:=True"
                VECTOR_NAV="use_vectornav:=True"
                CAM_CONFIG="camera_config:=reza_cameras.yaml"
                YAW_OFFSET="-p yaw_offset:=1.57"
                KINOVA_IP="10.55.155.10"
                break ;;
            * ) echo "Please answer y or n." ;;
        esac
    done

    # GPS source: Amiga built-in GPS publishes /gps/pvt in the gps_antenna
    # frame; the ublox RTK module (zed_f9p.yaml) publishes in gps_link.
    while true; do
        read -r -p "Use ublox RTK module (gps_link)? N uses Amiga GPS (gps_antenna) [y/N]: " ans
        case "$ans" in
            [Yy]* ) GPS_LINK="gps_link_name:=gps_link"; break ;;
            [Nn]* | "" ) GPS_LINK="gps_link_name:=gps_antenna"; break ;;
            * ) echo "Please answer y or n." ;;
        esac
    done

    export USE_SENSOR_TOWER
    export GPS_LINK
    export VECTOR_NAV
    export CAM_CONFIG
    export YAW_OFFSET

    echo
    echo "Starting bringup..."
}

main() {
    # -- Ask user for optional parameters before proceeding
    ask_parameters

    if tmux has-session -t "$SESSION" 2>/dev/null; then
        echo "Tmux session '$SESSION' already exists. Attaching..."
        attach_tmux
        exit 0
    fi

    start_tmux_session
    start_container
    wait_for_container

    while true; do
        read -r -p "Do you want to run the Kortex MoveIt stack? [y/N]: " ans
        case "$ans" in
            [Yy]* )
                # MoveIt (main arm control)
                run "ros2 launch kortex_move robot.launch.py robot_ip:=$KINOVA_IP vision:=true" "moveit";

                # standard movement node in (x,y,z,r,p,y)
                run "ros2 run kortex_move moveto \
                --ros-args -r /robot_description:=/kinova/robot_description \
                -r /joint_states:=/kinova/joint_states" "moveit-moveto";

                # Vision camera streams
                run "ros2 launch kinova_vision kinova_vision.launch.py \
                depth_registration:=true device:=$KINOVA_IP" "vision";

                # Leaf segmentation (YOLO)
                run "ros2 launch kortex_vision leaf_segmentation.launch.py" "segmentation";

                # Arm control (arm_commander + target_manager)
                run "ros2 launch leaf_grasping_move arm_control.launch.py" "arm-control";

                # Nanospec sensor service
                run "ros2 run nanospec NSP32_service_node" "nanospec";
                break;;
            [Nn]* )
                break;;
            * ) echo "Please answer y or n." ;;
        esac
    done

    # CAN bus nodes always run
    run "ros2 launch amiga_ros2_bridge amiga_streams.launch.py";
    run "ros2 launch amiga_ros2_bridge twist_control.launch.py";

    while true; do
        read -r -p "Do you want to run Nav2 stack? [y/N]: " ans
        case "$ans" in
            [Yy]* )
                sudo make udev -B

                if [[ "$VECTOR_NAV" == *"True"* ]]; then
                    run "ros2 launch vectornav vectornav.launch.py";
                else
                    echo "Defaulting to BNO085 IMU.";
                    run "ros2 run amiga_localization bno085_node --ros-args --params-file \
                         install/amiga_localization/share/amiga_localization/config/bno085_params.yaml";
                fi

                GPS_TOPIC="gps_topic:=/gps/pvt"
                if [[ "$GPS_LINK" != *"gps_antenna"* ]]; then
                    echo "Using UBLOX GPS RTK driver.";
                    run "ros2 launch amiga_localization ublox.launch.py";
                    GPS_TOPIC="gps_topic:=/ublox_gps_node/fix"
                fi

                echo "Launching Nav2 components...";

                # Foxglove
                run "ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8766";
                # run "rviz2";

                # URDF
                run "ros2 launch amiga_ros2_description urdf.launch.py ${USE_SENSOR_TOWER} ${GPS_LINK} ${VECTOR_NAV}";

                # Cameras
                run "ros2 launch amiga_ros2_oakd amiga_cameras.launch.py ${CAM_CONFIG}";

                # Localization
                run "ros2 launch amiga_localization bringup.launch.py ${VECTOR_NAV} ${GPS_TOPIC} use_gps:=True";

                # Nav2
                run "ros2 launch amiga_navigation navigation.launch.py";
                run "ros2 run amiga_navigation lidar_object_navigator --ros-args -p safety_distance:=0.8";
                run "ros2 run amiga_navigation waypoint_follower.py --ros-args ${YAW_OFFSET}";
                # NOTE: the commented node does the same as the below node using only /cmd/vel (no collision avoidance)
                # run "ros2 run amiga_navigation navigate_to_pose_in_frame"
                run "ros2 run amiga_navigation linear_velo --ros-args \
                    -p min_linear_velocity:=0.3 -p max_linear_velocity:=1.0 \
                    -p yaw_slowdown:=0.8 -p max_angular_velocity:=0.7 ${YAW_OFFSET}";
                run "ros2 run amiga_navigation yolo_person_follower.py";
                break;;
            [Nn]* )
                break ;;
            * ) echo "Please answer y or n." ;;
        esac
    done

    # Behavior Tree always runs
    # run "ros2 launch amiga_ros2_behavior_tree bt.launch.py x_offset:=59.5 y_offset:=-7.5";
    # run "ros2 launch amiga_ros2_behavior_tree bt.launch.py x_offset:=2.0 y_offset:=-5.0";
    # run "ros2 launch amiga_ros2_behavior_tree bt.launch.py expect_json:=false payload_length_included:=false";
    run "ros2 launch amiga_ros2_behavior_tree bt.launch.py planner_host:=127.0.0.1";

    attach_tmux
}

main "$@"
