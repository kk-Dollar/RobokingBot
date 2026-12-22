# Source this in EVERY terminal used with the 3-robot simulation (FMS, submit_tasks, ros2 CLI):
#   source ~/RobokingBot/ws/src/amr_bringup/config/multi_robot_env.sh
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/cyclonedds_localhost.xml
