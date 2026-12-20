#!/bin/bash
# Dans le conteneur : démarre Nav2 sans carte, puis un essai. Arguments : ceux de banc.py.
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
cd /depot/essais/suivi_personne/banc
C=/depot/src/argos_mission/config
P="--ros-args --params-file $C/nav2_params.yaml --params-file $C/nav2_robot.yaml --params-file suivi.yaml"
{
  ros2 run nav2_controller controller_server $P -r cmd_vel:=cmd_vel_nav &
  ros2 run nav2_planner planner_server $P &
  ros2 run nav2_velocity_smoother velocity_smoother $P -r cmd_vel:=cmd_vel_nav &
  ros2 run nav2_collision_monitor collision_monitor $P &
  ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -p autostart:=true \
    -p node_names:="[controller_server, planner_server, velocity_smoother, collision_monitor]" &
} > /tmp/nav2.log 2>&1
PYTHONDONTWRITEBYTECODE=1 python3 banc.py "$@" || tail -20 /tmp/nav2.log
