# Nav2 seul (ni Gazebo ni RViz), pour lancer le banc sur n'importe quel PC.
FROM ros:jazzy-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-nav2-controller ros-jazzy-nav2-mppi-controller ros-jazzy-nav2-planner \
    ros-jazzy-nav2-navfn-planner ros-jazzy-nav2-velocity-smoother \
    ros-jazzy-nav2-collision-monitor ros-jazzy-nav2-lifecycle-manager python3-numpy \
    && rm -rf /var/lib/apt/lists/*
