# reBot B601-DM ROS 2 stack: Jazzy + ros2_control + MoveIt 2 (+Servo) + rosbridge + RViz over noVNC.
FROM ros:jazzy
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-moveit ros-jazzy-moveit-servo ros-jazzy-moveit-py \
      ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-controller-manager \
      ros-jazzy-rosbridge-suite ros-jazzy-xacro ros-jazzy-robot-state-publisher \
      ros-jazzy-joint-state-publisher ros-jazzy-rviz2 ros-jazzy-pinocchio \
      ros-jazzy-foxglove-bridge ros-jazzy-launch-testing-ament-cmake \
      socat python3-pip python3-pytest python3-numpy \
      tigervnc-standalone-server novnc websockify fluxbox xterm \
    && rm -rf /var/lib/apt/lists/*
# motorbridge (C ABI used by rebot_hardware) and the MCP SDK for the agent server.
RUN pip3 install --break-system-packages --no-cache-dir --ignore-installed typing_extensions motorbridge==0.6.1 "mcp>=1.10" roslibpy \
 && python3 -c "import motorbridge, pathlib; p = pathlib.Path(motorbridge.__file__).parent / 'lib'; print([x.name for x in p.iterdir()])"
# Cyclone DDS: the stack's DDS on every platform (see docs/native-macos.md, DDS)
RUN apt-get update && apt-get install -y --no-install-recommends ros-jazzy-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*
RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc \
 && echo "[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash" >> /root/.bashrc
WORKDIR /ws
