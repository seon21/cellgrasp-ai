# Deferred Ubuntu setup (ROS 2 Humble / MoveIt 2)

**Not executed yet.** Container is a simulation-only template; no hardware device, serial port, GPU, privileged mode or physical controller is passed through. Ubuntu host needs Docker Engine, Compose v2, working X11/XWayland, and local Docker permissions. No ROS installation on the host. The image tag is not digest-pinned; record the image digest when the Bengaluru build succeeds.

From the repo root on Ubuntu:

```bash
docker compose -f docker/docker-compose.yml build
# Permit only local root (container user) to access the X server temporarily:
xhost +SI:localuser:root
docker compose -f docker/docker-compose.yml run --rm gantry
```

Inside the container:

```bash
source /opt/ros/humble/setup.bash
cd /ws
colcon build --symlink-install
source install/setup.bash
xacro src/cellgrasp_gantry_description/urdf/cellgrasp_gantry.urdf.xacro planning_safe:=true mock_control:=false > /tmp/r01_safe.urdf
check_urdf /tmp/r01_safe.urdf
ros2 launch cellgrasp_gantry_description display.launch.py
```

Close the display launch with Ctrl+C before starting MoveIt (avoid duplicate publishers).

```bash
ros2 launch cellgrasp_gantry_moveit_config demo.launch.py
```

In a second host terminal: `docker compose -f docker/docker-compose.yml ps`, then use the running container ID:
```bash
docker exec -it $(docker ps --filter label=com.docker.compose.service=gantry --format '{{.ID}}' | head -n1) bash
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
ros2 control list_controllers
ros2 topic echo /joint_states --once
ros2 run tf2_ros tf2_echo base_link tcp_link
ros2 run tf2_ros tf2_echo base_link camera_optical_frame
```

Expected home TCP (0.145, 0.145, 0.160) metres. MoveIt: use group **gantry**, joint-space goals only. First verify the home state is collision-free; do NOT bypass failed checks. Use small free-space motions after reviewing scene; test rejection of Z=-0.120 m and target acceptance at -0.074 m only if pose is collision-free. Mock hardware is not a safety barrier even if planning rejects unsafe targets. No physical execution.

When finished: Ctrl+C, exit the container, then `xhost -SI:localuser:root`. If X11 is unavailable, stop and configure a trusted local display; don't grant unrestricted `xhost +`.

References: [Humble MoveIt configuration](https://moveit.picknik.ai/humble/doc/how_to_guides/moveit_configuration/moveit_configuration_tutorial.html), [launch files](https://moveit.picknik.ai/humble/doc/how_to_guides/moveit_launch_files/moveit_launch_files_tutorial.html), [controllers](https://moveit.picknik.ai/humble/doc/examples/controller_configuration/controller_configuration_tutorial.html).
