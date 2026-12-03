# Model 1 V3: Autonomous Underwater Vehicle Simulation (ROS 2)

A ROS 2 Humble simulation of a small fin-steered underwater vehicle in Gazebo Fortress: CAD-based model, custom water-force plugin, keyboard driving, cascaded PID control, 3D waypoint missions and RViz2 visualization.

![Autonomous waypoint mission in RViz2](docs/images/mission.gif)

*Planned path (yellow) and actual path (blue). Playback is sped up. Recorded with the earlier lightweight simulator.*

![Cutaway of the CAD model](docs/images/cutaway.png)

## Architecture

![Nodes and topics](docs/images/architecture.png)

| Package | Purpose |
|---|---|
| `model1_description` | URDF and CAD meshes, five moving joints, RViz2 view |
| `model1_gazebo` | Gazebo Fortress world, water-force plugin (C++), thruster, sensors, ROS bridge |
| `model1_control` | Teleop, cascaded PID, fin mixing, step trial |
| `model1_navigation` | Waypoint guidance, sonar-based avoidance, path display |
| `model1_bringup` | Launch files for the visualization and full simulation stages |

Obstacle avoidance is unfinished. It triggers but does not reliably complete a mission.

## Results

These numbers were measured earlier with a lightweight Python simulator that used the same controller, topics and CAD model. That simulator has been removed from this repository. They have not been re-measured in Gazebo.

![Depth response before and after tuning](docs/images/depth_tuning.png)

| Test | Result |
|---|---|
| Depth, 1 m step | Overshoot 15.9% before tuning, 4.4% after. Settles within 5 cm in 11.0 s |
| Heading, 60 degree step | Settles in 4.7 s with about 1% overshoot |
| Speed, 0.25 m/s step | Settles in about 1 s with about 15% overshoot |
| Turning radius | About 3.5 m |

Plots, logs and `metrics.json` are in [`results/`](results/). The depth integral gain was lowered from 0.012 to 0.002 for the tuned run.

## Run it

Requires Ubuntu 22.04, ROS 2 Humble desktop, Gazebo Fortress and the `ros_gz` bridge packages. The optional `ros2_control:=true` mode also needs `gz_ros2_control`.

```bash
mkdir -p ~/auv_ws && cd ~/auv_ws
git clone https://github.com/TomasNader7/auv-ros2-simulation.git src/auv
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
chmod +x src/auv/src/*/scripts/*.py
colcon build --symlink-install
source install/setup.bash
ros2 launch model1_bringup simulation.launch.py
```

In a second terminal (source both setup files): `ros2 run model1_control teleop.py`

| Keys | Action |
|---|---|
| W / S | Throttle up or down |
| A / D | Turn left or right |
| R / F | Nose up or down |
| N, Space | Center fins, stop |
| G / M | Autonomous or manual |

Launch options: `gui:=false` (headless Gazebo), `rviz:=false`, `navigation:=false`, `obstacles:=false`, `current:="0 0.15 0"` (world-frame water current), `ros2_control:=true`.

- **Waypoint mission:** launch with `navigation:=true` (the default), then press **G** in teleop. Waypoints are in `src/model1_navigation/config/mission.yaml`.
- **PID step test:** launch with `navigation:=false obstacles:=false csv_path:=$HOME/run.csv`, run `ros2 run model1_control step_trial.py`, then `python3 src/auv/tools/evaluate.py ~/run.csv --step-trial --output ~/eval`. The evaluation script needs `numpy`, `matplotlib` and `pyyaml`.
- **CAD import:** `tools/import_cad.py` rebuilds the URDF and meshes from the original STEP file. It needs `cadquery` and `scipy`.

## Limitations

- Physics coefficients, mass and inertia are estimates and are not validated.
- Odometry is simulator ground truth with no sensor noise.
- Sonar is a flat range fan.
- Water current (`current:=`) has not been validated.

## License

MIT. See [LICENSE](LICENSE).
