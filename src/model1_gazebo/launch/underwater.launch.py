"""Build an SDFormat 1.8 world from the installed CAD description and start Fortress."""

import math
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.actions import EmitEvent
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def put(parent, tag, value):
    element = ET.SubElement(parent, tag)
    element.text = str(value) if not isinstance(value, list) else " ".join(map(str, value))
    return element


def system(parent, filename, name, fields=None):
    plugin = ET.SubElement(parent, "plugin", filename=filename, name=name)
    for key, value in (fields or {}).items():
        put(plugin, key, value)


def builtin(parent, filename, name, fields=None):
    system(parent, f"ignition-gazebo-{filename}-system", f"ignition::gazebo::systems::{name}", fields)


def geometry_pose(parent):
    origin = parent.find("origin")
    if origin is None:
        return "0 0 0 0 0 0"
    return f"{origin.get('xyz', '0 0 0')} {origin.get('rpy', '0 0 0')}"


def add_links(model, urdf, share, config):
    for source in urdf.findall("link"):
        name = source.get("name")
        if source.find("inertial") is None:
            continue
        link = ET.SubElement(model, "link", name=name)
        if name != "base_link":
            joint_origin = next(j for j in urdf.findall("joint") if j.find("child").get("link") == name)
            put(link, "pose", geometry_pose(joint_origin))
        inertial_source = source.find("inertial")
        inertial = ET.SubElement(link, "inertial")
        if name == "base_link":
            put(inertial, "pose", config["center_of_gravity"] + [0, 0, 0])
        put(inertial, "mass", inertial_source.find("mass").get("value"))
        inertia = ET.SubElement(inertial, "inertia")
        for key, value in inertial_source.find("inertia").attrib.items():
            put(inertia, key, value)

        for kind in ("visual", "collision"):
            for source_geometry in source.findall(kind):
                item = ET.SubElement(link, kind, name=source_geometry.get("name"))
                put(item, "pose", geometry_pose(source_geometry))
                mesh = ET.SubElement(ET.SubElement(item, "geometry"), "mesh")
                filename = source_geometry.find("./geometry/mesh").get("filename")
                prefix = "package://model1_description/"
                if not filename.startswith(prefix):
                    raise ValueError(f"Unexpected mesh URI {filename}")
                mesh_path = share / filename.removeprefix(prefix)
                if not mesh_path.is_file():
                    raise FileNotFoundError(mesh_path)
                put(mesh, "uri", mesh_path.as_uri())
                if kind == "visual":
                    material = ET.SubElement(item, "material")
                    color = source_geometry.find("./material/color").get("rgba")
                    put(material, "ambient", color)
                    put(material, "diffuse", color)


def add_sensors(model, urdf):
    hull = model.find("./link[@name='base_link']")
    for name, kind, topic, rate in (
        ("camera", "camera", "/model1/camera/raw", 15),
        ("sonar", "gpu_lidar", "/model1/sonar/raw", 12),
        ("imu", "imu", "/model1/imu/raw", 50),
    ):
        sensor = ET.SubElement(hull, "sensor", name=name, type=kind)
        mount = urdf.find(f"./joint[@name='{name}_link_joint']")
        put(sensor, "pose", geometry_pose(mount))
        put(sensor, "topic", topic)
        put(sensor, "update_rate", rate)
        put(sensor, "always_on", "true")
        if name == "camera":
            camera = ET.SubElement(sensor, "camera")
            put(camera, "horizontal_fov", 1.25)
            image = ET.SubElement(camera, "image")
            put(image, "width", 640)
            put(image, "height", 480)
            put(image, "format", "R8G8B8")
            clip = ET.SubElement(camera, "clip")
            put(clip, "near", 0.03)
            put(clip, "far", 35.0)
        elif name == "sonar":
            # Use the ray payload shown in the Fortress gpu_lidar example.
            ray = ET.SubElement(sensor, "ray")
            scan = ET.SubElement(ET.SubElement(ray, "scan"), "horizontal")
            for key, value in {"samples": 61, "resolution": 1, "min_angle": -0.52, "max_angle": 0.52}.items():
                put(scan, key, value)
            ranges = ET.SubElement(ray, "range")
            for key, value in {"min": 0.20, "max": 12.0, "resolution": 0.02}.items():
                put(ranges, key, value)


def make_world(template, urdf, share, config, ros2_control_path=None, obstacles=True):
    tree = ET.parse(template)
    world = tree.getroot().find("world")
    if not obstacles:
        for model in world.findall("model"):
            if model.get("name") != "seabed":
                world.remove(model)
    world.find("gravity").text = f"0 0 {-config['gravity']}"
    model = ET.SubElement(world, "model", name="model1", canonical_link="base_link")
    put(model, "pose", config["spawn"])
    put(model, "self_collide", "false")
    add_links(model, urdf, share, config)
    add_sensors(model, urdf)

    for source in urdf.findall("joint"):
        if source.get("type") == "fixed":
            continue
        name = source.get("name")
        propeller = source.get("type") == "continuous"
        joint = ET.SubElement(model, "joint", name=name, type="revolute")
        put(joint, "parent", source.find("parent").get("link"))
        put(joint, "child", source.find("child").get("link"))
        axis = ET.SubElement(joint, "axis")
        put(axis, "xyz", source.find("axis").get("xyz"))
        source_limit = source.find("limit")
        limit = ET.SubElement(axis, "limit")
        if not propeller:
            put(limit, "lower", source_limit.get("lower"))
            put(limit, "upper", source_limit.get("upper"))
        put(limit, "effort", source_limit.get("effort") if propeller else config["fin_effort"])
        put(limit, "velocity", source_limit.get("velocity") if propeller else config["fin_rate"])
        dynamics = ET.SubElement(axis, "dynamics")
        put(dynamics, "damping", 0.001 if propeller else 0.05)
        if not propeller and ros2_control_path is None:
            p, i, d = config["fin_gains"]
            builtin(model, "joint-position-controller", "JointPositionController", {
                "joint_name": name, "topic": f"/model1/actuators/{name}",
                "p_gain": p, "i_gain": i, "d_gain": d,
                "cmd_min": -config["fin_effort"], "cmd_max": config["fin_effort"],
            })

    if ros2_control_path is not None:
        system(model, "gz_ros2_control-system", "gz_ros2_control::GazeboSimROS2ControlPlugin", {
            "robot_param": "robot_description",
            "robot_param_node": "robot_state_publisher",
            "parameters": ros2_control_path,
        })
    builtin(model, "thruster", "Thruster", {
        "namespace": "model1", "joint_name": "propeller_joint",
        "fluid_density": config["density"], "propeller_diameter": config["propeller_diameter"],
        "thrust_coefficient": config["thrust_coefficient"], "velocity_control": "true",
        "min_thrust_cmd": 0.0, "max_thrust_cmd": config["max_thrust"],
    })
    builtin(model, "hydrodynamics", "Hydrodynamics", {
        "link_name": "base_link", "default_current": config["current"], **config["hydrodynamics"],
    })
    water_fields = ("density", "volume", "gravity", "current", "buoyancy_center", "surface_z",
                    "hull_radius", "fin_area", "lift_slope", "profile_drag", "induced_drag", "stall_angle")
    system(model, "libmodel1_water.so", "model1::WaterForces", {key: config[key] for key in water_fields})
    builtin(model, "odometry-publisher", "OdometryPublisher", {
        "dimensions": 3, "odom_frame": "world", "robot_base_frame": "base_link",
        "odom_topic": "/model1/ground_truth", "odom_publish_frequency": 50,
    })
    builtin(model, "joint-state-publisher", "JointStatePublisher", {"topic": "/joint_states"})
    ET.indent(tree)
    return tree


def start(context):
    share = Path(get_package_share_directory("model1_gazebo"))
    description_share = Path(get_package_share_directory("model1_description"))
    robot_xml = (description_share / "urdf/model1.urdf").read_text(encoding="utf-8")
    with open(LaunchConfiguration("vehicle_config").perform(context), encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    override = LaunchConfiguration("current").perform(context).split()
    if override:
        if len(override) != 3 or not all(math.isfinite(float(value)) for value in override):
            raise ValueError("current must be three finite world-frame speeds, for example '0 0.15 0'")
        config["current"] = list(map(float, override))
    robot = ET.fromstring(robot_xml)
    use_ros2_control = LaunchConfiguration("ros2_control").perform(context) == "true"
    fin_joints = [joint for joint in robot.findall("joint") if joint.get("type") == "revolute"]
    if use_ros2_control:
        resources = ET.SubElement(robot, "ros2_control", name="Model1FinSystem", type="system")
        put(ET.SubElement(resources, "hardware"), "plugin", "gz_ros2_control/GazeboSimSystem")
        for joint in fin_joints:
            handle = ET.SubElement(resources, "joint", name=joint.get("name"))
            command = ET.SubElement(handle, "command_interface", name="position")
            for name, field in (("min", "lower"), ("max", "upper")):
                ET.SubElement(command, "param", name=name).text = joint.find("limit").get(field)
            for state_name in ("position", "velocity", "effort"):
                ET.SubElement(handle, "state_interface", name=state_name)
        robot_xml = ET.tostring(robot, encoding="unicode")
    controls = share / "config/ros2_control.yaml" if use_ros2_control else None
    tree = make_world(share / "worlds/underwater.sdf", robot, description_share, config, controls,
                      LaunchConfiguration("obstacles").perform(context) == "true")
    with tempfile.NamedTemporaryFile(prefix="model1_", suffix=".sdf", delete=False) as stream:
        world_file = Path(stream.name)
        tree.write(stream, encoding="utf-8", xml_declaration=True)
    lib = str(Path(get_package_prefix("model1_gazebo")) / "lib")
    paths = [lib, os.environ.get("IGN_GAZEBO_SYSTEM_PLUGIN_PATH", "")]
    if use_ros2_control:
        paths.append(str(Path(get_package_prefix("gz_ros2_control")) / "lib"))
    command = ["ign", "gazebo", "-r", "-v", "3"]
    if LaunchConfiguration("gui").perform(context) == "false":
        command += ["-s", "--headless-rendering"]
    sim = ExecuteProcess(cmd=command + [str(world_file)], output="screen",
                         additional_env={"IGN_GAZEBO_SYSTEM_PLUGIN_PATH": os.pathsep.join(filter(None, paths))})

    # Fortress uses ignition.msgs names in the Humble bridge.
    sensors = [
        ("/clock", "rosgraph_msgs/msg/Clock", "Clock"),
        ("/joint_states", "sensor_msgs/msg/JointState", "Model"),
        ("/model1/ground_truth", "nav_msgs/msg/Odometry", "Odometry"),
        ("/model1/sonar/raw", "sensor_msgs/msg/LaserScan", "LaserScan"),
        ("/model1/camera/raw", "sensor_msgs/msg/Image", "Image"),
        ("/model1/imu/raw", "sensor_msgs/msg/Imu", "IMU"),
    ]
    commands = [] if use_ros2_control else [f"/model1/actuators/{joint.get('name')}" for joint in fin_joints]
    thrust_topic = "/model/model1/joint/propeller_joint/cmd_thrust"
    bridge = [f"{topic}@{ros_type}[ignition.msgs.{ign_type}" for topic, ros_type, ign_type in sensors]
    bridge += [f"{topic}@std_msgs/msg/Float64]ignition.msgs.Double" for topic in [*commands, thrust_topic]]
    clock = {"use_sim_time": True}
    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(
            function=lambda _: world_file.unlink(missing_ok=True) or [])])),
        RegisterEventHandler(OnProcessExit(target_action=sim, on_exit=[EmitEvent(event=Shutdown())])),
        sim,
        Node(package="ros_gz_bridge", executable="parameter_bridge", arguments=bridge, output="screen"),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[clock, {"robot_description": robot_xml}]),
        Node(package="model1_gazebo", executable="sim_feedback.py", output="screen",
             parameters=[clock, {"density": config["density"], "gravity": config["gravity"],
                                 "surface_z": config["surface_z"]}]),
    ]
    if use_ros2_control:
        actions.append(Node(package="controller_manager", executable="spawner", output="screen",
                            arguments=["fin_position_controller", "--controller-manager-timeout", "30"]))
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory("model1_gazebo"))
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("current", default_value=""),
        DeclareLaunchArgument("obstacles", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("ros2_control", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("vehicle_config", default_value=str(share / "config/vehicle.yaml")),
        OpaqueFunction(function=start),
    ])
