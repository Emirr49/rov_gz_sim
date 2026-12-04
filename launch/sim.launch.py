"""Full sim: Gazebo + ArduSub SITL + MAVProxy + ros_gz bridges + MAVROS + fake ESP32.

Every port/topic/size comes from the interface contract (arg `contract`).

  ros2 launch rov_sim sim.launch.py [world:=underwater.sdf] [gui:=true] [mavros:=true]
      [fake_hw:=true] [camera_main:=front|bottom] [contract:=/path/to/contract.yaml]
      [x:=0 y:=0 z:=-2 yaw:=0]
"""
import os
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = "rov_sim"
# Thruster/ArduPilot plugin topics and the world's buoyancy <enable> use this name.
MODEL_NAME = "bluerov2"
# Internal gz camera topics, set in models/rov_bluerov2/model.sdf
GZ_CAMERAS = {
    "front": "/rov_sim/front",
    "bottom": "/rov_sim/bottom",
}
RUN_DIR = os.path.expanduser("~/.ros/rov_sim")   # SITL eeprom, MAVProxy logs, rendered model


def resolve_world(world):
    if os.path.isabs(world):
        return world
    return os.path.join(get_package_share_directory(PKG), "worlds", world)


def render_model(contract):
    """Copy of models/rov_bluerov2 with camera size/rate/fov taken from the contract."""
    src = os.path.join(get_package_share_directory(PKG), "models", "rov_bluerov2", "model.sdf")
    tree = ET.parse(src)
    cam = contract["cameras"]
    for sensor in tree.iter("sensor"):
        if sensor.get("type") != "camera":
            continue
        sensor.find("update_rate").text = str(cam["rate_hz"])
        sensor.find("camera/horizontal_fov").text = str(cam["hfov_rad"])
        sensor.find("camera/image/width").text = str(cam["width"])
        sensor.find("camera/image/height").text = str(cam["height"])
    out = os.path.join(RUN_DIR, "model.sdf")
    tree.write(out)
    return out


def bridge_config(contract, camera_main):
    """ros_gz_bridge YAML: cameras (+ main relay), clock, ground-truth pose."""
    cam = contract["cameras"]
    entries = []

    def gz_to_ros(ros_topic, gz_topic, ros_type, gz_type):
        entries.append({"ros_topic_name": ros_topic, "gz_topic_name": gz_topic,
                        "ros_type_name": ros_type, "gz_type_name": gz_type,
                        "direction": "GZ_TO_ROS"})

    def camera(ros_cfg, gz_prefix):
        gz_to_ros(ros_cfg["image_topic"], f"{gz_prefix}/image", "sensor_msgs/msg/Image", "gz.msgs.Image")
        gz_to_ros(ros_cfg["info_topic"], f"{gz_prefix}/camera_info",
                  "sensor_msgs/msg/CameraInfo", "gz.msgs.CameraInfo")

    for name, gz_prefix in GZ_CAMERAS.items():
        camera(cam[name], gz_prefix)
    camera(cam["main"], GZ_CAMERAS[camera_main])
    gz_to_ros("/clock", "/clock", "rosgraph_msgs/msg/Clock", "gz.msgs.Clock")
    gz_to_ros(contract["ground_truth"]["pose_topic"], f"/model/{MODEL_NAME}/pose",
              "geometry_msgs/msg/PoseStamped", "gz.msgs.Pose")

    out = os.path.join(RUN_DIR, "bridge.yaml")
    with open(out, "w") as f:
        yaml.safe_dump(entries, f)
    return out


def launch_setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    os.makedirs(RUN_DIR, exist_ok=True)

    contract_path = arg("contract")
    with open(contract_path) as f:
        contract = yaml.safe_load(f)
    camera_main = arg("camera_main") or contract["cameras"]["main"]["default"]
    if camera_main not in GZ_CAMERAS:
        raise RuntimeError(f"camera_main must be one of {list(GZ_CAMERAS)}, got '{camera_main}'")

    share = get_package_share_directory(PKG)
    world = resolve_world(arg("world"))
    world_name = ET.parse(world).getroot().find("world").get("name")
    gui = arg("gui").lower() == "true"
    sitl, mavlink = contract["sitl"], contract["mavlink"]
    ardupilot_dir = os.environ.get("ARDUPILOT_DIR", os.path.expanduser("~/ardupilot"))
    ardusub = os.environ.get("ARDUSUB_BIN", os.path.join(ardupilot_dir, "build/sitl/bin/ardusub"))
    mavproxy = os.environ.get("MAVPROXY_BIN", os.path.expanduser("~/venv-ardupilot/bin/mavproxy.py"))

    gz_cmd = ["gz", "sim", "-r", "-v", "2", world]
    if not gui:
        gz_cmd[2:2] = ["-s", "--headless-rendering"]
    gazebo = ExecuteProcess(cmd=gz_cmd, output="screen", name="gazebo")

    actions = [
        gazebo,
        # Closing the Gazebo window stops the whole sim
        RegisterEventHandler(OnProcessExit(target_action=gazebo,
                                           on_exit=[EmitEvent(event=Shutdown(reason="gazebo exited"))])),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-world", world_name, "-name", MODEL_NAME, "-file", render_model(contract),
                        "-x", arg("x"), "-y", arg("y"), "-z", arg("z"), "-Y", arg("yaw")]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="gz_bridge", output="screen",
             parameters=[{"config_file": bridge_config(contract, camera_main)}]),
        # -w wipes eeprom so the defaults file always applies; SITL waits for Gazebo on JSON :9002
        ExecuteProcess(name="ardusub", cwd=RUN_DIR, output="log",
                       cmd=[ardusub, "-S", "-w", "-M", "JSON", f"-I{sitl['instance']}",
                            "--home", sitl["home"], "--sim-address=127.0.0.1",
                            "--defaults", os.path.join(ardupilot_dir, sitl["defaults"]) + ","
                            + os.path.join(share, sitl["vehicle_params"])]),
        TimerAction(period=2.0, actions=[  # let SITL open its TCP port
            # pure router: no modules (no param download, no terrain tiles from the internet)
            ExecuteProcess(name="mavproxy", cwd=RUN_DIR, output="log",
                           cmd=[mavproxy, "--master", mavlink["sitl_master"], "--non-interactive",
                                "--state-basedir", RUN_DIR, "--default-modules="]
                           + [a for url in mavlink["outputs"].values() for a in ("--out", url)]),
        ]),
    ]

    if arg("mavros").lower() == "true":
        m = contract["mavros"]
        # = mavros apm.launch, plus config/mavros_sim.yaml; started after MAVProxy so its first
        # requests aren't lost
        actions.append(TimerAction(period=4.0, actions=[Node(
            package="mavros", executable="mavros_node", output="screen",
            parameters=[os.path.join(get_package_share_directory("mavros"), "launch", "apm_config.yaml"),
                        os.path.join(share, "config", "mavros_sim.yaml"),
                        {"fcu_url": m["fcu_url"], "gcs_url": m["gcs_url"],
                         "tgt_system": m["tgt_system"], "tgt_component": 1, "fcu_protocol": "v2.0"}])]))

    if arg("fake_hw").lower() == "true":
        actions.append(Node(package=PKG, executable="fake_esp32.py", name="fake_esp32", output="screen",
                            parameters=[{"contract": contract_path}]))
    return actions


def generate_launch_description():
    share = get_package_share_directory(PKG)
    args = [
        ("world", "underwater.sdf", "world file name (in rov_sim/worlds) or absolute path"),
        ("gui", "true", "show the Gazebo GUI"),
        ("mavros", "true", "start MAVROS on the contract's fcu_url"),
        ("fake_hw", "true", "start the fake ESP32 node"),
        ("camera_main", "", "front | bottom; empty = contract default"),
        ("contract", os.path.join(share, "config", "interface_contract.yaml"), "interface contract YAML"),
        ("x", "0", "spawn x [m]"), ("y", "0", "spawn y [m]"), ("z", "-2", "spawn z [m]"),
        ("yaw", "0", "spawn yaw [rad]"),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in args]
        + [OpaqueFunction(function=launch_setup)])