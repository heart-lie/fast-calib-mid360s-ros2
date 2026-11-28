"""Generate one official Livox ROS2 driver instance for two raw MID-360S topics."""

import argparse
import ipaddress
from pathlib import Path
from .io import write_json


def generate(host_ip, lower_ip, upper_ip, destination):
    addresses = [str(ipaddress.IPv4Address(ip)) for ip in (host_ip, lower_ip, upper_ip)]
    if len(set(addresses)) != 3:
        raise ValueError("Host, lower and upper IP addresses must be distinct")
    path = Path(destination).resolve()
    path.mkdir(parents=True, exist_ok=True)
    for name in ("dual_mid360s_driver.json", "dual_mid360s_driver.launch.py"):
        if (path / name).exists():
            raise ValueError(f"{path / name} already exists; choose a new output directory")
    config = {
        "lidar_summary_info": {"lidar_type": 8},
        "Mid360s": {
            "lidar_net_info": {"cmd_data_port": 56100, "push_msg_port": 56200,
                               "point_data_port": 56300, "imu_data_port": 56400, "log_data_port": 56500},
            "host_net_info": [{"host_ip": addresses[0], "cmd_data_port": 56101,
                               "push_msg_port": 56201, "point_data_port": 56301,
                               "imu_data_port": 56401, "log_data_port": 56501}]},
        "lidar_configs": [
            {"ip": ip, "pcl_data_type": 1, "pattern_mode": 0,
             "extrinsic_parameter": {"roll": 0.0, "pitch": 0.0, "yaw": 0.0, "x": 0, "y": 0, "z": 0}}
            for ip in addresses[1:]]}
    write_json(path / "dual_mid360s_driver.json", config)
    launch = '''# Generated for Livox-SDK/livox_ros_driver2, Mid360s (case-sensitive).
from pathlib import Path
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="dual_mid360s_publisher",
        output="screen",
        parameters=[{
            "xfer_format": 0,
            "multi_topic": 1,
            "data_src": 0,
            "publish_freq": 10.0,
            "output_data_type": 0,
            # Shared raw driver label is NOT a common physical coordinate system.
            "frame_id": "livox_raw",
            "user_config_path": str(Path(__file__).resolve().with_name("dual_mid360s_driver.json")),
            "cmdline_input_bd_code": "livox0000000001",
            "lvx_file_path": "livox_test.lvx"
        }]
    )])
'''
    (path / "dual_mid360s_driver.launch.py").write_text(launch, encoding="utf-8")
    return path


def main(argv=None):
    parser = argparse.ArgumentParser(description="Generate dual MID-360S raw ROS2 driver config")
    parser.add_argument("--host-ip", required=True)
    parser.add_argument("--lower-ip", required=True)
    parser.add_argument("--upper-ip", required=True)
    parser.add_argument("--output", required=True)
    args = parser.parse_args(argv)
    try:
        path = generate(args.host_ip, args.lower_ip, args.upper_ip, args.output)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    print(f"Generated: {path}; confirm physical device-to-topic mapping before recording.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
