"""File and ROS2 bag adapters. ROS imports stay lazy for portable offline tests."""

import json
from pathlib import Path
import numpy as np


def read_json(path):
    with Path(path).open(encoding="utf-8-sig") as stream:
        return json.load(stream)


def write_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def resolve(base, path):
    path = Path(path).expanduser()
    return path if path.is_absolute() else base / path


def read_cloud(path):
    path = Path(path)
    if path.suffix.lower() == ".npy":
        cloud = np.load(path, allow_pickle=False)
    elif path.suffix.lower() in (".xyz", ".txt", ".csv"):
        cloud = np.loadtxt(path, delimiter="," if path.suffix.lower() == ".csv" else None, ndmin=2)
    else:
        raise ValueError(f"Unsupported input {path}; use NPY/XYZ/CSV or a ROS2 bag directory")
    if cloud.ndim != 2 or cloud.shape[1] < 3 or len(cloud) == 0:
        raise ValueError(f"Empty or invalid XYZ cloud: {path}")
    return np.asarray(cloud[:, :3], dtype=float)


def write_pcd(path, cloud):
    cloud = np.asarray(cloud)
    with Path(path).open("w", encoding="ascii", newline="\n") as stream:
        stream.write("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
                     f"COUNT 1 1 1\nWIDTH {len(cloud)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
                     f"POINTS {len(cloud)}\nDATA ascii\n")
        np.savetxt(stream, cloud, fmt="%.7f")


def read_bag(path, sensors, start_sec, duration_sec, max_points, storage_id=""):
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import PointCloud2
        from sensor_msgs_py import point_cloud2
    except ImportError as exc:
        raise RuntimeError("ROS2 bag mode needs a sourced ROS2 environment, rosbag2_py and "
                           "sensor_msgs_py; see README_zh.md") from exc
    path = Path(path)
    if not (path / "metadata.yaml").is_file():
        raise ValueError(f"Use the ROS2 bag directory containing metadata.yaml: {path}")
    if duration_sec <= 0 or start_sec < 0:
        raise ValueError("Bag start_sec must be >=0 and duration_sec must be >0")
    topics = [sensors[role]["topic"] for role in ("lower", "upper")]
    if len(set(topics)) != 2:
        raise ValueError("Upper and lower must have DISTINCT raw point-cloud topics")
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=storage_id),
                rosbag2_py.ConverterOptions("", ""))
    types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    for topic in topics:
        if types.get(topic) != "sensor_msgs/msg/PointCloud2":
            raise ValueError(f"{topic} is absent or not PointCloud2 ({types.get(topic)}). "
                             "Set Livox xfer_format=0, multi_topic=1. Available: " + str(types))
    # Keep the bag's global recording origin; do not choose separate sensor time origins.
    metadata = reader.get_metadata()
    starting_time = metadata.starting_time
    # ROS2 Humble exposes rclpy.time.Time, not Python datetime.
    if hasattr(starting_time, "nanoseconds"):
        origin_ns = int(starting_time.nanoseconds)
    elif hasattr(starting_time, "timestamp"):
        origin_ns = int(starting_time.timestamp() * 1e9)
    else:
        raise RuntimeError("Unsupported rosbag2 metadata starting_time representation")
    begin = origin_ns + int(start_sec * 1e9)
    end = begin + int(duration_sec * 1e9)
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    chunks = {role: [] for role in ("lower", "upper")}
    counts = dict.fromkeys(chunks, 0)
    frames = {role: set() for role in chunks}
    times = {role: [] for role in chunks}
    for_topic = dict(zip(topics, chunks))
    while reader.has_next():
        topic, serialized, timestamp = reader.read_next()
        if timestamp < begin or timestamp >= end:
            continue
        role = for_topic[topic]
        msg = deserialize_message(serialized, PointCloud2)
        expected = sensors[role].get("expected_input_frame")
        if expected and msg.header.frame_id != expected:
            raise ValueError(f"{role}: expected frame {expected}, got {msg.header.frame_id}")
        frames[role].add(msg.header.frame_id)
        if len(frames[role]) > 1:
            raise ValueError(f"{role}: frame_id changed inside one static observation")
        # Humble read_points_numpy checks ALL message fields for equal datatypes,
        # even with field_names. Livox includes float XYZ and uint tag/line fields.
        # read_points preserves a structured dtype and supports this mixed layout.
        records = point_cloud2.read_points(msg, field_names=["x", "y", "z"], skip_nans=True)
        if isinstance(records, np.ndarray) and records.dtype.names:
            xyz = np.column_stack([records[axis].reshape(-1) for axis in ("x", "y", "z")]).astype(float)
        else:
            xyz = np.asarray(list(records), dtype=float).reshape(-1, 3)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        # Crop before accumulating to bound memory. The detector validates ROI again.
        roi = np.asarray(sensors[role]["roi_m"], dtype=float)
        xyz = xyz[((xyz >= roi[:, 0]) & (xyz <= roi[:, 1])).all(axis=1)]
        counts[role] += len(xyz)
        if counts[role] > max_points:
            raise ValueError(f"{role}: max_accumulated_points exceeded; tighten ROI or shorten window")
        chunks[role].append(xyz)
        times[role].append((timestamp - origin_ns) / 1e9)
    clouds, diagnostics = {}, {}
    for role in chunks:
        if not chunks[role] or counts[role] == 0:
            raise ValueError(f"No points for {role} in selected time window / ROI")
        clouds[role] = np.concatenate(chunks[role])
        diagnostics[role] = {"input_frames": sorted(frames[role]), "messages": len(chunks[role]),
                             "points_after_roi": counts[role], "first_record_sec": times[role][0],
                             "last_record_sec": times[role][-1]}
        # This workflow assumes BOTH sensors and the board are static during the entire window.
        if times[role][-1] - times[role][0] < duration_sec * 0.5:
            raise ValueError(f"{role}: point messages cover less than half the requested window")
    return clouds, diagnostics
