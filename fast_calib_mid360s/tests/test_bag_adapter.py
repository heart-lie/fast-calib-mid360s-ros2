"""ROS2-shaped mocks check adapter contracts, not an installed ROS2 runtime."""

import copy
from pathlib import Path
import tempfile
import types
import unittest
from unittest.mock import patch
import numpy as np

from fast_calib_mid360s.io import read_bag


class BagAdapterTests(unittest.TestCase):
    def fixture(self, upper_type="sensor_msgs/msg/PointCloud2", changed_frame=False):
        epoch = 1700000000123456789
        point = np.array([(2.0, 0.0, 0.2, 1), (2.1, 0.1, 0.3, 2), (np.nan, 0, 0, 1)],
                         dtype=[("x", "f4"), ("y", "f4"), ("z", "f4"), ("tag", "u1")])
        messages = []
        for sec in (0.5, 2.0, 3.0, 4.0, 6.0):
            for topic in ("/lower", "/upper"):
                frame = "raw" if not changed_frame or sec != 4 else "changed"
                msg = types.SimpleNamespace(header=types.SimpleNamespace(frame_id=frame), points=point)
                messages.append((topic, msg, epoch + int(sec * 1e9)))

        class Reader:
            def __init__(self):
                self.index = 0

            def open(self, *_):
                pass

            def get_all_topics_and_types(self):
                return [types.SimpleNamespace(name="/lower", type="sensor_msgs/msg/PointCloud2"),
                        types.SimpleNamespace(name="/upper", type=upper_type)]

            def get_metadata(self):
                return types.SimpleNamespace(starting_time=types.SimpleNamespace(nanoseconds=epoch))

            def set_filter(self, *_):
                pass

            def has_next(self):
                return self.index < len(messages)

            def read_next(self):
                message = messages[self.index]
                self.index += 1
                return message

        def read_points(msg, field_names, skip_nans):
            self.assertEqual(field_names, ["x", "y", "z"])
            self.assertTrue(skip_nans)
            # Return mixed-dtype records; adapter must read named fields in XYZ order.
            return msg.points

        modules = {
            "rosbag2_py": types.SimpleNamespace(SequentialReader=Reader,
                                                StorageOptions=lambda **kw: kw,
                                                ConverterOptions=lambda *a: a,
                                                StorageFilter=lambda **kw: kw),
            "rclpy.serialization": types.SimpleNamespace(deserialize_message=lambda data, _: data),
            "sensor_msgs.msg": types.SimpleNamespace(PointCloud2=object),
            "sensor_msgs_py": types.SimpleNamespace(point_cloud2=types.SimpleNamespace(read_points=read_points)),
        }
        sensors = {role: {"topic": "/" + role, "roi_m": [[1, 3], [-1, 1], [-1, 1]],
                          "expected_input_frame": None} for role in ("lower", "upper")}
        return modules, sensors

    def test_common_nanosecond_origin_mixed_fields_roi_and_window(self):
        modules, sensors = self.fixture()
        with tempfile.TemporaryDirectory() as tmp, patch.dict("sys.modules", modules):
            (Path(tmp) / "metadata.yaml").touch()
            clouds, report = read_bag(tmp, sensors, 2, 3, 100)
            self.assertEqual(clouds["lower"].shape, (6, 3))
            self.assertTrue(np.isfinite(clouds["upper"]).all())
            self.assertEqual(report["upper"]["messages"], 3)
            self.assertEqual(report["lower"]["first_record_sec"], 2)
            self.assertEqual(report["upper"]["last_record_sec"], 4)

    def test_wrong_message_type_frame_change_and_memory_limit_fail(self):
        for options, expected in [({"upper_type": "livox_ros_driver2/msg/CustomMsg"}, "PointCloud2"),
                                  ({"changed_frame": True}, "frame_id changed")]:
            modules, sensors = self.fixture(**options)
            with tempfile.TemporaryDirectory() as tmp, patch.dict("sys.modules", modules):
                (Path(tmp) / "metadata.yaml").touch()
                with self.assertRaisesRegex(ValueError, expected):
                    read_bag(tmp, sensors, 2, 3, 100)
        modules, sensors = self.fixture()
        with tempfile.TemporaryDirectory() as tmp, patch.dict("sys.modules", modules):
            (Path(tmp) / "metadata.yaml").touch()
            with self.assertRaisesRegex(ValueError, "max_accumulated_points"):
                read_bag(tmp, sensors, 2, 3, 1)


if __name__ == "__main__":
    unittest.main()
