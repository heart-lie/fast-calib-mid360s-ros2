import copy
import json
from pathlib import Path
import tempfile
import unittest
import numpy as np
from scipy.spatial.transform import Rotation

from fast_calib_mid360s.cli import run, validate_config
from fast_calib_mid360s.demo import board_cloud
from fast_calib_mid360s.detection import detect, fit_plane, rectangle_error
from fast_calib_mid360s.driver import generate
from fast_calib_mid360s.geometry import rigid_fit, rotation_distance_deg, solve, transform
from fast_calib_mid360s.io import read_json, write_json


ROOT = Path(__file__).resolve().parents[1]


def config():
    value = read_json(ROOT / "config/dual_mid360s.json")
    value["calibration"]["initial_translation_m"] = [0, 0, 0.3]
    value["sensors"]["lower"]["topic"] = "/lower/raw"
    value["sensors"]["upper"]["topic"] = "/upper/raw"
    return value


def observations(noise=0.0005):
    rng = np.random.default_rng(21)
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_euler("xyz", [1, -1.5, 0.5], degrees=True).as_matrix()
    matrix[:3, 3] = [0.01, -0.015, 0.31]
    board = np.array([[0, -0.25, -0.2], [0, 0.25, -0.2], [0, 0.25, 0.2], [0, -0.25, 0.2]])
    output = []
    for i in range(6):
        pose = np.eye(4)
        pose[:3, :3] = Rotation.from_euler("xyz", [i * 2, i * 4, -i * 3], degrees=True).as_matrix()
        pose[:3, 3] = [2 + i * 0.2, 0.1 * i, 0.1 + i * 0.05]
        lower = transform(board, pose)
        upper = transform(lower, np.linalg.inv(matrix))
        output.append({"name": f"pose_{i}", "role": "train" if i < 4 else "validation",
                       "lower": lower[rng.permutation(4)] + rng.normal(0, noise, (4, 3)),
                       "upper": upper[rng.permutation(4)] + rng.normal(0, noise, (4, 3))})
    return matrix, output


class GeometryTests(unittest.TestCase):
    def test_shuffled_centers_outlier_and_transform_direction(self):
        truth, obs = observations()
        corrupted = copy.deepcopy(obs[0])
        corrupted["name"] = "corrupted"
        corrupted["upper"] += [0.3, 0.2, -0.2]
        fitted, active = solve(obs[:4] + [corrupted], config()["calibration"])
        self.assertEqual(active, [0, 1, 2, 3])
        self.assertLess(np.linalg.norm(fitted[:3, 3] - truth[:3, 3]), 0.006)
        self.assertLess(rotation_distance_deg(fitted[:3, :3], truth[:3, :3]), 0.15)
        p = np.array([[1, 2, 3]])
        np.testing.assert_allclose(transform(transform(p, fitted), np.linalg.inv(fitted)), p)
        self.assertGreater(fitted[2, 3], 0.29)

    def test_planar_is_valid_but_line_is_not(self):
        plane = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]])
        fitted = rigid_fit(plane, plane + [0, 0, 0.3])
        np.testing.assert_allclose(fitted[:3, 3], [0, 0, 0.3])
        with self.assertRaises(ValueError):
            rigid_fit(np.array([[0, 0, 0], [1, 0, 0], [2, 0, 0]]), plane[:3])

    def test_wrong_height_or_missing_prior_rejected(self):
        _, obs = observations()
        settings = config()["calibration"]
        settings["initial_translation_m"] = [0, 0, 2]
        with self.assertRaises(ValueError):
            solve(obs, settings)
        settings["initial_translation_m"] = None
        with self.assertRaises(ValueError):
            solve(obs, settings)


class DetectionTests(unittest.TestCase):
    def test_noisy_cloud_holes_and_plane_parallel_axis(self):
        cfg = config()
        rng = np.random.default_rng(31)
        xyz = board_cloud(rng, 36000) + [2.5, 0.1, 0.2]
        # Add NaNs and a separated background plane: finite filtering and plane fitting matter.
        xyz = np.vstack((xyz, [np.nan, 0, 0], rng.uniform([3.5, -0.6, -0.4], [3.5, 0.6, 0.6], (300, 3))))
        detected = detect(xyz, [[1, 4], [-1, 1], [-1, 1]], cfg["board"], cfg["detector"])
        truth = np.array([[2.5, -0.15, 0], [2.5, 0.35, 0], [2.5, 0.35, 0.4], [2.5, -0.15, 0.4]])
        distance = np.linalg.norm(detected["centers"][:, None] - truth[None], axis=2)
        self.assertLess(distance.min(axis=1).max(), 0.004)
        self.assertEqual(len(detected["stats"]["circles"]), 4)
        # Exact Z-plane exercises the singular orientation that troubled axis-angle approaches.
        plane = np.column_stack((rng.uniform(-1, 1, (1000, 2)), np.full(1000, 2.0)))
        _, origin, basis, normal = fit_plane(plane, cfg["detector"], rng)
        self.assertTrue(np.isfinite(basis).all())
        np.testing.assert_allclose(basis.T @ basis, np.eye(2), atol=1e-10)
        self.assertAlmostEqual(abs(normal[2]), 1)

    def test_missing_holes_and_bad_roi_rejected(self):
        cfg = config()
        rng = np.random.default_rng(4)
        xyz = np.column_stack((np.full(12000, 2.5), rng.uniform(-0.5, 0.5, (12000, 2))))
        with self.assertRaisesRegex(ValueError, "holes"):
            detect(xyz, [[1, 4], [-1, 1], [-1, 1]], cfg["board"], cfg["detector"])
        with self.assertRaisesRegex(ValueError, "ROI"):
            detect(xyz, [[4, 1], [-1, 1], [-1, 1]], cfg["board"], cfg["detector"])

    def test_rectangle_requires_all_pairwise_lengths(self):
        rectangle = np.array([[0, 0], [0.5, 0], [0.5, 0.4], [0, 0.4]])
        self.assertLess(rectangle_error(rectangle[[2, 0, 3, 1]], 0.5, 0.4), 1e-12)
        rectangle[3] += [0.15, -0.15]
        self.assertGreater(rectangle_error(rectangle, 0.5, 0.4), 0.05)


class WorkflowTests(unittest.TestCase):
    def center_config(self, directory, corrupt_validation=False):
        cfg = config()
        truth, obs = observations()
        cfg["scenes"] = []
        for item in obs:
            if corrupt_validation and item["role"] == "validation":
                item["upper"] += [0.06, 0, 0]
            filename = item["name"] + ".json"
            write_json(directory / filename, {r: item[r].tolist() for r in ("lower", "upper")})
            cfg["scenes"].append({"name": item["name"], "role": item["role"], "centers": filename})
        cfg["output_dir"] = "output"
        write_json(directory / "config.json", cfg)
        return directory / "config.json", truth

    def test_cli_result_direction_tf_and_refuse_overwrite(self):
        with tempfile.TemporaryDirectory() as tmp:
            path, truth = self.center_config(Path(tmp))
            self.assertEqual(run(path), 0)
            result = read_json(Path(tmp) / "output/result.json")
            self.assertEqual(result["parent_frame"], "mid360s_lower")
            self.assertEqual(result["child_frame"], "mid360s_upper")
            np.testing.assert_allclose(np.array(result["T_lower_upper"]) @ np.array(result["T_upper_lower"]), np.eye(4), atol=1e-10)
            command = (Path(tmp) / "output/publish_tf.sh").read_text()
            self.assertIn("--frame-id mid360s_lower --child-frame-id mid360s_upper", command)
            with self.assertRaisesRegex(ValueError, "exists"):
                run(path)

    def test_validation_is_held_out_and_failure_does_not_export_tf(self):
        with tempfile.TemporaryDirectory() as tmp:
            path, _ = self.center_config(Path(tmp), True)
            self.assertEqual(run(path), 2)
            output = Path(tmp) / "output"
            self.assertEqual(read_json(output / "result.json")["status"], "VALIDATION_FAILED")
            self.assertFalse((output / "publish_tf.sh").exists())
            self.assertFalse((output / "extrinsics.yaml").exists())

    def test_extract_only_accepts_one_scene_without_mount_prior(self):
        with tempfile.TemporaryDirectory() as tmp:
            path, _ = self.center_config(Path(tmp))
            cfg = read_json(path)
            cfg["scenes"] = cfg["scenes"][:1]
            cfg["calibration"]["initial_translation_m"] = None
            write_json(path, cfg)
            self.assertEqual(run(path, extract_only=True), 0)
            self.assertFalse((Path(tmp) / "output/result.json").exists())
            with self.assertRaisesRegex(ValueError, "exists"):
                run(path, extract_only=True)

    def test_validation_extraction_failure_is_not_silently_dropped(self):
        with tempfile.TemporaryDirectory() as tmp:
            path, _ = self.center_config(Path(tmp))
            cfg = read_json(path)
            cfg["scenes"][-1]["centers"] = "absent.json"
            write_json(path, cfg)
            with self.assertRaisesRegex(ValueError, "validation scene failed"):
                run(path)
            self.assertFalse((Path(tmp) / "output/result.json").exists())

    def test_config_detects_overlap_placeholders_and_no_validation(self):
        cfg = config()
        validate_config(cfg)
        cfg["scenes"][-1]["bag"] = cfg["scenes"][0]["bag"]
        cfg["scenes"][-1]["start_sec"] = 3
        with self.assertRaisesRegex(ValueError, "overlap"):
            validate_config(cfg)
        cfg = config()
        cfg["sensors"]["upper"]["topic"] = "/REPLACE_WITH_UPPER_RAW_TOPIC"
        with self.assertRaisesRegex(ValueError, "Replace"):
            validate_config(cfg)
        cfg = config()
        for scene in cfg["scenes"]:
            scene["role"] = "train"
        with self.assertRaisesRegex(ValueError, "validation"):
            validate_config(cfg)

    def test_driver_generator_has_separate_topics_and_zero_extrinsics(self):
        with tempfile.TemporaryDirectory() as tmp:
            directory = generate("192.168.1.5", "192.168.1.12", "192.168.1.13", tmp)
            data = read_json(directory / "dual_mid360s_driver.json")
            self.assertIn("Mid360s", data)
            self.assertEqual(len(data["lidar_configs"]), 2)
            self.assertTrue(all(not any(x["extrinsic_parameter"].values()) for x in data["lidar_configs"]))
            launch = (directory / "dual_mid360s_driver.launch.py").read_text()
            compile(launch, "generated_launch.py", "exec")
            self.assertIn('"multi_topic": 1', launch)
            self.assertIn('"xfer_format": 0', launch)
            with self.assertRaises(ValueError):
                generate("192.168.1.5", "192.168.1.5", "192.168.1.13", tmp)


if __name__ == "__main__":
    unittest.main()
