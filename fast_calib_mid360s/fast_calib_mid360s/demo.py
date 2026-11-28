"""Synthetic board clouds with known six-DOF extrinsics; NOT real MID-360S data."""

import argparse
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from .geometry import transform
from .io import read_json, write_json


def board_cloud(rng, count=45000):
    xy = rng.uniform([-0.62, -0.48], [0.62, 0.48], size=(count, 2))
    centers = np.array([[-0.25, -0.20], [0.25, -0.20], [0.25, 0.20], [-0.25, 0.20]])
    mask = (np.linalg.norm(xy[:, None] - centers[None], axis=2) > 0.12).all(axis=1)
    xy = xy[mask]
    return np.column_stack((rng.normal(0, 0.0015, len(xy)), xy))


def generate(destination, template):
    destination = Path(destination).resolve()
    if destination.exists() and any(destination.iterdir()):
        raise ValueError("Demo destination must be empty to avoid overwriting data")
    destination.mkdir(parents=True, exist_ok=True)
    config = read_json(template)
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_euler("xyz", [0.8, -1.2, 0.6], degrees=True).as_matrix()
    matrix[:3, 3] = [0.008, -0.012, 0.30]
    rng = np.random.default_rng(13)
    poses = [([0, 0, 0], [2.5, 0, 0.25]), ([0, 0, 18], [2.8, -0.3, 0.35]),
             ([0, -18, -15], [2.8, 0.35, 0.2]), ([10, 12, 0], [2.6, 0.05, 0.50]),
             ([-8, -10, 10], [2.7, -0.10, 0.10])]
    config["scenes"] = []
    for i, (rpy, translation) in enumerate(poses):
        pose = np.eye(4)
        pose[:3, :3] = Rotation.from_euler("xyz", rpy, degrees=True).as_matrix()
        pose[:3, 3] = translation
        files = {}
        for role in ("lower", "upper"):
            cloud = transform(board_cloud(rng), pose)
            if role == "upper":
                cloud = transform(cloud, np.linalg.inv(matrix))
            files[role] = f"pose_{i}_{role}.npy"
            np.save(destination / files[role], cloud)
        config["scenes"].append({"name": f"pose_{i}", "role": "train" if i < 3 else "validation", "clouds": files})
    for role in ("lower", "upper"):
        config["sensors"][role]["roi_m"] = [[1, 4], [-1.5, 1.5], [-1, 1.5]]
        config["sensors"][role]["topic"] = f"/synthetic/{role}"
    config["calibration"]["initial_translation_m"] = [0, 0, 0.30]
    config["output_dir"] = "result"
    write_json(destination / "demo_config.json", config)
    write_json(destination / "synthetic_ground_truth.json", {"T_lower_upper": matrix.tolist(),
                                                             "synthetic_only": True})
    return destination / "demo_config.json"


def main(argv=None):
    parser = argparse.ArgumentParser(description="Generate synthetic full-pipeline test clouds")
    parser.add_argument("--output", required=True)
    parser.add_argument("--template", help="Path to config/dual_mid360s.json")
    args = parser.parse_args(argv)
    template = args.template
    if template is None:
        local = Path(__file__).resolve().parents[1] / "config" / "dual_mid360s.json"
        if local.exists():
            template = local
        else:
            from ament_index_python.packages import get_package_share_directory
            template = Path(get_package_share_directory("fast_calib_mid360s")) / "config/dual_mid360s.json"
    print(generate(args.output, template))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
