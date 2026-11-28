"""Offline calibration executable, also exposed by ros2 run."""

import argparse
from copy import deepcopy
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation
from .detection import detect
from .geometry import make_prior, points3, residual_report, solve, transform
from .io import read_bag, read_cloud, read_json, resolve, write_json, write_pcd


def validate_config(config, base=None, extraction_only=False):
    base = Path(base or ".").resolve()
    for key in ("board", "sensors", "detector", "calibration", "scenes"):
        if key not in config:
            raise ValueError(f"Missing configuration section: {key}")
    if not extraction_only:
        make_prior(config["calibration"])
    settings = config["calibration"]
    for key in ("max_rotation_from_prior_deg", "max_translation_from_prior_m", "scene_inlier_rmse_m",
                "matching_margin_m", "validation_rmse_limit_m", "validation_max_error_limit_m"):
        if not 0 < settings[key] < float("inf"):
            raise ValueError(f"calibration.{key} must be positive and finite")
    if settings["max_rotation_from_prior_deg"] >= 90:
        raise ValueError("Use a mount rotation prior tighter than 90 degrees to resolve hole symmetry")
    if settings["min_train_scenes"] < 3:
        raise ValueError("Use at least 3 training poses")
    for value in config["board"].values():
        if not 0 < value < float("inf"):
            raise ValueError("Board dimensions must be positive and finite, in metres")
    for role in ("lower", "upper"):
        sensor = config["sensors"][role]
        if not sensor["frame_id"] or not sensor["topic"].startswith("/"):
            raise ValueError(f"Set a frame_id and absolute topic for {role}")
        if "REPLACE_WITH" in sensor["topic"]:
            raise ValueError(f"Replace the example {role} topic with the actual raw PointCloud2 topic")
        bounds = np.asarray(sensor["roi_m"], dtype=float)
        if bounds.shape != (3, 2) or not np.isfinite(bounds).all() or np.any(bounds[:, 0] >= bounds[:, 1]):
            raise ValueError(f"Invalid ROI for {role}")
    if config["sensors"]["lower"]["frame_id"] == config["sensors"]["upper"]["frame_id"]:
        raise ValueError("Output frames must be different")
    if config["sensors"]["lower"]["topic"] == config["sensors"]["upper"]["topic"]:
        raise ValueError("Input topics must be different")
    names = [s["name"] for s in config["scenes"]]
    if len(names) != len(set(names)) or any(not n or Path(n).name != n or n in (".", "..") for n in names):
        raise ValueError("Scene names must be unique, nonempty directory basenames")
    roles = [s.get("role") for s in config["scenes"]]
    if any(role not in ("train", "validation") for role in roles):
        raise ValueError("Each scene must explicitly set role=train or role=validation")
    if not config["scenes"]:
        raise ValueError("Configure at least one scene")
    if not extraction_only and (roles.count("train") < settings["min_train_scenes"] or roles.count("validation") < 1):
        raise ValueError("Configure at least 3 training scenes AND 1 independent validation scene")
    inputs, bag_windows = [], []
    for scene in config["scenes"]:
        modes = [mode for mode in ("bag", "clouds", "centers") if mode in scene]
        if len(modes) != 1:
            raise ValueError(f"{scene['name']}: choose exactly one of bag/clouds/centers")
        # Prevent accidental reuse of the SAME acquisition as both training and validation.
        if "bag" in scene:
            bag_path = str(resolve(base, scene["bag"]).resolve())
            start, duration = float(scene.get("start_sec", 0)), float(scene.get("duration_sec", 3))
            if not np.isfinite([start, duration]).all() or start < 0 or duration <= 0:
                raise ValueError("Bag time windows must be finite: start>=0, duration>0")
            signature = ("bag", bag_path, start, duration)
            for previous_path, previous_start, previous_end in bag_windows:
                if previous_path == bag_path and max(start, previous_start) < min(start + duration, previous_end):
                    raise ValueError("Scene windows must not overlap in the same bag")
            bag_windows.append((bag_path, start, start + duration))
        else:
            mode = modes[0]
            if mode == "clouds":
                signature = (mode, *(str(resolve(base, scene[mode][r]).resolve()) for r in ("lower", "upper")))
            else:
                signature = (mode, str(resolve(base, scene[mode]).resolve()))
        if any(previous_signature == signature for _, previous_signature in inputs):
            raise ValueError("Each scene must use a separate acquisition")
        inputs.append((scene["role"], signature))
    if {x[1] for x in inputs if x[0] == "train"} & {x[1] for x in inputs if x[0] == "validation"}:
        raise ValueError("Training and validation must not reuse the same acquisition")


def load_scene(scene, config, base, output):
    observation = {"name": scene["name"], "role": scene["role"]}
    destination = output / "scenes" / scene["name"]
    destination.mkdir(parents=True, exist_ok=True)
    if "centers" in scene:
        record = read_json(resolve(base, scene["centers"]))
        for role in ("lower", "upper"):
            observation[role] = points3(record[role], 4)
            if len(observation[role]) != 4:
                raise ValueError("Center input must contain exactly 4 points per sensor")
        observation["input_kind"] = "centers"
        return observation
    sensors = deepcopy(config["sensors"])
    for role in ("lower", "upper"):
        if "roi_m" in scene:
            sensors[role]["roi_m"] = scene["roi_m"].get(role, sensors[role]["roi_m"])
    if "bag" in scene:
        clouds, acquisition = read_bag(resolve(base, scene["bag"]), sensors,
                                       scene.get("start_sec", 0), scene.get("duration_sec", 3),
                                       config.get("max_accumulated_points", 2000000),
                                       scene.get("storage_id", ""))
    else:
        clouds = {role: read_cloud(resolve(base, scene["clouds"][role])) for role in sensors}
        acquisition = {"source": "files"}
    stats = {}
    # Save cropped raw clouds even if circle extraction fails, for practical ROI tuning.
    for role in ("lower", "upper"):
        xyz = clouds[role]
        bounds = np.asarray(sensors[role]["roi_m"], dtype=float)
        if bounds.shape != (3, 2) or not np.isfinite(bounds).all() or np.any(bounds[:, 0] >= bounds[:, 1]):
            raise ValueError(f"Invalid ROI for {role} in {scene['name']}")
        finite = xyz[np.isfinite(xyz).all(axis=1)]
        cropped = finite[((finite >= bounds[:, 0]) & (finite <= bounds[:, 1])).all(axis=1)]
        write_pcd(destination / f"{role}_roi.pcd", cropped)
    for role in ("lower", "upper"):
        result = detect(clouds[role], sensors[role]["roi_m"], config["board"], config["detector"])
        observation[role] = result["centers"]
        observation[role + "_plane"] = result["plane"]
        stats[role] = result["stats"]
        for kind in ("centers", "plane", "edges"):
            write_pcd(destination / f"{role}_{kind}.pcd", result[kind])
    write_json(destination / "centers.json", {r: observation[r].tolist() for r in ("lower", "upper")})
    write_json(destination / "detection.json", {"detection": stats, "acquisition": acquisition})
    return observation


def run(config_path, output_override=None, extract_only=False):
    config_path = Path(config_path).resolve()
    config = read_json(config_path)
    validate_config(config, config_path.parent, extract_only)
    base = config_path.parent
    output = Path(output_override).resolve() if output_override else resolve(base, config["output_dir"]).resolve()
    # Also protect extraction-only runs from stale diagnostic files left by earlier successes.
    if output.exists() and any(output.iterdir()):
        raise ValueError(f"Nonempty output directory exists: {output}. Use a new output directory for each run.")
    output.mkdir(parents=True, exist_ok=True)
    write_json(output / "run_config.json", config)
    observations, failed = [], []
    for scene in config["scenes"]:
        try:
            observation = load_scene(scene, config, base, output)
            observations.append(observation)
            print(f"[OK] {scene['name']}: extracted four centers from both sensors", flush=True)
        except (ValueError, RuntimeError, OSError, KeyError) as exc:
            failed.append({"name": scene["name"], "role": scene["role"], "reason": str(exc)})
            print(f"[FAIL] {scene['name']}: {exc}", flush=True)
    write_json(output / "extraction_report.json", {"valid": [o["name"] for o in observations], "failed": failed})
    if extract_only:
        return 2 if failed else 0
    if any(item["role"] == "validation" for item in failed):
        raise ValueError("A validation scene failed extraction. Inspect extraction_report.json; "
                         "validation failures cannot be silently excluded.")
    train = [o for o in observations if o["role"] == "train"]
    validation = [o for o in observations if o["role"] == "validation"]
    if not validation:
        raise ValueError("Need at least one independent validation scene")
    matrix, active = solve(train, config["calibration"])
    training_report = residual_report([train[i] for i in active], matrix)
    validation_report = residual_report(validation, matrix)
    cfg = config["calibration"]
    passed = (validation_report["rmse_m"] <= cfg["validation_rmse_limit_m"] and
              validation_report["max_error_m"] <= cfg["validation_max_error_limit_m"] and
              all(s["matching_margin_m"] >= cfg["matching_margin_m"] for s in validation_report["scenes"]))
    lower = config["sensors"]["lower"]["frame_id"]
    upper = config["sensors"]["upper"]["frame_id"]
    quaternion = Rotation.from_matrix(matrix[:3, :3]).as_quat().tolist()
    result = {"status": "PASS" if passed else "VALIDATION_FAILED", "units": "metres",
              "convention": "p_lower = R_lower_upper @ p_upper + t_lower_upper",
              "parent_frame": lower, "child_frame": upper,
              "T_lower_upper": matrix.tolist(), "T_upper_lower": np.linalg.inv(matrix).tolist(),
              "translation_m": matrix[:3, 3].tolist(), "quaternion_xyzw": quaternion,
              "rpy_deg": Rotation.from_matrix(matrix[:3, :3]).as_euler("xyz", degrees=True).tolist(),
              "training": training_report, "validation": validation_report,
              "excluded_train_scenes": [o["name"] for i, o in enumerate(train) if i not in active],
              "failed_extractions": failed,
              "accuracy_note": "Residuals measure consistency, not independently measured ground-truth accuracy."}
    write_json(output / "result.json", result)
    for observation in validation:
        order = np.array(next(s["upper_indices_in_lower_order"] for s in validation_report["scenes"]
                              if s["name"] == observation["name"]))
        write_pcd(output / "scenes" / observation["name"] / "upper_centers_in_lower.pcd",
                  transform(observation["upper"][order], matrix))
        if "upper_plane" in observation:
            write_pcd(output / "scenes" / observation["name"] / "upper_plane_in_lower.pcd",
                      transform(observation["upper_plane"], matrix))
    if passed:
        # YAML is also JSON-compatible, but write familiar readable tf components.
        lines = [f"parent_frame: {json_quote(lower)}", f"child_frame: {json_quote(upper)}", "translation:"]
        lines += [f"  {axis}: {value:.12g}" for axis, value in zip("xyz", matrix[:3, 3])]
        lines += ["rotation_xyzw:"] + [f"  {axis}: {value:.12g}" for axis, value in zip("xyzw", quaternion)]
        (output / "extrinsics.yaml").write_text("\n".join(lines) + "\n", encoding="utf-8")
        import shlex
        arguments = ["ros2", "run", "tf2_ros", "static_transform_publisher"]
        for key, value in zip(("x", "y", "z", "qx", "qy", "qz", "qw"), [*matrix[:3, 3], *quaternion]):
            arguments += ["--" + key, f"{value:.12g}"]
        arguments += ["--frame-id", lower, "--child-frame-id", upper]
        (output / "publish_tf.sh").write_text("#!/usr/bin/env bash\nset -e\n" + shlex.join(arguments) + "\n", encoding="utf-8")
    print(f"[{result['status']}] validation RMSE={validation_report['rmse_m']:.6f} m; results: {output}")
    return 0 if passed else 2


def json_quote(value):
    import json
    return json.dumps(value, ensure_ascii=False)


def main(argv=None):
    parser = argparse.ArgumentParser(description="FAST-Calib dual MID-360S offline calibration (ROS2)")
    parser.add_argument("--config", required=True, help="JSON config; relative paths resolve against this file")
    parser.add_argument("--output", help="New output directory")
    parser.add_argument("--extract-only", action="store_true", help="Inspect hole detection before solving")
    args = parser.parse_args(argv)
    try:
        return run(args.config, args.output, args.extract_only)
    except (ValueError, RuntimeError, OSError, KeyError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
