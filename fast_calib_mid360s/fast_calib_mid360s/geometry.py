"""Rigid transforms. Every returned T maps upper coordinates into lower coordinates."""

from itertools import permutations
import numpy as np
from scipy.spatial.transform import Rotation


PERMUTATIONS = tuple(permutations(range(4)))


def points3(value, minimum=3):
    p = np.asarray(value, dtype=float)
    if p.ndim != 2 or p.shape[1] != 3 or len(p) < minimum or not np.isfinite(p).all():
        raise ValueError(f"Expected at least {minimum} finite XYZ points, got shape {p.shape}")
    return p


def transform(points, matrix):
    return np.asarray(points) @ matrix[:3, :3].T + matrix[:3, 3]


def rigid_fit(source, target):
    source, target = points3(source), points3(target)
    if source.shape != target.shape:
        raise ValueError("Source and target shapes differ")
    a, b = source.mean(axis=0), target.mean(axis=0)
    if min(np.linalg.matrix_rank(source - a), np.linalg.matrix_rank(target - b)) < 2:
        raise ValueError("Collinear centers cannot determine a rigid transform")
    u, _, vt = np.linalg.svd((source - a).T @ (target - b))
    correction = np.eye(3)
    correction[2, 2] = np.linalg.det(vt.T @ u.T)
    rotation = vt.T @ correction @ u.T
    out = np.eye(4)
    out[:3, :3] = rotation
    out[:3, 3] = b - rotation @ a
    return out


def rotation_distance_deg(a, b):
    return float(np.degrees(Rotation.from_matrix(a @ b.T).magnitude()))


def make_prior(settings):
    translation = settings.get("initial_translation_m")
    if translation is None:
        raise ValueError("Set calibration.initial_translation_m to the measured approximate "
                         "upper-to-lower translation, e.g. [0, 0, measured_height_in_metres].")
    translation = np.asarray(translation, dtype=float)
    rpy = np.asarray(settings.get("initial_rpy_deg", [0, 0, 0]), dtype=float)
    if translation.shape != (3,) or rpy.shape != (3,) or not np.isfinite([translation, rpy]).all():
        raise ValueError("Initial translation and roll/pitch/yaw must be finite 3-vectors")
    prior = np.eye(4)
    prior[:3, :3] = Rotation.from_euler("xyz", rpy, degrees=True).as_matrix()
    prior[:3, 3] = translation
    return prior


def within_prior(matrix, prior, settings):
    return (rotation_distance_deg(matrix[:3, :3], prior[:3, :3]) <=
            settings["max_rotation_from_prior_deg"] and
            np.linalg.norm(matrix[:3, 3] - prior[:3, 3]) <=
            settings["max_translation_from_prior_m"])


def match_centers(lower, upper, matrix):
    lower, upper = points3(lower, 4), points3(upper, 4)
    if len(lower) != 4 or len(upper) != 4:
        raise ValueError("Each observation must contain exactly four centers")
    moved = transform(upper, matrix)
    scores = [(float(np.mean(np.sum((moved[list(p)] - lower) ** 2, axis=1))), p)
              for p in PERMUTATIONS]
    scores.sort(key=lambda item: item[0])
    return np.array(scores[0][1]), float(np.sqrt(scores[0][0])), float(np.sqrt(scores[1][0]))


def solve(observations, settings):
    """Multi-start discrete matching + joint SVD, with whole-scene outlier rejection.

    A tight, measured mount prior resolves the rectangle's 180-degree ambiguity.
    The prior is a candidate gate; it is NOT imposed on the final six-DOF fit.
    """
    minimum = settings["min_train_scenes"]
    if len(observations) < minimum:
        raise ValueError(f"Need at least {minimum} valid training scenes")
    prior = make_prior(settings)
    seeds = [prior]
    for obs in observations:
        for order in PERMUTATIONS:
            candidate = rigid_fit(obs["upper"][list(order)], obs["lower"])
            if within_prior(candidate, prior, settings):
                seeds.append(candidate)
    best = None
    threshold = settings["scene_inlier_rmse_m"]
    for seed in seeds:
        matrix = seed.copy()
        for _ in range(15):
            matches = [match_centers(o["lower"], o["upper"], matrix) for o in observations]
            active = [i for i, m in enumerate(matches) if m[1] <= threshold]
            if len(active) < minimum:
                break
            source = np.concatenate([observations[i]["upper"][matches[i][0]] for i in active])
            target = np.concatenate([observations[i]["lower"] for i in active])
            updated = rigid_fit(source, target)
            if not within_prior(updated, prior, settings):
                break
            delta = np.linalg.norm(updated - matrix)
            matrix = updated
            if delta < 1e-10:
                break
        matches = [match_centers(o["lower"], o["upper"], matrix) for o in observations]
        active = [i for i, m in enumerate(matches) if m[1] <= threshold]
        if len(active) < minimum or not within_prior(matrix, prior, settings):
            continue
        score = (-len(active), sum(matches[i][1] ** 2 for i in active))
        if best is None or score < best[0]:
            best = (score, matrix, active, matches)
    if best is None:
        raise ValueError("No consistent transform. Check height/rotation prior, circle extraction, "
                         "ROI and that the mount did not move between training scenes.")
    _, matrix, active, matches = best
    ambiguous = [observations[i]["name"] for i in active
                 if matches[i][2] - matches[i][1] < settings["matching_margin_m"]]
    if ambiguous:
        raise ValueError(f"Ambiguous hole correspondences in {ambiguous}; inspect centers and prior")
    return matrix, active


def residual_report(observations, matrix):
    report, errors = [], []
    for obs in observations:
        order, rmse, second = match_centers(obs["lower"], obs["upper"], matrix)
        distance = np.linalg.norm(transform(obs["upper"][order], matrix) - obs["lower"], axis=1)
        errors.extend(distance.tolist())
        report.append({"name": obs["name"], "upper_indices_in_lower_order": order.tolist(),
                       "rmse_m": rmse, "max_error_m": float(distance.max()),
                       "matching_margin_m": second - rmse})
    return {"scenes": report, "rmse_m": float(np.sqrt(np.mean(np.square(errors)))) if errors else None,
            "max_error_m": float(max(errors)) if errors else None}
