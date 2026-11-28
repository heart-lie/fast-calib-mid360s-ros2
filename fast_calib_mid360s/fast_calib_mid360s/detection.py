"""NumPy/SciPy port of src/lidar_detect.hpp::detect_solid_lidar.

Origin: hku-mars/FAST-Calib, Chunran Zheng, GPL-2.0.
Modified 2026-11-03: camera/ROS-independent detection, robust plane basis,
radius/coverage/rectangle checks, explicit failures instead of partial centers.
"""

from itertools import combinations
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from .geometry import PERMUTATIONS, points3


def voxel_downsample(points, size):
    if size <= 0:
        raise ValueError("voxel_size_m must be positive")
    keys = np.floor(points / size).astype(np.int64)
    _, inverse, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    sums = np.zeros((len(counts), 3))
    np.add.at(sums, inverse, points)
    return sums / counts[:, None]


def fit_plane(points, cfg, rng):
    best = np.zeros(len(points), dtype=bool)
    # Score hypotheses on a bounded deterministic sample, refine on ALL points.
    sample = points[rng.choice(len(points), min(5000, len(points)), replace=False)]
    best_count, best_normal, best_origin = 0, None, None
    for _ in range(cfg["plane_iterations"]):
        a, b, c = sample[rng.choice(len(sample), 3, replace=False)]
        n = np.cross(b - a, c - a)
        norm = np.linalg.norm(n)
        if norm < 1e-10:
            continue
        n /= norm
        count = np.count_nonzero(np.abs((sample - a) @ n) < cfg["plane_threshold_m"])
        if count > best_count:
            best_count, best_normal, best_origin = count, n, a
    if best_normal is None:
        raise ValueError("Cannot fit a board plane")
    best = np.abs((points - best_origin) @ best_normal) < cfg["plane_threshold_m"]
    for _ in range(2):
        if best.sum() < cfg["min_plane_points"]:
            raise ValueError("Too few board-plane points; tighten ROI or accumulate more static data")
        origin = points[best].mean(axis=0)
        _, _, vt = np.linalg.svd(points[best] - origin, full_matrices=False)
        normal = vt[-1]
        best = np.abs((points - origin) @ normal) < cfg["plane_threshold_m"]
    if best.sum() < cfg["min_plane_points"]:
        raise ValueError("Plane refinement left too few points")
    # Refit the final inliers so origin, basis and selected plane are consistent.
    origin = points[best].mean(axis=0)
    _, _, vt = np.linalg.svd(points[best] - origin, full_matrices=False)
    normal = vt[-1]
    if normal @ origin > 0:
        normal = -normal  # point toward the observing sensor, used for diagnostics
    axis = np.eye(3)[np.argmin(np.abs(normal))]
    x = np.cross(normal, axis)
    x /= np.linalg.norm(x)
    y = np.cross(normal, x)
    return points[best], origin, np.column_stack((x, y)), normal


def boundary_points(xy, cfg):
    tree = cKDTree(xy)
    neighbours = tree.query_ball_point(xy, cfg["boundary_radius_m"])
    keep = []
    for i, indices in enumerate(neighbours):
        indices = [j for j in indices if j != i]
        if len(indices) < cfg["boundary_min_neighbors"]:
            continue
        delta = xy[indices] - xy[i]
        angles = np.sort(np.arctan2(delta[:, 1], delta[:, 0]))
        gap = np.max(np.diff(np.r_[angles, angles[0] + 2 * np.pi]))
        if gap > np.radians(cfg["boundary_gap_deg"]):
            keep.append(i)
    return xy[keep]


def clusters(xy, tolerance):
    if not len(xy):
        return []
    tree = cKDTree(xy)
    visited, output = np.zeros(len(xy), dtype=bool), []
    for start in range(len(xy)):
        if visited[start]:
            continue
        visited[start] = True
        pending, group = [start], []
        while pending:
            current = pending.pop()
            group.append(current)
            for j in tree.query_ball_point(xy[current], tolerance):
                if not visited[j]:
                    visited[j] = True
                    pending.append(j)
        output.append(xy[group])
    return output


def circle_fit(xy, radius, cfg, rng):
    """Constrained RANSAC + geometric fit; do not accept small arcs as full holes."""
    best = np.zeros(len(xy), dtype=bool)
    for _ in range(cfg["circle_iterations"]):
        p = xy[rng.choice(len(xy), 3, replace=False)]
        a = 2 * (p[1:] - p[0])
        if abs(np.linalg.det(a)) < 1e-9:
            continue
        center = np.linalg.solve(a, (p[1:] ** 2).sum(axis=1) - (p[0] ** 2).sum())
        fitted_radius = np.linalg.norm(p[0] - center)
        if abs(fitted_radius - radius) > cfg["radius_tolerance_m"]:
            continue
        inliers = np.abs(np.linalg.norm(xy - center, axis=1) - fitted_radius) < cfg["circle_threshold_m"]
        if inliers.sum() > best.sum():
            best, initial = inliers, np.r_[center, fitted_radius]
    if best.sum() < cfg["min_circle_points"] or best.mean() < cfg["min_circle_inlier_ratio"]:
        return None
    fit = least_squares(lambda v: np.linalg.norm(xy[best] - v[:2], axis=1) - v[2], initial,
                        loss="soft_l1", f_scale=cfg["circle_threshold_m"])
    center, fitted_radius = fit.x[:2], fit.x[2]
    error = np.abs(np.linalg.norm(xy - center, axis=1) - fitted_radius)
    inliers = error < cfg["circle_threshold_m"]
    if inliers.sum() < cfg["min_circle_points"] or inliers.mean() < cfg["min_circle_inlier_ratio"]:
        return None
    angles = np.sort(np.arctan2(*(xy[inliers] - center)[:, ::-1].T))
    coverage = 360 - np.degrees(np.diff(np.r_[angles, angles[0] + 2 * np.pi]).max())
    rmse = float(np.sqrt(np.mean(error[inliers] ** 2)))
    if (abs(fitted_radius - radius) > cfg["radius_tolerance_m"] or
            rmse > cfg["max_circle_rmse_m"] or coverage < cfg["min_circle_coverage_deg"]):
        return None
    return {"center": center, "radius_m": float(fitted_radius), "rmse_m": rmse,
            "coverage_deg": float(coverage), "inliers": int(inliers.sum())}


def rectangle_error(centers, width, height):
    nominal = np.array([[-width / 2, -height / 2], [width / 2, -height / 2],
                        [width / 2, height / 2], [-width / 2, height / 2]])
    expected = np.linalg.norm(nominal[:, None] - nominal[None], axis=2)
    actual = np.linalg.norm(centers[:, None] - centers[None], axis=2)
    return min(float(np.max(np.abs(actual[np.ix_(p, p)] - expected))) for p in PERMUTATIONS)


def detect(points, roi, board, cfg):
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError("Point cloud must be an Nx3 XYZ array")
    points = points[np.isfinite(points).all(axis=1)]
    roi = np.asarray(roi, dtype=float)
    if roi.shape != (3, 2) or not np.isfinite(roi).all() or np.any(roi[:, 0] >= roi[:, 1]):
        raise ValueError("ROI must be [[xmin,xmax],[ymin,ymax],[zmin,zmax]] in sensor coordinates")
    cropped = points[((points >= roi[:, 0]) & (points <= roi[:, 1])).all(axis=1)]
    if len(cropped) < cfg["min_plane_points"]:
        raise ValueError(f"Only {len(cropped)} points inside ROI; check bounds in this sensor frame")
    filtered = voxel_downsample(cropped, cfg["voxel_size_m"])
    points3(filtered, cfg["min_plane_points"])
    rng = np.random.default_rng(cfg["random_seed"])
    plane, origin, basis, normal = fit_plane(filtered, cfg, rng)
    xy = (plane - origin) @ basis
    edge = boundary_points(xy, cfg)
    candidates = []
    for cluster in clusters(edge, cfg["cluster_tolerance_m"]):
        if not cfg["min_circle_points"] <= len(cluster) <= cfg["max_cluster_points"]:
            continue
        fit = circle_fit(cluster, board["circle_radius_m"], cfg, rng)
        if fit is not None:
            candidates.append(fit)
    if len(candidates) < 4:
        raise ValueError(f"Found {len(candidates)} valid holes; need 4. "
                         f"plane={len(plane)}, edge={len(edge)}. Inspect ROI, density and hole edges.")
    if len(candidates) > 12:
        raise ValueError("Too many hole candidates; tighten the board ROI")
    groups = []
    for indices in combinations(range(len(candidates)), 4):
        centers = np.array([candidates[i]["center"] for i in indices])
        error = rectangle_error(centers, board["width_m"], board["height_m"])
        if error <= cfg["geometry_tolerance_m"]:
            groups.append((error, indices))
    if len(groups) != 1:
        raise ValueError(f"Expected one unambiguous four-hole rectangle, found {len(groups)}")
    error, indices = groups[0]
    selected = [candidates[i] for i in indices]
    centers = np.array([item["center"] for item in selected]) @ basis.T + origin
    stats = {"input_points": len(points), "roi_points": len(cropped), "plane_points": len(plane),
             "edge_points": len(edge), "normal": normal.tolist(), "geometry_error_m": error,
             "circles": [{k: v for k, v in item.items() if k != "center"} for item in selected]}
    return {"centers": centers, "plane": plane, "edges": edge @ basis.T + origin, "stats": stats}
