"""Generate figures and numerical summaries from controller logs and trial outcomes."""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml


def wrapped(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def error_statistics(error):
    return {"rmse": float(np.sqrt(np.mean(error**2))),
            "mean_abs": float(np.mean(np.abs(error))),
            "max_abs": float(np.max(np.abs(error)))}


def step_statistics(t, reference, actual, tolerance, angle=False):
    difference = wrapped if angle else lambda x: x
    boundaries = np.r_[0, np.flatnonzero(np.abs(difference(np.diff(reference))) > tolerance) + 1, len(t)]
    events = []
    for start, end in zip(boundaries[1:-1], boundaries[2:]):
        if end - start < 2:
            continue
        amplitude = float(difference(reference[start] - reference[start - 1]))
        residual = difference(actual[start:end] - reference[start])
        band = max(tolerance, 0.02 * abs(amplitude))
        outside = np.flatnonzero(np.abs(residual) > band)
        settled_at = outside[-1] + 1 if outside.size else 0
        # Require at least two seconds observed within the band.
        settling = None
        if settled_at < len(residual) and t[end - 1] - t[start + settled_at] >= 2:
            settling = float(t[start + settled_at] - t[start])
        overshoot = max(0.0, float(np.max(np.sign(amplitude) * residual))) / abs(amplitude) * 100
        events.append({"start_s": float(t[start]),
                       "amplitude": float(np.rad2deg(amplitude)) if angle else amplitude,
                       "settling_s": settling, "overshoot_pct": overshoot})
    return events


def track_error(trajectory, plan):
    distances = []
    for start, end in zip(plan[:-1], plan[1:]):
        leg = end - start
        length_squared = np.dot(leg, leg)
        if length_squared < 1e-10:
            continue
        along = np.clip((trajectory - start) @ leg / length_squared, 0.0, 1.0)
        distances.append(np.linalg.norm(trajectory - start - along[:, None] * leg, axis=1))
    return np.min(distances, axis=0) if distances else None


def turning_radius(data, t):
    # Sample at ~0.5 s intervals to reduce curvature noise during local turns.
    indices = np.unique(np.searchsorted(t, np.arange(0.0, t[-1], 0.5)))
    indices = indices[indices < len(t)]
    if len(indices) < 3:
        return {"median_m": None, "samples": 0}
    xy = np.c_[data["x"], data["y"]][indices]
    a, b = np.diff(xy, axis=0)[:-1], np.diff(xy, axis=0)[1:]
    cross = np.abs(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0])
    legs = np.linalg.norm(a, axis=1) * np.linalg.norm(b, axis=1)
    mask = (legs > 0.04) & (cross > 0.10 * legs)
    radii = legs[mask] * np.linalg.norm((a + b)[mask], axis=1) / (2.0 * cross[mask])
    return {"median_m": float(np.median(radii)) if radii.size else None, "samples": int(radii.size)}


def analyze(path, output, waypoints, label, use_steps):
    data = np.genfromtxt(path, delimiter=",", names=True)
    if data.ndim != 1 or len(data) < 3 or np.any(np.diff(data["t"]) <= 0):
        raise ValueError(f"{path} must have at least three samples and strictly increasing time")
    t = data["t"] - data["t"][0]
    fig, axes = plt.subplots(3, 2, figsize=(11, 9), sharex=True, layout="constrained")
    result = {}
    angle_band = np.deg2rad(2.0)
    for ax, key, unit, angle, step_band in zip(
        axes.flat, ("heading", "depth", "pitch", "roll", "speed"),
        ("deg", "m", "deg", "deg", "m/s"), (True, False, True, True, False),
        (angle_band, 0.05, angle_band, angle_band, 0.05),
    ):
        reference, actual = data[f"{key}_ref"], data[key]
        scale = 180.0 / np.pi if angle else 1.0
        error = wrapped(actual - reference) if angle else actual - reference
        result[key] = {"units": unit, **error_statistics(scale * error)}
        if use_steps and key in ("heading", "depth", "speed"):
            result[key]["steps"] = step_statistics(t, reference, actual, step_band, angle)
        shown_ref = np.unwrap(reference) if angle else reference
        shown_actual = shown_ref + error
        ax.plot(t, shown_ref * scale, "--", lw=1.1, label="Desired")
        ax.plot(t, shown_actual * scale, lw=1.4, label="Actual")
        ax.set(ylabel=f"{key.title()} ({unit})", xlabel="Elapsed simulation time (s)")
        ax.grid(alpha=0.25)
    axes.flat[0].legend()
    axes.flat[-1].plot(t, data["thrust"])
    axes.flat[-1].set(xlabel="Elapsed simulation time (s)", ylabel="Thrust command (N)")
    axes.flat[-1].grid(alpha=0.25)
    fig.suptitle(f"Model 1 V3 tracking | {label}")
    fig.savefig(output / f"{label}_states.png", dpi=160)
    plt.close(fig)

    xyz = np.c_[data["x"], data["y"], data["z"]]
    fig, ax = plt.subplots(figsize=(8, 7), subplot_kw={"projection": "3d"}, layout="constrained")
    ax.plot(*xyz.T, lw=1.6, label="Actual")
    if waypoints is not None:
        plan = np.vstack((xyz[0], waypoints))
        ax.plot(*plan.T, "o--", label="Planned")
        distances = track_error(xyz, plan)
        if distances is not None:
            result["path_tracking_m"] = error_statistics(distances)
        result["waypoint_closest_approach_m"] = [float(np.min(np.linalg.norm(xyz - waypoint, axis=1)))
                                                for waypoint in waypoints]
    ax.set(xlabel="X (m)", ylabel="Y (m)", zlabel="Z (m)", title=f"Model 1 V3 trajectory | {label}")
    ax.legend()
    fig.savefig(output / f"{label}_trajectory.png", dpi=160)
    plt.close(fig)
    result["turn_radius"] = turning_radius(data, t)
    result["duration_s"] = float(t[-1])
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path, nargs="+")
    parser.add_argument("--output", type=Path, default=Path("evaluation"))
    parser.add_argument("--mission", type=Path, help="Mission YAML used for all supplied logs.")
    parser.add_argument("--step-trial", action="store_true", help="Measure settling and overshoot on fixed steps.")
    parser.add_argument("--outcomes", nargs="+", choices=("complete", "failed", "blocked", "timeout"),
                        help="Observed outcome for each supplied mission log in order.")
    args = parser.parse_args()
    if args.outcomes and len(args.outcomes) != len(args.logs):
        parser.error("Supply exactly one outcome per log.")
    labels = [path.stem for path in args.logs]
    if len(set(labels)) != len(labels):
        parser.error("Use distinct basenames for log files.")
    mission = None
    if args.mission:
        mission = np.asarray(yaml.safe_load(args.mission.read_text(encoding="utf-8"))["waypoints"], dtype=float)
    args.output.mkdir(parents=True, exist_ok=True)
    results = {label: analyze(path, args.output, mission, label, args.step_trial)
               for path, label in zip(args.logs, labels)}
    if args.outcomes:
        for label, outcome in zip(labels, args.outcomes):
            results[label]["mission_outcome"] = outcome
    summary = {"runs": results}
    if len(results) > 1:
        baseline = results[labels[0]]
        summary["rmse_change_from_first_run"] = {
            label: {key: results[label][key]["rmse"] - baseline[key]["rmse"]
                    for key in ("heading", "depth", "pitch", "roll", "speed")}
            for label in labels[1:]
        }
    if args.outcomes:
        summary["mission_completion_rate"] = args.outcomes.count("complete") / len(args.outcomes)
    (args.output / "metrics.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
