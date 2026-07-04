#!/usr/bin/env python3
import argparse
import os
import sys
import tempfile

import yaml


PACKAGE_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_ACTIVE = os.path.join(PACKAGE_ROOT, "config", "active_mission.yaml")
DEFAULT_OUTPUT = os.path.join(PACKAGE_ROOT, "config", "generated", "active_planner_waypoints.yaml")


def atomic_write_yaml(path, data):
    directory = os.path.dirname(os.path.abspath(path))
    os.makedirs(directory, exist_ok=True)
    fd, tmp_path = tempfile.mkstemp(prefix=".active_planner_waypoints.", suffix=".yaml", dir=directory)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False, default_flow_style=False)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp_path, path)
        os.chmod(path, 0o644)
    except Exception:
        try:
            os.unlink(tmp_path)
        except OSError:
            pass
        raise


def export_active_mission_to_planner(active_path=DEFAULT_ACTIVE, output_path=DEFAULT_OUTPUT, dry_run=False):
    with open(active_path, "r", encoding="utf-8") as f:
        active = yaml.safe_load(f) or {}
    shelves = active.get("shelves", [])
    if not shelves:
        raise ValueError("active_mission.yaml has no shelves.")
    if len(shelves) > 50:
        raise ValueError("EGO mode4 supports at most 50 waypoints, got %d." % len(shelves))

    ordered = sorted(shelves, key=lambda item: int(item.get("order", 0)))
    points = []
    for item in ordered:
        pos = item.get("position", {}) or {}
        points.append([
            float(pos.get("x", 0.0)),
            float(pos.get("y", 0.0)),
            float(pos.get("z", 0.0)),
            float(item.get("yaw_rad", 0.0)),
            float(item.get("dwell_time_s", 0.0)),
        ])

    planner_data = {
        "mode": 4,
        "source": {
            "task_id": active.get("task_id", ""),
            "drone_code": active.get("drone_code", ""),
            "coordinate_frame": active.get("coordinate_frame", ""),
        },
        "points": points,
    }

    print("Export planner waypoints from task: %s" % active.get("task_id", ""))
    for idx, point in enumerate(points, 1):
        print("%02d x=%.3f y=%.3f z=%.3f yaw=%.3f time=%.1f" % (idx, point[0], point[1], point[2], point[3], point[4]))

    if dry_run:
        print("Dry-run only. Planner waypoint file was not written.")
    else:
        atomic_write_yaml(output_path, planner_data)
        print("Saved planner waypoint file: %s" % output_path)
    return planner_data


def main():
    parser = argparse.ArgumentParser(description="Export active_mission.yaml to EGO mode4 waypoint YAML.")
    parser.add_argument("--active-file", default=DEFAULT_ACTIVE)
    parser.add_argument("--output-file", default=DEFAULT_OUTPUT)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()
    try:
        export_active_mission_to_planner(args.active_file, args.output_file, args.dry_run)
    except Exception as exc:
        print("Export failed: %s" % exc, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
