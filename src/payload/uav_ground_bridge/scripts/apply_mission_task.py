#!/usr/bin/env python3
import argparse
import json
import os
import sys
import tempfile
import time

import yaml


PACKAGE_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_SHELVES = os.path.join(PACKAGE_ROOT, "config", "shelves.yaml")
DEFAULT_ACTIVE = os.path.join(PACKAGE_ROOT, "config", "active_mission.yaml")
RUNNING_STATES = {"running", "executing", "in_progress"}


class MissionError(Exception):
    pass


def atomic_write_yaml(path, data):
    directory = os.path.dirname(os.path.abspath(path))
    os.makedirs(directory, exist_ok=True)
    fd, tmp_path = tempfile.mkstemp(prefix=".active_mission.", suffix=".yaml", dir=directory)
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


def load_yaml(path):
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def validate_task(task_data):
    task_id = str(task_data.get("task_id", "")).strip()
    drone_code = str(task_data.get("drone_code", "")).strip()
    shelf_ids = task_data.get("shelf_ids")
    if not task_id:
        raise MissionError("task_id is required.")
    if not drone_code:
        raise MissionError("drone_code is required.")
    if not isinstance(shelf_ids, list) or not shelf_ids:
        raise MissionError("shelf_ids must be a non-empty list.")
    normalized = [str(s).strip() for s in shelf_ids]
    if any(not s for s in normalized):
        raise MissionError("shelf_ids contains an empty shelf_id.")
    duplicates = sorted({s for s in normalized if normalized.count(s) > 1})
    if duplicates:
        raise MissionError("Duplicate shelf_id in task: %s" % ", ".join(duplicates))
    return task_id, drone_code, normalized


def active_mission_is_running(active_path):
    if not os.path.exists(active_path):
        return False
    try:
        active = load_yaml(active_path)
    except Exception:
        return False
    return str(active.get("status", "")).strip().lower() in RUNNING_STATES


def apply_mission_task(task_data, shelves_path=DEFAULT_SHELVES, active_path=DEFAULT_ACTIVE, dry_run=False, force_replace=False):
    task_id, drone_code, requested_ids = validate_task(task_data)
    shelves_data = load_yaml(shelves_path)
    coordinate_frame = str(shelves_data.get("coordinate_frame", "")).strip()
    if not coordinate_frame:
        raise MissionError("shelves.yaml coordinate_frame is required.")

    shelves = shelves_data.get("shelves", [])
    if not isinstance(shelves, list):
        raise MissionError("shelves.yaml shelves must be a list.")
    shelf_by_id = {str(s.get("shelf_id", "")).strip(): s for s in shelves}
    missing = [sid for sid in requested_ids if sid not in shelf_by_id]
    if missing:
        raise MissionError("Shelf id not found: %s" % ", ".join(missing))

    if active_mission_is_running(active_path) and not force_replace:
        raise MissionError("active_mission.yaml is marked running/executing. Refuse to overwrite without force_replace.")

    selected = []
    for order, shelf_id in enumerate(requested_ids, 1):
        shelf = shelf_by_id[shelf_id]
        pos = shelf.get("position", {}) or {}
        selected.append({
            "order": order,
            "shelf_id": shelf_id,
            "shelf_name": shelf.get("shelf_name", shelf_id),
            "position": {
                "x": float(pos.get("x", 0.0)),
                "y": float(pos.get("y", 0.0)),
                "z": float(pos.get("z", 0.0)),
            },
            "yaw_rad": float(shelf.get("yaw_rad", 0.0)),
            "arrival_radius_m": float(shelf.get("arrival_radius_m", 0.30)),
            "dwell_time_s": float(shelf.get("dwell_time_s", 5.0)),
        })

    active = {
        "task_id": task_id,
        "drone_code": drone_code,
        "status": "prepared",
        "coordinate_frame": coordinate_frame,
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "shelves": selected,
    }

    print("Loaded shelf library count: %d" % len(shelves))
    print("Selected shelves: %s" % ", ".join(requested_ids))
    for item in selected:
        pos = item["position"]
        print("%02d %s %s x=%.3f y=%.3f z=%.3f yaw=%.3f dwell=%.1f" % (
            item["order"], item["shelf_id"], item["shelf_name"],
            pos["x"], pos["y"], pos["z"], item["yaw_rad"], item["dwell_time_s"]))

    if dry_run:
        print("Dry-run only. active_mission.yaml was not written.")
    else:
        atomic_write_yaml(active_path, active)
        print("Saved active mission: %s" % active_path)
    return active


def main():
    parser = argparse.ArgumentParser(description="Apply a local shelf inspection task to active_mission.yaml.")
    parser.add_argument("--task-file", required=True, help="JSON task file from ground station or local test.")
    parser.add_argument("--shelves-file", default=DEFAULT_SHELVES)
    parser.add_argument("--active-file", default=DEFAULT_ACTIVE)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--force-replace", action="store_true")
    args = parser.parse_args()

    try:
        with open(args.task_file, "r", encoding="utf-8") as f:
            task_data = json.load(f)
        apply_mission_task(
            task_data,
            shelves_path=args.shelves_file,
            active_path=args.active_file,
            dry_run=args.dry_run,
            force_replace=args.force_replace,
        )
    except Exception as exc:
        print("Mission task failed: %s" % exc, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
