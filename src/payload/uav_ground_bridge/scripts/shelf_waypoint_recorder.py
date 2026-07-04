#!/usr/bin/env python3
import math
import os
import statistics
import sys
import tempfile
import threading
import time

import rospy
import yaml
from nav_msgs.msg import Odometry


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def circular_mean(values):
    if not values:
        return 0.0
    s = sum(math.sin(v) for v in values)
    c = sum(math.cos(v) for v in values)
    return math.atan2(s, c)


def atomic_write_yaml(path, data):
    directory = os.path.dirname(os.path.abspath(path))
    os.makedirs(directory, exist_ok=True)
    fd, tmp_path = tempfile.mkstemp(prefix=".shelves.", suffix=".yaml", dir=directory)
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


class ShelfWaypointRecorder:
    def __init__(self):
        package_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        self.shelves_file = rospy.get_param("~shelves_file", os.path.join(package_root, "config", "shelves.yaml"))
        self.odom_topic = rospy.get_param("~odom_topic", "/Odom_high_freq")
        self.min_samples = int(rospy.get_param("~min_samples", 40))
        self.sample_seconds = float(rospy.get_param("~sample_seconds", 1.0))
        self.max_position_std_m = float(rospy.get_param("~max_position_std_m", 0.05))

        self.lock = threading.Lock()
        self.latest = None
        self.samples = []
        self.data = self.load_shelves()
        self.sub = rospy.Subscriber(self.odom_topic, Odometry, self.odom_cb, queue_size=100)

    def load_shelves(self):
        if os.path.exists(self.shelves_file):
            with open(self.shelves_file, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
        else:
            data = {}
        data.setdefault("version", 1)
        data.setdefault("coordinate_frame", "")
        data.setdefault("shelves", [])
        return data

    def odom_cb(self, msg):
        stamp = msg.header.stamp.to_sec() if msg.header.stamp else time.time()
        item = {
            "frame_id": msg.header.frame_id or "",
            "stamp": stamp,
            "received_at": time.time(),
            "x": float(msg.pose.pose.position.x),
            "y": float(msg.pose.pose.position.y),
            "z": float(msg.pose.pose.position.z),
            "yaw": yaw_from_quaternion(msg.pose.pose.orientation),
        }
        with self.lock:
            self.latest = item
            self.samples.append(item)
            cutoff = time.time() - 5.0
            self.samples = [s for s in self.samples if s["received_at"] >= cutoff]

    def snapshot(self):
        with self.lock:
            return dict(self.latest) if self.latest else None

    def show(self):
        cur = self.snapshot()
        if not cur:
            print("No odometry received yet from %s." % self.odom_topic)
            return
        age = time.time() - cur["received_at"]
        print("frame_id: %s" % cur["frame_id"])
        print("position: x=%.3f y=%.3f z=%.3f" % (cur["x"], cur["y"], cur["z"]))
        print("yaw_rad: %.3f" % cur["yaw"])
        print("last_update_age_s: %.2f" % age)

    def shelf_ids(self):
        return {str(item.get("shelf_id", "")) for item in self.data.get("shelves", [])}

    def list_shelves(self):
        shelves = self.data.get("shelves", [])
        if not shelves:
            print("No shelves recorded.")
            return
        for idx, item in enumerate(shelves, 1):
            pos = item.get("position", {})
            print("%02d %-12s %-20s x=%.3f y=%.3f z=%.3f yaw=%.3f radius=%.2f dwell=%.1f" % (
                idx,
                item.get("shelf_id", ""),
                item.get("shelf_name", ""),
                float(pos.get("x", 0.0)),
                float(pos.get("y", 0.0)),
                float(pos.get("z", 0.0)),
                float(item.get("yaw_rad", 0.0)),
                float(item.get("arrival_radius_m", 0.30)),
                float(item.get("dwell_time_s", 5.0)),
            ))

    def collect_stable_sample(self):
        start = time.time()
        collected = []
        while not rospy.is_shutdown():
            with self.lock:
                if self.latest:
                    collected.append(dict(self.latest))
            if len(collected) >= self.min_samples and time.time() - start >= self.sample_seconds:
                break
            if time.time() - start > max(self.sample_seconds + 3.0, 5.0):
                break
            time.sleep(0.025)

        unique = []
        seen = set()
        for item in collected:
            key = item["received_at"]
            if key not in seen:
                seen.add(key)
                unique.append(item)

        if len(unique) < self.min_samples:
            raise RuntimeError("Only collected %d odometry frames, need at least %d." % (len(unique), self.min_samples))

        xs = [s["x"] for s in unique]
        ys = [s["y"] for s in unique]
        zs = [s["z"] for s in unique]
        yaws = [s["yaw"] for s in unique]
        std_x = statistics.pstdev(xs)
        std_y = statistics.pstdev(ys)
        std_z = statistics.pstdev(zs)
        pos_std = math.sqrt(std_x * std_x + std_y * std_y + std_z * std_z)
        if pos_std > self.max_position_std_m:
            raise RuntimeError("Position is not stable: std=%.3f m > %.3f m. Shelf was not saved." % (pos_std, self.max_position_std_m))

        frame_ids = [s["frame_id"] for s in unique if s.get("frame_id")]
        frame_id = frame_ids[-1] if frame_ids else ""
        return {
            "frame_id": frame_id,
            "x": sum(xs) / len(xs),
            "y": sum(ys) / len(ys),
            "z": sum(zs) / len(zs),
            "yaw": circular_mean(yaws),
            "pos_std": pos_std,
            "count": len(unique),
        }

    def add_shelf(self):
        print("Record the UAV safe hover scan point for future inspection, not the physical shelf center.")
        shelf_id = input("shelf_id: ").strip()
        if not shelf_id:
            print("shelf_id is required.")
            return
        if shelf_id in self.shelf_ids():
            print("shelf_id already exists: %s" % shelf_id)
            return
        shelf_name = input("shelf_name: ").strip() or shelf_id
        radius_text = input("arrival_radius_m [0.30]: ").strip()
        dwell_text = input("dwell_time_s [5.0]: ").strip()
        arrival_radius = float(radius_text) if radius_text else 0.30
        dwell_time = float(dwell_text) if dwell_text else 5.0

        sample = self.collect_stable_sample()
        if sample["frame_id"]:
            self.data["coordinate_frame"] = sample["frame_id"]
        self.data["shelves"].append({
            "shelf_id": shelf_id,
            "shelf_name": shelf_name,
            "position": {
                "x": round(sample["x"], 4),
                "y": round(sample["y"], 4),
                "z": round(sample["z"], 4),
            },
            "yaw_rad": round(sample["yaw"], 4),
            "arrival_radius_m": arrival_radius,
            "dwell_time_s": dwell_time,
        })
        print("Added %s with %d frames, position std %.3f m." % (shelf_id, sample["count"], sample["pos_std"]))

    def delete_shelf(self, shelf_id):
        before = len(self.data.get("shelves", []))
        self.data["shelves"] = [s for s in self.data.get("shelves", []) if str(s.get("shelf_id", "")) != shelf_id]
        if len(self.data["shelves"]) == before:
            print("Shelf not found: %s" % shelf_id)
        else:
            print("Deleted shelf: %s" % shelf_id)

    def save(self):
        atomic_write_yaml(self.shelves_file, self.data)
        print("Saved shelves to %s" % self.shelves_file)

    def run_console(self):
        print("Shelf waypoint recorder started.")
        print("Commands: show, add, list, delete <shelf_id>, save, quit")
        while not rospy.is_shutdown():
            try:
                cmd = input("shelves> ").strip()
            except (EOFError, KeyboardInterrupt):
                print("")
                self.save()
                return
            if not cmd:
                continue
            if cmd == "show":
                self.show()
            elif cmd == "add":
                try:
                    self.add_shelf()
                except Exception as exc:
                    print("Add failed: %s" % exc)
            elif cmd == "list":
                self.list_shelves()
            elif cmd.startswith("delete "):
                self.delete_shelf(cmd.split(None, 1)[1].strip())
            elif cmd == "save":
                self.save()
            elif cmd == "quit":
                self.save()
                return
            else:
                print("Unknown command: %s" % cmd)


def main():
    rospy.init_node("shelf_waypoint_recorder", anonymous=False)
    recorder = ShelfWaypointRecorder()
    recorder.run_console()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        sys.exit(0)
