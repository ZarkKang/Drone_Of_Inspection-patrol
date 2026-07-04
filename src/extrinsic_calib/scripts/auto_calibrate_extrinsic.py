#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import math
import csv
import time
import shutil
import rospy
import yaml

from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry


CONFIG_PATH_DEFAULT = "/home/nvidia/Auto-planner/REAL_DRONE_400-main/src/realflight_modules/mid360_fastlio/src/FAST_LIO/config/mid360.yaml"
LOG_DIR_DEFAULT = "/home/nvidia/Auto-planner/REAL_DRONE_400-main/extrinsic_calib_logs"


def clamp(x, a, b):
    return max(a, min(b, x))


def quat_to_euler(x, y, z, w):
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    sinp = clamp(sinp, -1.0, 1.0)
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw


def rotation_matrix_y(angle_deg):
    rad = math.radians(angle_deg)
    c = math.cos(rad)
    s = math.sin(rad)
    return [
        round(c, 4), 0, round(s, 4),
        0, 1, 0,
        round(-s, 4), 0, round(c, 4)
    ]


def angle_from_extrinsic_R(R):
    if len(R) != 9:
        raise ValueError("extrinsic_R length must be 9")
    c = float(R[0])
    s = float(R[2])
    return math.degrees(math.atan2(s, c))


def read_yaml_config(path):
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def write_yaml_config(path, data, backup=True):
    if backup:
        backup_path = path + ".bak"
        shutil.copy2(path, backup_path)
        rospy.loginfo("Backup written to: %s", backup_path)

    with open(path, "w", encoding="utf-8") as f:
        yaml.safe_dump(data, f, default_flow_style=False, sort_keys=False, allow_unicode=True)


def format_extrinsic_R_yaml_block(R):
    return (
        f"extrinsic_R: [ {R[0]}, {R[1]}, {R[2]},\n"
        f"               {R[3]}, {R[4]}, {R[5]},\n"
        f"               {R[6]}, {R[7]}, {R[8]} ]"
    )


def print_extrinsic_R_yaml_block(R, title="extrinsic_R"):
    block = (
        f"{title}: [ {R[0]}, {R[1]}, {R[2]},\n"
        f"               {R[3]}, {R[4]}, {R[5]},\n"
        f"               {R[6]}, {R[7]}, {R[8]} ]"
    )
    print("\n" + block + "\n")
    rospy.loginfo("\n%s", block)


def ensure_dir(path):
    if not os.path.exists(path):
        os.makedirs(path, exist_ok=True)


def score_from_pitch_deg(pitch_deg):
    return abs(pitch_deg)


def grade_from_pitch_deg(pitch_deg):
    ap = abs(pitch_deg)
    if ap < 0.2:
        return "excellent"
    elif ap < 0.5:
        return "good"
    elif ap < 1.0:
        return "acceptable"
    else:
        return "poor"


class AutoExtrinsicCalibrator:
    def __init__(self):
        self.imu_topic = rospy.get_param("~imu_topic", "/livox/imu")
        self.odom_topic = rospy.get_param("~odom_topic", "/Odometry")
        self.config_path = rospy.get_param("~config_path", CONFIG_PATH_DEFAULT)
        self.log_dir = rospy.get_param("~log_dir", LOG_DIR_DEFAULT)

        self.mode = rospy.get_param("~mode", "odom_refine")
        self.write_yaml = rospy.get_param("~write_yaml", True)
        self.backup_yaml = rospy.get_param("~backup_yaml", True)

        self.sample_count_imu = rospy.get_param("~sample_count_imu", 200)
        self.sample_count_odom = rospy.get_param("~sample_count_odom", 100)

        self.gyro_threshold = rospy.get_param("~gyro_threshold", 0.02)
        self.odom_ang_threshold = rospy.get_param("~odom_ang_threshold", 0.02)
        self.odom_lin_threshold = rospy.get_param("~odom_lin_threshold", 0.05)

        self.acc_norm_target = rospy.get_param("~acc_norm_target", 1.0)
        self.acc_norm_tol = rospy.get_param("~acc_norm_tol", 0.2)

        self.residual_pitch_stop_deg = rospy.get_param("~residual_pitch_stop_deg", 0.2)
        self.max_angle_step_deg = rospy.get_param("~max_angle_step_deg", 1.5)

        self.imu_samples = []
        self.odom_samples = []

        self.got_imu = False
        self.got_odom = False

        ensure_dir(self.log_dir)
        self.eval_csv_path = os.path.join(self.log_dir, "evaluation_history.csv")

        self.config = read_yaml_config(self.config_path)
        self.current_R = self.config["mapping"]["extrinsic_R"]
        self.current_angle_deg = angle_from_extrinsic_R(self.current_R)

        self._init_eval_csv()

        rospy.loginfo("Loaded config: %s", self.config_path)
        rospy.loginfo("Current extrinsic angle = %.4f deg", self.current_angle_deg)
        rospy.loginfo("Mode = %s", self.mode)

        rospy.Subscriber(self.imu_topic, Imu, self.imu_cb, queue_size=300)
        rospy.Subscriber(self.odom_topic, Odometry, self.odom_cb, queue_size=300)

    def _init_eval_csv(self):
        if not os.path.exists(self.eval_csv_path):
            with open(self.eval_csv_path, "w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow([
                    "timestamp",
                    "mode",
                    "current_angle_deg",
                    "suggested_angle_deg",
                    "avg_roll_deg",
                    "avg_pitch_deg",
                    "avg_yaw_deg",
                    "score_abs_pitch_deg",
                    "grade",
                    "R00", "R01", "R02",
                    "R10", "R11", "R12",
                    "R20", "R21", "R22"
                ])

    def imu_cb(self, msg):
        self.got_imu = True

        ax = msg.linear_acceleration.x
        ay = msg.linear_acceleration.y
        az = msg.linear_acceleration.z

        wx = msg.angular_velocity.x
        wy = msg.angular_velocity.y
        wz = msg.angular_velocity.z

        gyro_norm = math.sqrt(wx * wx + wy * wy + wz * wz)
        acc_norm = math.sqrt(ax * ax + ay * ay + az * az)

        imu_static = (
            gyro_norm < self.gyro_threshold and
            abs(acc_norm - self.acc_norm_target) < self.acc_norm_tol
        )

        if imu_static:
            self.imu_samples.append((ax, ay, az, wx, wy, wz))
            if len(self.imu_samples) > self.sample_count_imu:
                self.imu_samples.pop(0)
        else:
            if len(self.imu_samples) > 0:
                rospy.loginfo_throttle(2.0, "IMU not static, clearing IMU samples")
            self.imu_samples = []

    def odom_cb(self, msg):
        self.got_odom = True

        q = msg.pose.pose.orientation
        roll, pitch, yaw = quat_to_euler(q.x, q.y, q.z, q.w)

        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        vz = msg.twist.twist.linear.z
        wx = msg.twist.twist.angular.x
        wy = msg.twist.twist.angular.y
        wz = msg.twist.twist.angular.z

        v_norm = math.sqrt(vx * vx + vy * vy + vz * vz)
        w_norm = math.sqrt(wx * wx + wy * wy + wz * wz)

        odom_static = (
            v_norm < self.odom_lin_threshold and
            w_norm < self.odom_ang_threshold
        )

        if odom_static:
            self.odom_samples.append((roll, pitch, yaw))
            if len(self.odom_samples) > self.sample_count_odom:
                self.odom_samples.pop(0)
        else:
            if len(self.odom_samples) > 0:
                rospy.loginfo_throttle(2.0, "Odom not static, clearing Odom samples")
            self.odom_samples = []

    def solve_from_imu(self):
        n = len(self.imu_samples)
        ax = sum(s[0] for s in self.imu_samples) / n
        ay = sum(s[1] for s in self.imu_samples) / n
        az = sum(s[2] for s in self.imu_samples) / n

        norm = math.sqrt(ax * ax + ay * ay + az * az)
        axn, ayn, azn = ax / norm, ay / norm, az / norm

        pitch_rad = math.atan2(-axn, math.sqrt(ayn * ayn + azn * azn))
        pitch_deg = math.degrees(pitch_rad)

        suggested_angle_deg = abs(pitch_deg)
        suggested_R = rotation_matrix_y(suggested_angle_deg)

        result = {
            "avg_acc": (ax, ay, az),
            "norm_acc": (axn, ayn, azn),
            "avg_roll_deg": 0.0,
            "avg_pitch_deg": pitch_deg,
            "avg_yaw_deg": 0.0,
            "current_angle_deg": self.current_angle_deg,
            "suggested_angle_deg": suggested_angle_deg,
            "suggested_R": suggested_R,
            "score": score_from_pitch_deg(pitch_deg),
            "grade": grade_from_pitch_deg(pitch_deg),
        }
        return result

    def solve_from_odom(self):
        n = len(self.odom_samples)
        roll = sum(s[0] for s in self.odom_samples) / n
        pitch = sum(s[1] for s in self.odom_samples) / n
        yaw = sum(s[2] for s in self.odom_samples) / n

        roll_deg = math.degrees(roll)
        pitch_deg = math.degrees(pitch)
        yaw_deg = math.degrees(yaw)

        raw_delta = -pitch_deg
        delta = clamp(raw_delta, -self.max_angle_step_deg, self.max_angle_step_deg)
        suggested_angle_deg = self.current_angle_deg + delta
        suggested_R = rotation_matrix_y(suggested_angle_deg)

        result = {
            "avg_roll_deg": roll_deg,
            "avg_pitch_deg": pitch_deg,
            "avg_yaw_deg": yaw_deg,
            "current_angle_deg": self.current_angle_deg,
            "suggested_angle_deg": suggested_angle_deg,
            "suggested_R": suggested_R,
            "score": score_from_pitch_deg(pitch_deg),
            "grade": grade_from_pitch_deg(pitch_deg),
        }
        return result

    def write_result_to_csv(self, mode, result):
        R = result["suggested_R"]
        with open(self.eval_csv_path, "a", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([
                time.strftime("%Y-%m-%d %H:%M:%S"),
                mode,
                f"{result['current_angle_deg']:.6f}",
                f"{result['suggested_angle_deg']:.6f}",
                f"{result['avg_roll_deg']:.6f}",
                f"{result['avg_pitch_deg']:.6f}",
                f"{result['avg_yaw_deg']:.6f}",
                f"{result['score']:.6f}",
                result["grade"],
                R[0], R[1], R[2],
                R[3], R[4], R[5],
                R[6], R[7], R[8]
            ])

    def find_best_history(self):
        if not os.path.exists(self.eval_csv_path):
            return None

        best_row = None
        best_score = float("inf")

        with open(self.eval_csv_path, "r", encoding="utf-8") as f:
            reader = csv.DictReader(f)
            for row in reader:
                try:
                    score = float(row["score_abs_pitch_deg"])
                    if score < best_score:
                        best_score = score
                        best_row = row
                except Exception:
                    continue
        return best_row

    def update_yaml(self, new_R):
        self.config["mapping"]["extrinsic_R"] = new_R
        write_yaml_config(self.config_path, self.config, backup=self.backup_yaml)
        rospy.loginfo("Updated mapping/extrinsic_R in YAML.")

    def print_result(self, mode, result):
        rospy.loginfo("===== %s RESULT =====", mode.upper())
        rospy.loginfo("Current angle      : %.4f deg", result["current_angle_deg"])
        rospy.loginfo("Suggested angle    : %.4f deg", result["suggested_angle_deg"])
        rospy.loginfo("Average roll       : %.4f deg", result["avg_roll_deg"])
        rospy.loginfo("Average pitch      : %.4f deg", result["avg_pitch_deg"])
        rospy.loginfo("Average yaw        : %.4f deg", result["avg_yaw_deg"])
        rospy.loginfo("Score |pitch|      : %.4f deg", result["score"])
        rospy.loginfo("Grade              : %s", result["grade"])

        if "avg_acc" in result:
            rospy.loginfo("Average acc        : [%.6f, %.6f, %.6f]",
                          result["avg_acc"][0], result["avg_acc"][1], result["avg_acc"][2])
            rospy.loginfo("Normalized acc     : [%.6f, %.6f, %.6f]",
                          result["norm_acc"][0], result["norm_acc"][1], result["norm_acc"][2])

        print_extrinsic_R_yaml_block(result["suggested_R"], title="extrinsic_R")

        best = self.find_best_history()
        if best is not None:
            rospy.loginfo("===== BEST HISTORY SO FAR =====")
            rospy.loginfo("Time               : %s", best["timestamp"])
            rospy.loginfo("Mode               : %s", best["mode"])
            rospy.loginfo("Suggested angle    : %s deg", best["suggested_angle_deg"])
            rospy.loginfo("Score |pitch|      : %s deg", best["score_abs_pitch_deg"])
            rospy.loginfo("Grade              : %s", best["grade"])

            best_R = [
                best["R00"], best["R01"], best["R02"],
                best["R10"], best["R11"], best["R12"],
                best["R20"], best["R21"], best["R22"]
            ]
            best_R_num = [float(x) if "." in str(x) or "e" in str(x).lower() else int(x) for x in best_R]
            print_extrinsic_R_yaml_block(best_R_num, title="best_extrinsic_R")

    def run(self):
        rate = rospy.Rate(20)

        while not rospy.is_shutdown():
            if not self.got_imu or not self.got_odom:
                rospy.loginfo_throttle(2.0, "Waiting for /livox/imu and /Odometry ...")
                rate.sleep()
                continue

            if self.mode == "imu_init":
                if len(self.imu_samples) >= self.sample_count_imu:
                    result = self.solve_from_imu()
                    self.write_result_to_csv(self.mode, result)
                    self.print_result(self.mode, result)

                    if self.write_yaml:
                        self.update_yaml(result["suggested_R"])
                    return

            elif self.mode == "odom_refine":
                if len(self.odom_samples) >= self.sample_count_odom:
                    result = self.solve_from_odom()
                    self.write_result_to_csv(self.mode, result)
                    self.print_result(self.mode, result)

                    if abs(result["avg_pitch_deg"]) < self.residual_pitch_stop_deg:
                        rospy.loginfo("Residual pitch is already small enough. No YAML update needed.")
                        return

                    if self.write_yaml:
                        self.update_yaml(result["suggested_R"])
                    return

            else:
                rospy.logerr("Unknown mode: %s", self.mode)
                return

            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("auto_extrinsic_calibrator")
    node = AutoExtrinsicCalibrator()
    node.run()