#!/usr/bin/env python3
"""Record UAV odometry and save pose plots when the node stops."""

import argparse
import csv
import json
import math
import os
import signal
import time

import rospy
from nav_msgs.msg import Odometry


def default_output_dir():
    workspace_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), os.pardir))
    return os.path.join(workspace_dir, "pose_records")


def unique_run_dir(parent_dir, run_name):
    run_dir = os.path.join(parent_dir, run_name)
    if not os.path.exists(run_dir):
        return run_dir

    for index in range(2, 1000):
        candidate = os.path.join(parent_dir, "{}_{:02d}".format(run_name, index))
        if not os.path.exists(candidate):
            return candidate

    raise RuntimeError("Could not create a unique output directory for {}".format(run_name))


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def quaternion_to_rpy(q):
    x = q.x
    y = q.y
    z = q.z
    w = q.w

    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.asin(clamp(sinp, -1.0, 1.0))

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw


class UavPoseRecorder:
    def __init__(self, args, subscribe=True):
        self.args = args
        self.samples = []
        self.first_stamp = None
        self.last_record_wall = 0.0
        self.closed = False

        if args.from_csv:
            run_name = os.path.splitext(os.path.basename(args.from_csv))[0]
        else:
            run_stamp = time.strftime("%Y%m%d_%H%M%S")
            run_name = "{}_{}".format(args.prefix, run_stamp)

        os.makedirs(args.output_dir, exist_ok=True)
        self.run_dir = unique_run_dir(args.output_dir, run_name)
        os.makedirs(self.run_dir, exist_ok=False)
        self.base_path = os.path.join(self.run_dir, run_name)

        self.sub = None
        if subscribe:
            self.sub = rospy.Subscriber(args.odom_topic, Odometry, self.odom_cb, queue_size=50)

    def odom_cb(self, msg):
        wall_now = time.time()
        if self.args.rate > 0.0:
            min_interval = 1.0 / self.args.rate
            if wall_now - self.last_record_wall < min_interval:
                return
        self.last_record_wall = wall_now

        stamp = msg.header.stamp.to_sec()
        if stamp <= 0.0:
            stamp = rospy.Time.now().to_sec()
        if self.first_stamp is None:
            self.first_stamp = stamp
        elapsed = stamp - self.first_stamp

        pose = msg.pose.pose
        p = pose.position
        q = pose.orientation
        roll, pitch, yaw = quaternion_to_rpy(q)

        self.samples.append(
            {
                "stamp": stamp,
                "elapsed": elapsed,
                "frame_id": msg.header.frame_id,
                "x": p.x,
                "y": p.y,
                "z": p.z,
                "qx": q.x,
                "qy": q.y,
                "qz": q.z,
                "qw": q.w,
                "roll_rad": roll,
                "pitch_rad": pitch,
                "yaw_rad": yaw,
                "roll_deg": math.degrees(roll),
                "pitch_deg": math.degrees(pitch),
                "yaw_deg": math.degrees(yaw),
            }
        )

    def write_csv(self):
        csv_path = self.base_path + ".csv"
        fieldnames = [
            "stamp",
            "elapsed",
            "frame_id",
            "x",
            "y",
            "z",
            "qx",
            "qy",
            "qz",
            "qw",
            "roll_rad",
            "pitch_rad",
            "yaw_rad",
            "roll_deg",
            "pitch_deg",
            "yaw_deg",
        ]
        with open(csv_path, "w", newline="") as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(self.samples)
        return csv_path

    def load_csv(self, csv_path):
        self.samples = []
        with open(csv_path, newline="") as csv_file:
            reader = csv.DictReader(csv_file)
            for row in reader:
                sample = {}
                for key, value in row.items():
                    if key == "frame_id":
                        sample[key] = value
                    else:
                        sample[key] = float(value) if value else 0.0
                self.samples.append(sample)
        return len(self.samples)

    def plot_timeseries(self, plt, t, keys, labels, title, path):
        fig, axes = plt.subplots(len(keys), 1, sharex=True, figsize=(10, 7))
        if len(keys) == 1:
            axes = [axes]

        for ax, key, label in zip(axes, keys, labels):
            values = [sample[key] for sample in self.samples]
            ax.plot(t, values, linewidth=1.4)
            ax.set_ylabel(label)
            ax.grid(True, linestyle="--", alpha=0.35)

        axes[-1].set_xlabel("time (s)")
        fig.suptitle(title)
        fig.tight_layout()
        fig.savefig(path, dpi=self.args.dpi)
        plt.close(fig)

    def plot_trajectory_projections(self, plt, path):
        xs = [sample["x"] for sample in self.samples]
        ys = [sample["y"] for sample in self.samples]
        zs = [sample["z"] for sample in self.samples]

        fig, axes = plt.subplots(1, 3, figsize=(14, 4.5))
        projections = [
            (xs, ys, "x (m)", "y (m)", "XY projection"),
            (xs, zs, "x (m)", "z (m)", "XZ projection"),
            (ys, zs, "y (m)", "z (m)", "YZ projection"),
        ]
        for ax, projection in zip(axes, projections):
            x_values, y_values, xlabel, ylabel, title = projection
            ax.plot(x_values, y_values, linewidth=1.4)
            ax.scatter(x_values[0], y_values[0], s=25, label="start")
            ax.scatter(x_values[-1], y_values[-1], s=25, label="end")
            ax.set_xlabel(xlabel)
            ax.set_ylabel(ylabel)
            ax.set_title(title)
            ax.grid(True, linestyle="--", alpha=0.35)
            ax.axis("equal")
            ax.legend(loc="best")

        fig.tight_layout()
        fig.savefig(path, dpi=self.args.dpi)
        plt.close(fig)

    def plot_trajectory_xyz_3d(self, plt, path):
        xs = [sample["x"] for sample in self.samples]
        ys = [sample["y"] for sample in self.samples]
        zs = [sample["z"] for sample in self.samples]

        fig = plt.figure(figsize=(8, 7))
        ax = fig.add_subplot(111, projection="3d")
        ax.plot(xs, ys, zs, linewidth=1.5)
        ax.scatter(xs[0], ys[0], zs[0], s=35, label="start")
        ax.scatter(xs[-1], ys[-1], zs[-1], s=35, label="end")
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax.set_zlabel("z (m)")
        ax.set_title("XYZ trajectory")
        ax.legend(loc="best")

        ranges = [max(values) - min(values) for values in (xs, ys, zs)]
        max_range = max(max(ranges), 1.0)
        centers = [
            0.5 * (max(values) + min(values))
            for values in (xs, ys, zs)
        ]
        ax.set_xlim(centers[0] - max_range * 0.5, centers[0] + max_range * 0.5)
        ax.set_ylim(centers[1] - max_range * 0.5, centers[1] + max_range * 0.5)
        ax.set_zlim(centers[2] - max_range * 0.5, centers[2] + max_range * 0.5)
        try:
            ax.set_box_aspect((1, 1, 1))
        except AttributeError:
            pass

        fig.tight_layout()
        fig.savefig(path, dpi=self.args.dpi)
        plt.close(fig)

    def write_interactive_xyz_html(self, path):
        xs = [sample["x"] for sample in self.samples]
        ys = [sample["y"] for sample in self.samples]
        zs = [sample["z"] for sample in self.samples]

        html = """<!doctype html>
<html>
<head>
  <meta charset="utf-8">
  <title>XYZ trajectory</title>
  <style>
    html, body { margin: 0; height: 100%; background: #f7f7f7; font-family: sans-serif; }
    #wrap { display: flex; flex-direction: column; height: 100%; }
    #bar { padding: 10px 14px; background: #222; color: white; font-size: 14px; }
    #plot { flex: 1; width: 100%; min-height: 0; cursor: grab; display: block; }
    #plot.dragging { cursor: grabbing; }
  </style>
</head>
<body>
<div id="wrap">
  <div id="bar">XYZ trajectory | drag to rotate | wheel to zoom</div>
  <canvas id="plot"></canvas>
</div>
<script>
const xs = __XS__;
const ys = __YS__;
const zs = __ZS__;
const canvas = document.getElementById("plot");
const ctx = canvas.getContext("2d");
let rotX = -0.85;
let rotZ = -0.65;
let zoom = 0.9;
let dragging = false;
let lastX = 0;
let lastY = 0;

function minVal(values) { return Math.min.apply(null, values); }
function maxVal(values) { return Math.max.apply(null, values); }

const center = {
  x: 0.5 * (minVal(xs) + maxVal(xs)),
  y: 0.5 * (minVal(ys) + maxVal(ys)),
  z: 0.5 * (minVal(zs) + maxVal(zs))
};
const maxRange = Math.max(
  maxVal(xs) - minVal(xs),
  maxVal(ys) - minVal(ys),
  maxVal(zs) - minVal(zs),
  1.0
);

function resize() {
  const rect = canvas.getBoundingClientRect();
  const ratio = window.devicePixelRatio || 1;
  canvas.width = Math.max(1, Math.floor(rect.width * ratio));
  canvas.height = Math.max(1, Math.floor(rect.height * ratio));
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  draw();
}

function rotatePoint(p) {
  let x = p.x - center.x;
  let y = p.y - center.y;
  let z = p.z - center.z;

  const cz = Math.cos(rotZ);
  const sz = Math.sin(rotZ);
  const x1 = x * cz - y * sz;
  const y1 = x * sz + y * cz;

  const cx = Math.cos(rotX);
  const sx = Math.sin(rotX);
  const y2 = y1 * cx - z * sx;
  const z2 = y1 * sx + z * cx;

  return { x: x1, y: y2, z: z2 };
}

function project(p) {
  const rect = canvas.getBoundingClientRect();
  const q = rotatePoint(p);
  const scale = Math.min(rect.width, rect.height) * 0.72 * zoom / maxRange;
  return {
    x: rect.width * 0.5 + q.x * scale,
    y: rect.height * 0.5 - q.z * scale,
    depth: q.y
  };
}

function drawLine(points, color, width) {
  if (points.length < 2) return;
  ctx.beginPath();
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.moveTo(points[0].x, points[0].y);
  for (let i = 1; i < points.length; ++i) {
    ctx.lineTo(points[i].x, points[i].y);
  }
  ctx.stroke();
}

function drawMarker(p, color, label) {
  ctx.beginPath();
  ctx.fillStyle = color;
  ctx.arc(p.x, p.y, 6, 0, Math.PI * 2);
  ctx.fill();
  ctx.fillStyle = "#111";
  ctx.font = "13px sans-serif";
  ctx.fillText(label, p.x + 9, p.y - 8);
}

function drawAxis(name, vector, color) {
  const length = maxRange * 0.34;
  const start = project(center);
  const end = project({
    x: center.x + vector[0] * length,
    y: center.y + vector[1] * length,
    z: center.z + vector[2] * length
  });
  ctx.beginPath();
  ctx.strokeStyle = color;
  ctx.lineWidth = 2;
  ctx.moveTo(start.x, start.y);
  ctx.lineTo(end.x, end.y);
  ctx.stroke();
  ctx.fillStyle = color;
  ctx.font = "bold 14px sans-serif";
  ctx.fillText(name, end.x + 5, end.y - 5);
}

function draw() {
  const rect = canvas.getBoundingClientRect();
  ctx.clearRect(0, 0, rect.width, rect.height);
  ctx.fillStyle = "#f7f7f7";
  ctx.fillRect(0, 0, rect.width, rect.height);

  drawAxis("X", [1, 0, 0], "#d62728");
  drawAxis("Y", [0, 1, 0], "#2ca02c");
  drawAxis("Z", [0, 0, 1], "#1f77b4");

  const points = xs.map((x, i) => project({ x: x, y: ys[i], z: zs[i] }));
  drawLine(points, "#0057c2", 2.2);
  drawMarker(points[0], "#1f77b4", "start");
  drawMarker(points[points.length - 1], "#ff7f0e", "end");
}

canvas.addEventListener("mousedown", event => {
  dragging = true;
  lastX = event.clientX;
  lastY = event.clientY;
  canvas.classList.add("dragging");
});
window.addEventListener("mouseup", () => {
  dragging = false;
  canvas.classList.remove("dragging");
});
window.addEventListener("mousemove", event => {
  if (!dragging) return;
  const dx = event.clientX - lastX;
  const dy = event.clientY - lastY;
  lastX = event.clientX;
  lastY = event.clientY;
  rotZ += dx * 0.01;
  rotX += dy * 0.01;
  draw();
});
canvas.addEventListener("wheel", event => {
  event.preventDefault();
  zoom *= Math.exp(-event.deltaY * 0.001);
  zoom = Math.max(0.2, Math.min(zoom, 8.0));
  draw();
}, { passive: false });
window.addEventListener("resize", resize);
resize();
</script>
</body>
</html>
"""
        html = html.replace("__XS__", json.dumps(xs))
        html = html.replace("__YS__", json.dumps(ys))
        html = html.replace("__ZS__", json.dumps(zs))

        with open(path, "w") as html_file:
            html_file.write(html)

    def write_plots(self):
        if len(self.samples) < 2:
            rospy.logwarn("Need at least 2 pose samples to create plots.")
            return []

        paths = []
        html_path = self.base_path + "_trajectory_xyz_3d.html"
        self.write_interactive_xyz_html(html_path)
        paths.append(html_path)

        try:
            import matplotlib

            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
        except Exception as exc:
            rospy.logwarn("matplotlib is unavailable, only interactive HTML was written: %s", exc)
            return paths

        t = [sample["elapsed"] for sample in self.samples]

        position_path = self.base_path + "_position_xyz.png"
        self.plot_timeseries(
            plt,
            t,
            ["x", "y", "z"],
            ["x (m)", "y (m)", "z (m)"],
            "UAV position",
            position_path,
        )
        paths.append(position_path)

        orientation_path = self.base_path + "_orientation_rpy.png"
        self.plot_timeseries(
            plt,
            t,
            ["roll_deg", "pitch_deg", "yaw_deg"],
            ["roll (deg)", "pitch (deg)", "yaw (deg)"],
            "UAV orientation",
            orientation_path,
        )
        paths.append(orientation_path)

        projection_path = self.base_path + "_trajectory_projections.png"
        self.plot_trajectory_projections(plt, projection_path)
        paths.append(projection_path)

        xyz_path = self.base_path + "_trajectory_xyz_3d.png"
        self.plot_trajectory_xyz_3d(plt, xyz_path)
        paths.append(xyz_path)

        return paths

    def close(self):
        if self.closed:
            return
        self.closed = True

        if not self.samples:
            rospy.logwarn("No odometry samples received from %s.", self.args.odom_topic)
            return

        csv_path = self.write_csv()
        plot_paths = [] if self.args.no_plots else self.write_plots()

        rospy.loginfo("Saved %d UAV pose samples to %s", len(self.samples), csv_path)
        for path in plot_paths:
            rospy.loginfo("Saved plot: %s", path)

    def signal_handler(self, signum, frame):
        rospy.loginfo("Stopping pose recorder, writing files...")
        rospy.signal_shutdown("signal {}".format(signum))

    def run(self):
        signal.signal(signal.SIGINT, self.signal_handler)
        signal.signal(signal.SIGTERM, self.signal_handler)

        rospy.loginfo("Recording UAV pose from %s", self.args.odom_topic)
        rospy.loginfo("Output prefix: %s", self.base_path)
        try:
            rospy.spin()
        finally:
            self.close()


def parse_args():
    parser = argparse.ArgumentParser(
        description="Record UAV odometry and save CSV/plots after Ctrl+C."
    )
    parser.add_argument("--odom-topic", default="/wtb/odom", help="Odometry topic to record.")
    parser.add_argument(
        "--output-dir",
        default=default_output_dir(),
        help="Directory for CSV and PNG outputs.",
    )
    parser.add_argument("--prefix", default="uav_pose", help="Output filename prefix.")
    parser.add_argument(
        "--rate",
        type=float,
        default=20.0,
        help="Maximum recording rate in Hz. Use <=0 to record every message.",
    )
    parser.add_argument("--dpi", type=int, default=160, help="PNG output DPI.")
    parser.add_argument("--no-plots", action="store_true", help="Only write CSV.")
    parser.add_argument(
        "--from-csv",
        default=None,
        help="Regenerate plots from an existing pose CSV without subscribing to ROS.",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    if args.from_csv:
        recorder = UavPoseRecorder(args, subscribe=False)
        sample_count = recorder.load_csv(args.from_csv)
        csv_path = recorder.write_csv()
        plot_paths = recorder.write_plots()
        print("Loaded {} UAV pose samples from {}".format(sample_count, args.from_csv))
        print("Saved CSV: {}".format(csv_path))
        for path in plot_paths:
            print("Saved plot: {}".format(path))
        return

    rospy.init_node("uav_pose_recorder", anonymous=True, disable_signals=True)
    recorder = UavPoseRecorder(args)
    recorder.run()


if __name__ == "__main__":
    main()
