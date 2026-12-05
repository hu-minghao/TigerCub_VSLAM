#!/usr/bin/env python3
"""实时查看合成双目样例的特征追踪和估计轨迹。"""

import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

from generate_stereo_demo import FPS, FRAMES, HEIGHT, WIDTH, reference_position, write_demo


ROOT = Path(__file__).resolve().parent.parent
TAIL_FRAMES = 10


class LivePreview:
    def __init__(self, plt, reference):
        import numpy as np
        from matplotlib.collections import LineCollection
        from mpl_toolkits.mplot3d import Axes3D  # noqa: F401

        self.plt = plt
        self.np = np
        self.interactive = plt.get_backend().lower() != "agg"
        self.figure = plt.figure(figsize=(12, 5))
        self.figure.subplots_adjust(left=0.03, right=0.98, wspace=0.12)
        self.figure.canvas.manager.set_window_title("TigerVSLAM stereo demo")
        self.image_axis = self.figure.add_subplot(1, 2, 1)
        self.trajectory_axis = self.figure.add_subplot(1, 2, 2, projection="3d")

        self.image = self.image_axis.imshow(
            np.zeros((HEIGHT, WIDTH), dtype=np.uint8), cmap="gray",
            vmin=0, vmax=255, interpolation="nearest",
        )
        self.image_title = self.image_axis.set_title("Waiting for first frame")
        self.image_axis.set_axis_off()
        self.tails = LineCollection([], linewidths=1.1)
        self.image_axis.add_collection(self.tails)
        self.features = self.image_axis.scatter([], [], s=18, edgecolors="none")
        self.new_features = self.image_axis.scatter(
            [], [], s=70, facecolors="none", edgecolors="#ffe04a",
            linewidths=1.5, label="new track",
        )
        self.image_axis.legend(
            handles=[self.new_features], loc="lower right", fontsize=8,
            framealpha=0.35,
        )

        ref_x, ref_y, ref_z = zip(*reference)
        self.trajectory_axis.plot(
            ref_x, ref_y, ref_z, "--", color="#d98426", linewidth=4,
            alpha=0.85, label="Reference", zorder=1,
        )
        self.estimate, = self.trajectory_axis.plot(
            [], [], [], color="#185fc2", linewidth=1.8, label="Estimate",
            zorder=3,
        )
        self.current_point, = self.trajectory_axis.plot(
            [], [], [], "o", color="#185fc2", markersize=6, label="Current",
        )
        self.trajectory_axis.set_xlabel("X (m)")
        self.trajectory_axis.set_ylabel("Y (m)")
        self.trajectory_axis.set_zlabel("Z (m)")
        self.trajectory_axis.set_title("Live 3D trajectory (drag to rotate)")
        self.trajectory_axis.legend(loc="upper left", fontsize=8)
        self.trajectory_axis.grid(alpha=0.25)
        span = np.array([max(ref_x), max(ref_y), max(ref_z)]) - np.array(
            [min(ref_x), min(ref_y), min(ref_z)]
        )
        margin = np.maximum(span, 0.2) * 0.15
        self.trajectory_axis.set_xlim(min(ref_x) - margin[0], max(ref_x) + margin[0])
        self.trajectory_axis.set_ylim(min(ref_y) - margin[1], max(ref_y) + margin[1])
        self.trajectory_axis.set_zlim(min(ref_z) - max(margin[2], 0.15),
                                      max(ref_z) + max(margin[2], 0.15))
        try:
            self.trajectory_axis.set_box_aspect(
                (max(span[0], 0.2), max(span[1], 0.2), max(span[2], 0.2))
            )
        except AttributeError:
            pass
        from matplotlib.ticker import MaxNLocator

        for axis in (self.trajectory_axis.xaxis,
                     self.trajectory_axis.yaxis,
                     self.trajectory_axis.zaxis):
            axis.set_major_locator(MaxNLocator(4))

        self.history = {}
        self.current = {}
        self.x, self.y, self.z = [], [], []
        if self.interactive:
            self.plt.show(block=False)

    def update(self, frame_batch, image_path):
        np = self.np
        for record in frame_batch:
            if record["xyz"] is not None:
                x, y, z = record["xyz"]
                self.x.append(x)
                self.y.append(y)
                self.z.append(z)
            current = {track: (x, y) for track, x, y in record["tracks"]}
            updated = {}
            for track, pixel in current.items():
                previous = self.history.get(track)
                if previous is None:
                    updated[track] = {"age": 0, "path": [pixel]}
                else:
                    path = previous["path"] + [pixel]
                    updated[track] = {
                        "age": previous["age"] + 1,
                        "path": path[-(TAIL_FRAMES + 1):],
                    }
            self.history = updated
            self.current = current

        tracks = list(self.history.values())
        if tracks:
            offsets = np.asarray([track["path"][-1] for track in tracks])
            ages = np.asarray([track["age"] for track in tracks], dtype=float)
            normalized = np.clip(ages / 20.0, 0.0, 1.0)
            colors = self.plt.get_cmap("winter")(normalized)
            self.features.set_offsets(offsets)
            self.features.set_sizes(16.0 + 10.0 * normalized)
            self.features.set_color(colors)
            segments = [track["path"] for track in tracks if len(track["path"]) > 1]
            tail_colors = [
                self.plt.get_cmap("winter")(min(track["age"], 20) / 20.0)
                for track in tracks if len(track["path"]) > 1
            ]
            self.tails.set_segments(segments)
            self.tails.set_color(tail_colors)
            newest = offsets[ages == 0]
        else:
            self.features.set_offsets(np.empty((0, 2)))
            self.tails.set_segments([])
            newest = np.empty((0, 2))
        self.new_features.set_offsets(newest)

        self.image.set_data(self.plt.imread(image_path))
        record = frame_batch[-1]
        aged = [track["age"] for track in tracks]
        long_lived = sum(1 for age in aged if age >= 5)
        self.image_title.set_text(
            f"Frame {record['frame'] + 1}/{FRAMES} | {len(tracks)} tracks | "
            f"{int((ages == 0).sum()) if tracks else 0} new | {long_lived} stable"
        )

        self.estimate.set_data(self.x, self.y)
        self.estimate.set_3d_properties(self.z)
        if self.x:
            self.current_point.set_data([self.x[-1]], [self.y[-1]])
            self.current_point.set_3d_properties([self.z[-1]])
        self.trajectory_axis.set_title(
            f"Live 3D trajectory | pos "
            f"({self.x[-1]:+.2f}, {self.y[-1]:+.2f}, {self.z[-1]:+.2f}) m"
            if self.x else "Live 3D trajectory (drag to rotate)"
        )
        self.figure.canvas.draw_idle()

    def render_complete(self, trajectory):
        self.estimate.set_data([row[1] for row in trajectory],
                               [row[2] for row in trajectory])
        self.estimate.set_3d_properties([row[3] for row in trajectory])
        self.trajectory_axis.set_title("Completed 3D trajectory")
        self.figure.canvas.draw_idle()

    def finish(self, trajectory):
        self.render_complete(trajectory)
        if self.interactive:
            self.plt.show()


def available_frames(records):
    frames = []
    while True:
        offset = records.tell()
        line = records.readline()
        if not line.endswith("\n"):
            records.seek(offset)
            return frames
        frames.append(json.loads(line))


def play_frames(process, records, preview, preview_directory):
    finished = False
    try:
        while True:
            preview.figure.canvas.flush_events()
            if not preview.plt.fignum_exists(preview.figure.number):
                return False
            frame_batch = available_frames(records)
            for record in frame_batch:
                if record["frame"] % 10 == 0 and record["xyz"] is not None:
                    x, y, z = record["xyz"]
                    print(f"  第 {record['frame'] + 1:2d}/{FRAMES} 帧"
                          f"  估计位置 X {x:+.3f}  Y {y:+.3f}  Z {z:+.3f} 米",
                          flush=True)
            if frame_batch:
                # Render the latest image, but retain every pose for the line.
                latest = frame_batch[-1]["frame"]
                preview.update(frame_batch, preview_directory / f"{latest}.pgm")
                continue
            if finished:
                return True
            finished = process.poll() is not None
            if not finished:
                time.sleep(0.015)
    finally:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


def read_trajectory(output):
    summary = json.loads((output / "run.json").read_text(encoding="utf-8"))
    if summary["completed"] is not True or summary["frames"] != FRAMES:
        raise ValueError("运行报告未确认处理完全部图像")
    trajectory = []
    with (output / "trajectory.tum").open(encoding="utf-8") as stream:
        for line in stream:
            pose = [float(value) for value in line.split()]
            if len(pose) != 8 or not all(map(math.isfinite, pose)):
                raise ValueError("轨迹文件包含无效位姿")
            trajectory.append(pose[:4])
    if len(trajectory) != FRAMES:
        raise ValueError(f"轨迹应有 {FRAMES} 条记录，实际有 {len(trajectory)} 条")
    return trajectory


def run_demo(binary, output, plt):
    print(f"生成 {FRAMES} 对合成双目图像。相机前进，中途横移，再继续前进。", flush=True)
    inputs = output / "input"
    write_demo(inputs)
    print("开始处理双目图像。Python 窗口会实时显示左目特征和估计轨迹。", flush=True)
    reference = [reference_position(frame) for frame in range(FRAMES)]
    preview = LivePreview(plt, reference)
    console = output / "console.log"
    preview_directory = output / "live"
    preview_directory.mkdir()
    record_path = preview_directory / "frames.jsonl"
    record_path.touch()
    command = [
        str(binary), "--calibration", str(inputs / "calibration.yaml"),
        "--left-dir", str(inputs / "left"), "--right-dir", str(inputs / "right"),
        "--fps", str(FPS), "--output", str(output), "--stereo-cycle",
        "--no-gui", "--live-preview", "--pose-every", "0",
    ]
    with record_path.open(encoding="utf-8") as records, console.open("w") as log:
        with subprocess.Popen(command, cwd=ROOT, stdout=log,
                              stderr=subprocess.STDOUT) as process:
            if not play_frames(process, records, preview, preview_directory):
                print(f"演示已停止。运行日志：{console}")
                return
            if process.wait():
                raise ValueError(f"TigerVSLAM 运行失败，详情见 {console}")

    trajectory = read_trajectory(output)
    report = output / "trajectory.html"
    template = Path(__file__).with_name("stereo_demo_trajectory.html")
    data = json.dumps({"trajectory": trajectory, "reference": reference}, allow_nan=False)
    report.write_text(
        template.read_text(encoding="utf-8").replace("__TRAJECTORY_DATA__", data),
        encoding="utf-8",
    )
    displacement = math.dist(trajectory[0][1:], trajectory[-1][1:])
    reference_displacement = math.dist(reference[0], reference[-1])
    print(f"\n完成。已保存 {len(trajectory)} 条位姿记录。")
    print(f"起点到终点的估计位移 {displacement:.3f} 米，"
          f"参考位移 {reference_displacement:.3f} 米。")
    print(f"浏览器预览：{report.as_uri()}")
    print(f"轨迹文件：{output / 'trajectory.tum'}")
    print(f"完整终端日志：{console}")
    preview.render_complete(trajectory)
    preview.figure.savefig(output / "preview.png", dpi=150)
    preview.finish(trajectory)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    binary = ROOT / "build-headless/extras/tiger_vslam"
    if not binary.is_file() and (ROOT / "build/extras/tiger_vslam").is_file():
        binary = ROOT / "build/extras/tiger_vslam"
    binary = Path(os.environ.get("TIGER_VSLAM_DEMO_BINARY", binary)).resolve()
    if not binary.is_file() or not os.access(binary, os.X_OK):
        parser.error(f"找不到可执行文件 {binary}，请先按 README 完成无界面构建")
    try:
        import matplotlib

        if "MPLBACKEND" not in os.environ:
            matplotlib.use("TkAgg")
        from matplotlib import pyplot as plt

        configured = os.environ.get("TIGER_VSLAM_DEMO_OUTPUT")
        if not configured:
            results = ROOT / "results"
            results.mkdir(exist_ok=True)
            output = Path(tempfile.mkdtemp(prefix="stereo_demo_run-", dir=results))
        else:
            output = Path(configured).resolve()
            output.mkdir(parents=True)
        run_demo(binary, output, plt)
    except ImportError as error:
        print(f"无法打开 Python 窗口：{error}。请在有桌面环境的机器上安装 "
              "python3-matplotlib、python3-tk 和 python3-pil.imagetk。", file=sys.stderr)
        return 1
    except (OSError, ValueError, KeyError) as error:
        print(f"样例未完成：{error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
