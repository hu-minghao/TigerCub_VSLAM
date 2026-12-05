#!/usr/bin/env python3
"""从解压后的 EuRoC MH_01_easy/mav0 提取本地双目演示数据。"""

import argparse
from bisect import bisect_left, bisect_right
import csv
from pathlib import Path
import shutil
import sys
from tempfile import TemporaryDirectory


DEFAULT_OUTPUT = Path(__file__).resolve().parents[1] / "data/demo/euroc_mh01/mav0"


def camera_index(path):
    index = {}
    previous = -1
    with path.open(encoding="utf-8", newline="") as source:
        for row in csv.reader(source):
            if not row or row[0].startswith("#"):
                continue
            if len(row) != 2:
                raise ValueError(f"{path} 应包含时间戳和图像文件名两列")
            timestamp, name = int(row[0]), row[1]
            if timestamp <= previous or Path(name).name != name or name in ("", ".", ".."):
                raise ValueError(f"{path} 的时间戳或文件名无效：{row}")
            index[timestamp] = name
            previous = timestamp
    return index


def copy_reference(source, staged, first, last):
    relative = Path("state_groundtruth_estimate0/data.csv")
    path = source / relative
    if not path.is_file():
        return
    headers = []
    records = []
    times = []
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            if line.startswith("#"):
                headers.append(line)
            elif line.strip():
                times.append(int(line.split(",", 1)[0]))
                records.append(line)
    if not times or first > times[-1] or last < times[0]:
        return
    # Keep neighboring reference samples so the viewer can interpolate.
    begin = max(0, bisect_left(times, first) - 1)
    end = bisect_right(times, last) + 1
    target = staged / relative
    target.parent.mkdir()
    target.write_text("".join(headers + records[begin:end]), encoding="utf-8")


def extract_demo(source, output, start, count):
    left = camera_index(source / "cam0/data.csv")
    right = camera_index(source / "cam1/data.csv")
    timestamps = sorted(left.keys() & right.keys())
    chosen = timestamps[start : start + count]
    if len(chosen) != count:
        raise ValueError(f"只有 {len(timestamps)} 对同步图像，无法从第 {start} 帧截取 {count} 对")
    if output.exists() or output.is_symlink():
        raise FileExistsError(f"输出目录已存在：{output}。如需重新提取，请用 --output 指定新目录")

    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output.parent) as temp:
        staged = Path(temp) / "mav0"
        for camera, index in (("cam0", left), ("cam1", right)):
            original = source / camera
            target = staged / camera
            (target / "data").mkdir(parents=True)
            shutil.copyfile(original / "sensor.yaml", target / "sensor.yaml")
            with (target / "data.csv").open("w", encoding="utf-8", newline="") as csv_file:
                csv_file.write("#timestamp [ns],filename\n")
                writer = csv.writer(csv_file, lineterminator="\n")
                for time in chosen:
                    name = index[time]
                    shutil.copyfile(original / "data" / name, target / "data" / name)
                    writer.writerow((time, name))
        copy_reference(source, staged, chosen[0], chosen[-1])
        staged.rename(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mav0", type=Path, help="原始序列的 mav0 目录")
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT, help="输出的 mav0 目录")
    parser.add_argument("--start", type=int, default=1040, help="起始配对帧下标，从 0 开始")
    parser.add_argument("--frames", type=int, default=120, help="提取的双目帧数")
    args = parser.parse_args()
    if args.start < 0 or args.frames < 1:
        parser.error("--start 必须为非负整数，--frames 必须为正整数")
    output = args.output.absolute()
    try:
        extract_demo(args.mav0, output, args.start, args.frames)
    except (OSError, ValueError, csv.Error) as error:
        print(f"EuRoC 演示数据提取失败：{error}", file=sys.stderr)
        return 1
    print(f"已提取 {args.frames} 对图像，目录为 {output}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
