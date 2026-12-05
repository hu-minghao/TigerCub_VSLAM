#!/usr/bin/env python3
"""Generate a small, deterministic stereo sequence with no external data."""

import argparse
from pathlib import Path
import random


WIDTH = 384
HEIGHT = 288
FRAMES = 80
FPS = 20
FOCAL_LENGTH = 320
BASELINE = 0.12
DISPARITIES = (8, 16, 24)
SHIFTS_PER_BASELINE = 8
STEP_M = BASELINE / SHIFTS_PER_BASELINE


def lateral_steps(frame):
    return min(max(frame - 20, 0), 20)


def reference_position(frame):
    return frame * STEP_M, lateral_steps(frame) * STEP_M, 0


def marker_texture(width, height):
    """Draw small, distinct corner patterns on a black background."""
    rng = random.Random(325)
    texture = [bytearray(width) for _ in range(height)]
    for y in range(2, height - 12, 17):
        for x in range(2, width - 12, 17):
            top = y + rng.randrange(5)
            left = x + rng.randrange(5)
            for row in range(4):
                pattern = bytes(
                    rng.choice((0, 0, 180, 255))
                    for _ in range(4)
                )
                pixels = bytes(value for value in pattern for _ in range(2))
                texture[top + 2 * row][left : left + 8] = pixels
                texture[top + 2 * row + 1][left : left + 8] = pixels
    return texture


def write_demo(output):
    left = output / "left"
    right = output / "right"
    left.mkdir(parents=True, exist_ok=True)
    right.mkdir(parents=True, exist_ok=True)

    camera = f"""  model: radtan
  resolution: [{WIDTH}, {HEIGHT}]
  intrinsics: [{FOCAL_LENGTH}, {FOCAL_LENGTH}, {WIDTH // 2}, {HEIGHT // 2}]
  distortion: [0, 0, 0, 0]
"""
    (output / "calibration.yaml").write_text(
        f"""version: 1
cam0:
{camera}cam1:
{camera}T_body_from_cam0:
  - [1, 0, 0, 0]
  - [0, 1, 0, 0]
  - [0, 0, 1, 0]
  - [0, 0, 0, 1]
T_body_from_cam1:
  - [1, 0, 0, {BASELINE}]
  - [0, 1, 0, 0]
  - [0, 0, 1, 0]
  - [0, 0, 0, 1]
""",
        encoding="utf-8",
    )

    # Nearer planes have larger disparity and occlude the background.
    planes = [
        (band * HEIGHT // len(DISPARITIES), disparity,
         disparity // SHIFTS_PER_BASELINE)
        for band, disparity in enumerate(DISPARITIES)
    ][::-1]
    _, maximum_disparity, maximum_shift = planes[0]
    texture_width = WIDTH + (FRAMES - 1) * maximum_shift + maximum_disparity
    texture_height = HEIGHT + lateral_steps(FRAMES - 1) * maximum_shift
    texture = marker_texture(texture_width, texture_height)
    header = f"P5\n{WIDTH} {HEIGHT}\n255\n".encode("ascii")
    for frame in range(FRAMES):
        filename = f"{frame:04d}.pgm"
        lateral = lateral_steps(frame)
        rows = []
        for y in range(HEIGHT):
            for start_y, disparity, shift in planes:
                world_y = y + lateral * shift
                if world_y >= start_y:
                    rows.append((texture[world_y], frame * shift, disparity))
                    break
        for directory, camera_index in ((left, 0), (right, 1)):
            pixels = []
            for row, x_shift, disparity in rows:
                start = x_shift + camera_index * disparity
                pixels.append(row[start : start + WIDTH])
            (directory / filename).write_bytes(header + b"".join(pixels))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="destination for calibration and images")
    args = parser.parse_args()
    write_demo(args.output)


if __name__ == "__main__":
    main()
