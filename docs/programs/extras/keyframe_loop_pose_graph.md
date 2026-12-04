# Online keyframe loop pose graph

> Historical experiment. The commands below refer to the former synchronous implementation. See [Asynchronous stereo loop closure](async_stereo_loop.md) for current mapping commands.

`--pose-graph` enables historical loop closure and an online robust pose graph.
It is opt-in; the default run remains unchanged. `--loop-closure` continues to
run the existing map fusion without graph correction. `--baseline` disables
both switches, and command-line options take effect in the order given.

The graph stores one relative measurement when each keyframe enters the graph.
These measurements remain fixed after graph corrections and bundle adjustment.
When verified historical observations change the map, one robust edge connects
the current keyframe to the verified reference pose. The graph then optimizes
from the current frame poses and applies the correction to keyframes, ordinary
frames and hosted landmarks. The map fusion synchronizes retired landmark IDs,
and relocalization entries refresh their cached poses without recomputing ORB
descriptors.

The graph uses fixed engineering weights: 3 cm and 0.01 rad for odometry, and
6 cm and 0.015 rad for loop measurements. Huber loss limits the influence of a
large loop residual. These values are not calibrated covariance estimates and
do not guarantee a more accurate trajectory. Existing loop search still needs
nearby candidate poses, and the graph cannot recover a loop that search does
not find. The graph is disabled for `--refine-map`, whose replayed trajectory
does not provide the same online odometry measurements.

Example:

```bash
./build/extras/vslam_keyframe_localization \
  --euroc-dir data/MH_01_easy/mav0 --output results/mh01_pose_graph \
  --pose-graph
```

The run writes `pose_graph.csv` with edge and solver diagnostics. Its
`run.json` contains `pose_graph.enabled`, `edges`, `optimizations` and
`failures`; `edges` counts odometry and loop constraints together. The CSV
reports odometry and cumulative loop edge counts separately. A completed run
indicates successful processing, not an accuracy improvement. Evaluate
trajectory quality separately against a fixed baseline and dataset.
