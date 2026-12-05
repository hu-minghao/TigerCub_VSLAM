# 在独立 CMake 项目中使用 TigerVSLAM

这个示例从安装目录链接 `TigerVSLAM::core`，读取双目图像文件夹，订阅跟踪回调并保存轨迹。[示例源码](main.cpp)

完成快速开始中的「安装依赖并编译」，然后从仓库根目录运行以下命令，把 `build-headless` 中的核心库和运行资源安装到用户可写的目录。[快速开始](../../README.md#快速开始)

```bash
ROOT="$PWD"
WORK="$ROOT/build-sdk"
PREFIX="$WORK/install"
cmake --install "$ROOT/build-headless" --prefix "$PREFIX"
```

把示例复制到单独的目录中编译。这个 CMake 项目只通过 `find_package(TigerVSLAM CONFIG REQUIRED)` 和 `TigerVSLAM::core` 使用核心库。

```bash
mkdir -p "$WORK/consumer"
cp "$ROOT/examples/minimal_stereo/"{CMakeLists.txt,main.cpp} "$WORK/consumer/"
cmake -S "$WORK/consumer" -B "$WORK/consumer-build" \
  -DCMAKE_PREFIX_PATH="$PREFIX;$ROOT/_deps/fbow"
cmake --build "$WORK/consumer-build" -j2
```

生成一段 20 Hz 的合成双目图像，然后从独立目录运行。最后一个参数指向随核心库安装的 FBoW 回环词典。

```bash
python3 "$ROOT/scripts/generate_stereo_demo.py" "$WORK/demo"
cd "$WORK/consumer"
"$WORK/consumer-build/minimal_stereo" \
  "$WORK/demo/calibration.yaml" "$WORK/demo/left" "$WORK/demo/right" 20 \
  "$WORK/trajectory" "$PREFIX/share/tiger_vslam/vocabulary/orb_vocab.fbow"
```

终端输出部分跟踪帧的纳秒时间戳和左相机中心位置，位置以米为单位。运行完成后，`$WORK/trajectory` 中包含 80 条记录的 `trajectory.tum`，以及 `trajectory.csv` 和 `run.json`。

替换为自有数据时，使用对应的相机标定 YAML、左右图像目录和帧率。固定帧率模式按同名图像配对，并按文件名字典序处理。需要保留采集时间时，把示例的 `StereoFolderInput` 改为提供 `timestamps`，并将 `fps` 保持为零。时间戳文件使用 `timestamp_ns,filename` 两列。
