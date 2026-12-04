# Unified VSLAM Geometry S0/S1 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 建立 MH_01 与既往原始鱼眼数据的新基线，将已有公共相机、Rig 和图像几何契约接入当前校正 reader，同时保持现有跟踪与优化数值路径。

**Architecture:** 当前分支继续交付，定向移植 `v0.0.1 / 8d4c80d` 的 13 个几何依赖文件。reader 同时提供物理与校正虚拟相机上下文，通过 ImageGeometry 明确来源、坐标域和映射身份；旧调用者继续读取原 Camera 与原 remap 图像。原始鱼眼算法的完整运行接入属于 S2，不在本计划中切换。

**Tech Stack:** C++17、Eigen3、现有 OpenCV 4 / Ceres、CMake≥3.16、现有异常检查型 C++ 测试；Python3/NumPy/SciPy 仅用于输入盘点及离线评价。

**Spec:** [已确认的统一系统设计](../specs/2026-11-07-unified-vslam-system-design.md)。用户于本轮确认完整设计，并允许使用 MH_01 与此前测试的双目鱼眼数据。

## Global Constraints

- 使用 C++17；新增功能类的 cpp 不超过 500 行；遵循现有 Google 风格及 `.clang-format`。
- 当前交付基线为 `6e7fb287bd594526d7009ec9ea61c1566388d13a`；相机模块来源为 `8d4c80da21e7658be36a350d536d422482054036`。
- 物理相机和校正后的虚拟相机使用不同 ID；会话内标定不可变；两种测量坐标域并存。
- S1 保留当前 stereoRectify/remap、Camera 赋值、三维 stereo 残差、关联、窗口及求解预算；不从新上下文回写旧 Camera。
- 不整体移植 donor reader、calibration 测试、鱼眼前端、CameraProjectionCost、曝光处理或额外回环功能。
- 根 PROJECT_SOURCES / PROJECT_FORMAT_FILES 与实际 target source 同步登记；每次产品代码修改按 format→format-check→build→相关测试验证。
- 不修改数据、标定、GT、评价器、历史结果或冻结协议；生成控制源码/构建放在 `/tmp`，新结果放在本工程 `results/unified-system-refactor-261107/`，摘要与清单进入本批 experiments 目录。
- 不覆盖现有改动，不自动推送；执行前按 using-git-worktrees 确认当前已是受管理 linked worktree，保护本轮未提交设计文件。
- 按仓库策略由 implementer 逐任务编码/测试，主 Agent 审核关键接口和验收；任务局部检查完成后才创建范围明确的本地 checkpoint，沙箱 Git 写权限按实际工具要求处理。
- S0 测量后冻结行为接纳阈值并由用户确认；可以先完成 S1 几何/契约测试，但预算未确定时不报告生产行为已验收。

## Review Focus

1. 校正旋转/非零 body 外参丢失：Task 5 验证两侧完整虚拟外参，保留 body_from_camera 的物理左目语义。
2. 同一虚拟内参掩盖不同物理畸变：Task 4 验证处理身份包含源标定、工作标定、旋转和算法版本，变化必须可检测。
3. 鱼眼负 z 有效方向被针孔规则误剔除：Task 1/2 用具体负 z 点验证投影、视线及三角化。
4. donor 测试反向改变当前 reader 契约：Task 5 保留当前 mixed-model 拒绝及 remap；不覆盖同名测试。
5. GT 缺口/在线结束标志导致虚假基线：Task 0 校验 TUM VI 分段与 1927 帧覆盖，分别记录 online_completed 与 completed。

## 文件与依赖划分

所有产品文件均在 `src/extras/vslam_keyframe_localization/`。

| 任务 | 新建/定向移植 | 修改 | 职责 |
| --- | --- | --- | --- |
| 0 | `experiments/unified-system-refactor-261107/baseline-protocol.md`、`source-manifest.json`、`baseline-summary.json` | 本批计划/进度 | 来源、数据、构建和新测量证据 |
| 1 | `camera_model.{h,cpp}`、`pinhole_camera.{h,cpp}`、`fisheye/camera_model.{h,cpp}`、`polynomial_roots.h`；两份模型测试 | 三处 CMake 清单 | 模型工厂、有效域及导数 |
| 2 | `stereo_camera_rig.{h,cpp}`、一份 Rig 测试 | 三处 CMake 清单 | 完整双目外参与视线几何 |
| 3 | `stereo_model_context.{h,cpp}`、`sha256.{h,cpp}`、一份上下文测试 | 三处 CMake 清单 | 不可变双目标定上下文与身份 |
| 4 | `image_geometry.{h,cpp}`、一份图像几何测试 | 三处 CMake 清单 | 源/工作相机及像素域关系 |
| 5 | 无新增产品模块 | `euroc.h`、`euroc_reader.cpp`、现有校准测试 | 给当前 reader 额外发布几何上下文 |
| 6 | 本批验证报告 | 本批计划/进度 | 验收与下一阶段交接 |

三处 CMake 清单指 `cmake/Extras.cmake` 的 keyframe_stereo 实际源码、`tests/CMakeLists.txt` 的测试 target/CTest，以及根 CMakeLists.txt 的格式化清单。预计约 26 个代码/测试/构建文件；以实际补丁统计为准。

新测试按现有 main+异常检查风格组织。下文 `Check(bool, const char*)` 失败抛 runtime_error；`ExpectInvalid(const std::function<void()>&)` 要求捕获 invalid_argument/runtime_error，否则抛错。它们是测试文件内辅助函数，不依赖 Release 下可能关闭的 assert。

## Task 0: 冻结数据、配置与控制基线

**Files:**
- Create: `experiments/unified-system-refactor-261107/baseline-protocol.md`
- Create: `experiments/unified-system-refactor-261107/source-manifest.json`
- Create: `experiments/unified-system-refactor-261107/baseline-summary.json`
- Modify: 本批 `task_plan.md`、`findings.md`、`progress.md`

**Interfaces:**
- Consumes: 下述实际输入路径、当前/来源提交、现有 CLI 与冻结原始鱼眼测试入口。
- Produces: `source-manifest.json` 的 current_commit/donor_commit/donor_files/input_files/evaluator_files/binaries/build_config；每项保存绝对路径、SHA256 和来源身份。`baseline-summary.json` 保存按路径分开的命令、退出码、完成阶段、覆盖与指标，不含未经确认的通过阈值。

- [ ] **Step 1: 复核输入与历史协议，不运行算法。** MH 输入为 `/home/huminghao/data/euroc/MH_01_easy/mav0`：3682 条同步列表。鱼眼输入为 `/home/huminghao/vslam/learn_vslam/experiments/fisheye-merge-261031/tumvi-corridor4-exposure-adapter/input/mav0`：1927 条同步列表、左右均 equidistant、512×512、曝光时间戳匹配。逐条检查两侧图像存在，冻结列表/标定/曝光及全部图像内容哈希。不得重新转换 bag 或选择帧段。
- [ ] **Step 2: 冻结评价定义。** MH 使用当前 `scripts/evaluate_euroc.py` 与 `evaluate_euroc_distance.py`；鱼眼使用原实验 `segmented_evaluation/evaluate.py` 及它实际导入的两份脚本。鱼眼评价数据为原实验 `tumvi-corridor4-exposure-adapter/evaluation/mav0`，冻结 `state_groundtruth_estimate0/{data,coverage}.csv`。历史预期是 1052 个可评分时刻、928 个固定 1m 区间；新基线须复核，不能跨 GT 缺口插值。独立项目 XRobot 162733 的旧输入当前不可用，不将其列作本批可重跑数据。
- [ ] **Step 3: 记录 13 个 donor 文件的 git blob 和 SHA256。** 包括 polynomial_roots、sha256 闭包。记录当前编译器、CMakeCache、依赖和实际 CTest 列表；不得写入凭据或无关环境变量。
- [ ] **Step 4: 在两个未修改控制中构建。** 使用 git archive 将 `6e7fb28` 和 `8d4c80d` 分别解出到 `/tmp/vslam-unified-controls-261107/{rectified-source,raw-source}`；构建目录为同级 `rectified-build/raw-build`。先确认目录属于本任务且不存在未识别内容，不覆盖已有控制或结果。保存实际源文件、配置与二进制哈希，不得用旧二进制的历史分数替代新控制测量。

```bash
cmake -S /tmp/vslam-unified-controls-261107/rectified-source \
  -B /tmp/vslam-unified-controls-261107/rectified-build \
  -DCMAKE_BUILD_TYPE=Release -DVSLAM_BUILD_EXTRAS=ON
cmake --build /tmp/vslam-unified-controls-261107/rectified-build \
  --target vslam_keyframe_localization -j2
cmake -S /tmp/vslam-unified-controls-261107/raw-source \
  -B /tmp/vslam-unified-controls-261107/raw-build \
  -DCMAKE_BUILD_TYPE=Release -DVSLAM_BUILD_EXTRAS=ON
cmake --build /tmp/vslam-unified-controls-261107/raw-build \
  --target extra_manual_offline_integration_test -j2
```

预期两次构建退出 0、产物存在；记录实际依赖解析结果，raw 控制必须启用已验证的 FBoW 0.0.1，否则该冻结配置不能算可执行。
- [ ] **Step 5: 新测 MH 全序列一次。** 以下命令中的路径均为本任务创建的控制与新结果；从配置前后清单确认其余默认开关一致，保留本次控制作为 S1 比较对象。

```bash
/tmp/vslam-unified-controls-261107/rectified-build/extras/vslam_keyframe_localization \
  --euroc-dir /home/huminghao/data/euroc/MH_01_easy/mav0 \
  --output results/unified-system-refactor-261107/control-mh01 \
  --no-gui --features 1200 --keyframe-gap 5 --ba-window 10 \
  --ba-iterations 8 --global-iterations 30 \
  --frontend-threads 4 --backend-threads 2 --cv-threads 4 \
  --profile-frontend --record-online-odometry
```

- [ ] **Step 6: 新测原始鱼眼控制一次。** 使用来源 `8d4c80d` 的既有手动离线集成入口及 online-only 模式；它复现已测试过的原始鱼眼配置。以可用的 raw input 目录输入，GT 仅用于运行后的分段评价。QApplication 采用 `QT_QPA_PLATFORM=offscreen` 和权限 0700 的本任务 XDG_RUNTIME_DIR；这属于 GUI/offscreen 控制，不能把耗时冒充 headless CLI 成绩。执行与 MH 顺序进行，记录 `/usr/bin/time -v`、退出码及完整 argv。

```text
/tmp/vslam-unified-controls-261107/raw-build/test_bins/extra_manual_offline_integration_test
  /home/huminghao/vslam/learn_vslam/experiments/fisheye-merge-261031/tumvi-corridor4-exposure-adapter/input/mav0
  results/unified-system-refactor-261107/control-tumvi-corridor4
  1927
  /home/huminghao/vslam/catkin_monovo_ws/src/vo/vocab/orb_vocab.fbow
  online-only
```

- [ ] **Step 7: 分别评价并记录状态。** MH 对 online_odometry/progress/trajectory 分别调用两种原脚本，输出到新文件。原距离脚本自带 0.5%/0.001deg/m 历史门限，退出 1 要原样记录并判断是旧目标未达还是完整性失败，不能修改脚本或 `|| true` 静默吞掉。鱼眼运行分段脚本，`--output` 与 `--segments` 使用尚不存在的新路径；检查 1927/1927 轨迹和固定配对。其 online-only 控制允许 `online_completed=true, completed=false`，不能谎称最终离线优化完成。
- [ ] **Step 8: 汇总基线并列出待确认预算。** 记录完整性、RPE/ATE、在线与最终阶段、P50/P95/P99/max、反馈/队列及 CPU/RSS。当前观测缺少的端到端指标标记 unavailable，不用已有时间列冒充。控制失败如实保存，不截断计分、不调参重试；是否继续更改运行行为按已确认设计的基线节点决定。
- [ ] **Step 9: 保存本批记录并检查范围。** 首批几何/契约工作可继续；任何生产行为接纳需先有用户确认的冻结预算。所有数据集和外部历史目录仍只读，不给旧记录打补丁。

## Task 1: 移植公共相机模型及导数

**Files:**
- Create: `camera_model.{h,cpp}`、`pinhole_camera.{h,cpp}`、`fisheye/camera_model.{h,cpp}`、`polynomial_roots.h`
- Create: `tests/keyframe_camera_abstraction_test.cpp`、`tests/keyframe_fisheye_model_test.cpp`
- Modify: 三处 CMake 清单

**Interfaces:**
- Produces: `CameraProjection { kPinhole, kRadTan, kKannalaBrandt4 }`；`CameraCalibration { projection, int width, height; std::vector<double> intrinsics, distortion; }`。
- Produces: `std::shared_ptr<const CameraModel> MakeCameraModel(const CameraCalibration&)`；保留 donor 的 `width/height/theta_max`、`bool project(Vector3d,Vector2d&) const`、`bool unproject(Vector2d,Vector3d&) const`、`bool ProjectWithJacobian(Vector3d,Vector2d&,Matrix<double,2,3>&) const`、`CameraCalibration calibration() const`，输入均为 const reference。
- Produces: `PinholeCamera` 与 `fisheye::KannalaBrandt4`；保留 KB4 的 Params 和 `bool Project<T>(const T*, T*) const`，供既有导数测试使用。

- [ ] **Step 1: 先注册并编译新测试，确认缺失模型接口导致 RED。** 定向移植 donor 两份测试；camera abstraction 测试中的混合双目 Rig 部分及 rig include 留给 Task 2，使本任务只依赖模型即可独立通过。不抄 donor calibration reader 测试。核心断言保留：

```cpp
const auto point = Eigen::Vector3d(1, .2, -.3);
Check(kb.project(point, pixel) && kb.unproject(pixel, ray), "wide-angle ray");
Check((ray - point.normalized()).norm() < 1e-10, "ray round-trip");
Check(!pin.project(Eigen::Vector3d(0, 0, -1), pixel), "pinhole domain");
// Each axis uses an independent central difference at +/-1e-6.
Check((central_difference - jacobian.col(axis)).norm() < 1e-4, "Jacobian");
```

- [ ] **Step 2: 定向移植实现闭包。** polynomial_roots 同时被 RadTan 与 KB4 使用；保留工厂校验、模型折叠域及有效负 z 方向的既有行为。移植记录标出必要 include/风格适配，不混入算法门限变化。
- [ ] **Step 3: 配置、format、format-check、编译并运行两项测试。** 每个新测试既需要 `vslam_test` 又需要 `add_test`；后者不会由 helper 自动注册。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DVSLAM_BUILD_EXTRAS=ON \
  -DVSLAM_EUROC_MAV0_DIR=/home/huminghao/data/euroc/MH_01_easy/mav0
cmake --build build --target format
cmake --build build --target format-check
cmake --build build --target extra_camera_abstraction_test extra_fisheye_model_test -j2
cmake -E chdir build ctest -R '^(extra_camera_abstraction|extra_fisheye_model)$' --output-on-failure
```

预期：两个 CTest 均实际执行且失败数 0。补齐 NaN/Inf、零向量、正光轴导数、负光轴拒绝、重根边界和 donor RadTan 折叠域断言。
- [ ] **Step 4: 审核并 checkpoint。** 仅纳入本任务文件和对应 CMake 行，消息 `feat: add shared pinhole and fisheye camera models`。

## Task 2: 移植一般双目 Rig

**Files:** Create `stereo_camera_rig.{h,cpp}`、`tests/keyframe_fisheye_rig_test.cpp`；Modify 三处 CMake 清单。

**Interfaces:**
- Consumes: Task 1 的 `shared_ptr<const CameraModel>`。
- Produces: donor `StereoCameraRig(left,right,const Matrix3d& right_from_left_rotation,const Vector3d& right_from_left_translation)`；`left/right/rotation/translation/baseline` getters；`ProjectLeft/Right`、`UnprojectLeft/Right`、`EpipolarResidual`、`Triangulate` 保留 donor 签名。
- Contract: ProjectRight 输入为左相机坐标；Triangulate 的范围为沿单位视线的米制 range，非固定 z-depth。

- [ ] **Step 1: 写并注册 RED 测试。** 适配 donor rig 测试，并接入 donor camera abstraction 中的针孔/鱼眼混合 Rig 用例，直接 include 公共 rig；不移植只有别名的 `fisheye/stereo_rig.{h,cpp}`。用 `R=AngleAxis(.12,UnitY)`、`t=(-.2,.03,.01)` 及左右不同内参投影 `(2,.2,-.4)`；要求重建误差 `<1e-8`、极线误差 `<1e-12`；平行射线、反向解和零 range 必须拒绝。
- [ ] **Step 2: 移植 Rig 实现。** 保留 `R*p+t` 方向及 3.5px 双侧重投影验证；将仅适用于鱼眼的类注释改为一般相机，不改变数学。
- [ ] **Step 3: format→format-check→build→CTest。** 构建 `extra_fisheye_rig_test`；执行 `cmake -E chdir build ctest -R '^(extra_camera_abstraction|extra_fisheye_model|extra_fisheye_rig)$' --output-on-failure`。短基线 `t=(-.045,.002,.001)`、左右噪声 `(.3,-.4)` / `(-.3,.4)` 仍需有可用正 range 解，20px 错配拒绝。
- [ ] **Step 4: 审核并 checkpoint。** 消息 `feat: add camera-model-aware stereo rig geometry`。

## Task 3: 不可变双目上下文与标定身份

**Files:** Create `stereo_model_context.{h,cpp}`、`sha256.{h,cpp}`、`tests/keyframe_stereo_model_context_test.cpp`；Modify 三处 CMake 清单。

**Interfaces:**
- Consumes: Task 1/2 及当前 `keyframe::Camera`。
- Produces: donor `StereoModelContext(left_calibration,right_calibration,T_body_left,T_body_right)`；兼容 ctor `StereoModelContext(const Camera&,int width,int height)`；`FromCanonicalRecord(const std::string&)`；`rig/nominalCamera/bodyFromLeft/bodyFromRight/canonicalRecord/fingerprint/legacyCompatible` getters。
- Produces: `std::string Sha256Bytes(const std::string&)`、`std::string Sha256File(const std::filesystem::path&)`。

- [ ] **Step 1: 写 RED 测试。** 注册 `extra_stereo_model_context`，直接核查下列断言，和等价零 RadTan 归一化、外参/参数变化的 fingerprint 区分。

```cpp
Check((context.rig().translation() - expected_right_from_left).norm() < 1e-12,
      "transform direction");
Check(context.bodyFromLeft().isApprox(body_from_left, 1e-12), "body extrinsic");
Check(restored->canonicalRecord() == context.canonicalRecord(), "canonical round-trip");
Check(restored->fingerprint() == context.fingerprint(), "stable identity");
Check(Sha256Bytes("abc") ==
          "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
      "known digest");
```

- [ ] **Step 2: 移植 context 和 SHA 闭包。** 为 sha256.cpp 显式 include iterator，局部 RotateRight 保持内部链接；不顺手替换现有回环内部摘要。真实 reader 后续使用完整外参 ctor，兼容 ctor 的 I/Trans(baseline) 仅用于合成 legacy 场景，不能冒充真实 body 外参。
- [ ] **Step 3: 补齐错误与身份测试。** 非有限/非刚体 SE3、截断/尾随/非 canonical 记录拒绝；空串/百万 a 的已知摘要分别为 `e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855` / `cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0`。类型留在 keyframe 命名空间，禁止公共头添加 using namespace；完整 executable 的后续构建保护 legacy 同名全局类型。
- [ ] **Step 4: format→format-check→build→CTest。** 构建 `extra_stereo_model_context_test`，运行新增四项模型/Rig/context 测试，必须实际枚举 4 项且无失败。
- [ ] **Step 5: 审核并 checkpoint。** 消息 `feat: add immutable stereo calibration contexts`。

## Task 4: 图像坐标域与源映射契约

**Files:** Create `image_geometry.{h,cpp}`、`tests/keyframe_image_geometry_test.cpp`；Modify 三处 CMake 清单。

**Interfaces:**
- Consumes: CameraModel、Sha256Bytes；不 include euroc.h，不引入可变 cv::Mat remap 对象。
- Produces: 下述明确接口，所有 getter 只读。CalibrationVersion 是源上下文指纹，working_calibration_version 是工作上下文指纹；完整 id 还覆盖校正关系。

```cpp
using CameraId = std::uint32_t;
enum class MeasurementDomain { kRawSensorPixel, kRectifiedPixel };
struct ImageGeometrySpec {
  CameraId camera_id, source_camera_id;
  MeasurementDomain domain;
  std::shared_ptr<const CameraModel> source_model, working_model;
  Eigen::Matrix3d source_from_working_rotation;
  std::string calibration_version, working_calibration_version;
  std::string processing_version;
};
class ImageGeometry {
 public:
  explicit ImageGeometry(ImageGeometrySpec spec);
  CameraId cameraId() const;
  CameraId sourceCameraId() const;
  MeasurementDomain domain() const;
  int width() const;
  int height() const;
  const std::string& calibrationVersion() const;
  const std::string& workingCalibrationVersion() const;
  const std::string& id() const;
  bool ToSourcePixel(const Eigen::Vector2d& working_pixel,
                     Eigen::Vector2d& derived_source_pixel) const;
};
```

- [ ] **Step 1: 写 RED 测试并注册 extra_image_geometry。** 证明 raw 模式同 ID、同模型、I 旋转的映射为身份；rectified 模式不同 ID、非零旋转的映射与 OpenCV 的 undistort/rectify 往返相符，误差 `<1e-6`。null 模型、非刚体旋转、空版本、raw 身份不一致必须拒绝。
- [ ] **Step 2: 实现不可变值语义及身份。** 构造时校验输入，存私有副本、共享 const 模型。raw 要求同源/工作 ID、版本和模型标定及 I 旋转；rectified 要求工作 ID 不等于源 ID、工作模型为无畸变针孔。对 R 采用有限、正交及 det=1 的 `1e-8` 检查。完整 id 为 `image-geometry-v1` 有版本的 SHA256，覆盖域、两个 ID、两个标定版本、两个模型的完整 calibration 记录、R 和 processing_version；字符串长度前缀，classic locale/17位浮点，-0规范为0。
- [ ] **Step 3: 实现 ToSourcePixel。** 工作模型反投影→source_from_working_rotation→源模型投影；有效 raw 模式是身份关系。对工作/结果像素要求有限且在各自图像范围内，失败返回 false。结果在方法注释中明确定义为派生坐标，不能作为第二个独立测量重复使用。
- [ ] **Step 4: 补齐映射身份测试并验证。** 相同 spec 得相同 id；改变源畸变/源标定指纹、工作指纹、旋转或 processing_version 必须改变 id，即使工作针孔内参未变。测试图像边缘映射出源范围、NaN/Inf 输入和无效反投影。format/check 后构建并执行 `extra_image_geometry` 与 Task 1～3 测试。
- [ ] **Step 5: 审核并 checkpoint。** 消息 `feat: describe raw and rectified image geometry`。

## Task 5: 当前 reader 发布物理和虚拟上下文

**Files:** Modify `euroc.h:104-131`、`euroc_reader.cpp:94-159`、`tests/keyframe_calibration_test.cpp`；新增头文件如前述均已登记格式化。

**Interfaces:**
- Consumes: Task 1～4。
- Produces: `EurocReader::physicalModel() const` 与 `rectifiedModel() const` 返回 `const std::shared_ptr<const StereoModelContext>&`；`leftGeometry()/rightGeometry() const` 返回 `const ImageGeometry&`。
- Compatibility: `camera()/rectification()/body_from_camera()/Read()/timestamps()` 保持原签名和语义。euroc.h 仅 forward-declare 新类并持有 shared_ptr<const>，getter 实现在 cpp，避免 context→euroc 的 include cycle。

- [ ] **Step 1: 扩展当前校准测试，先确认新 getter 不存在导致 RED。** 不覆盖现有测试：保留两种模型 metric baseline、同行和视差符号断言，以及 mixed-model 显式拒绝。增加真实非零 body 外参、非单位左右相对旋转的 fixture。
- [ ] **Step 2: 构造两个上下文。** 当前 ReadCalibration 解析结果转为物理 CameraCalibration；保持原 OpenCV 校正调用和 Camera 赋值表达式不变。以 p0/p1 的各自内参和无畸变构造虚拟模型；完整虚拟外参按下式计算，使用 full context ctor，传真实尺寸。

```text
T_B_V0 = T_B_C0 * blockdiag(R0.transpose(), 1)
T_B_V1 = T_B_C1 * blockdiag(R1.transpose(), 1)
T_V1_V0 = inverse(T_B_V1) * T_B_V0
```

新 context 经逆/范数计算的 baseline 只要求几何一致 `1e-10`；旧 reader.camera_ 继续从原 p0/p1 取值，禁止以新 norm 回写。body_from_camera() 仍返回物理左相机 T_B_C0。
- [ ] **Step 3: 构造 ImageGeometry。** 本会话物理左右 ID=0/1、虚拟左右 ID=2/3；域为 kRectifiedPixel，source_from_working_rotation 分别为 R0ᵀ/R1ᵀ。processing_version 明确包含 OpenCV 版本及现有 rectification flags、map 类型、INTER_LINEAR 与输出尺寸。额外发布上下文不改 Read() 的 imread/remap 路径。
- [ ] **Step 4: 验证真实图像处理而非只验证公式。** 当前 fixture 增加确定性 8bit 灰度图，用原 OpenCV 标定和参数生成参考校正图，调用 reader.Read(0) 后两侧像素必须完全相同；物理/虚拟模型投影和 ToSourcePixel 再与独立 OpenCV 投影/反畸变关系对照。保持当前 reader 原有输入类型策略，不引入 donor 16bit/曝光处理。
- [ ] **Step 5: 验证身份与兼容边界。** 两 reader 对同标定得到同 id；改源畸变但虚拟内参恰好相同也必须改变处理身份；新旧 Camera 参数不回写；原 cal test mixed rejection 保留。新工厂拒绝的非法/非物理标定属于明确校验，不扩大为对已支持标定行为等价的无条件承诺。
- [ ] **Step 6: format→format-check→完整编译→相关测试。** 执行 `cmake --build build -j2`，然后：

```bash
cmake -E chdir build ctest -R '^(extra_camera_abstraction|extra_fisheye_model|extra_fisheye_rig|extra_stereo_model_context|extra_image_geometry|extra_camera_models|extra_stereo_geometry|extra_runtime_model|extra_runtime_controls|extra_runtime_evaluation|extra_temporal_cycle|extra_temporal_cycle_pipeline)$' --output-on-failure
```

先用 `cmake -E chdir build ctest -N -R ...` 核对实际注册名称，不能将匹配 0 项当通过。S1 不修改任何生产因子、PhotometricBundle、后台 BA 或回环行为。
- [ ] **Step 7: 审核并 checkpoint。** 消息 `refactor: expose calibrated geometry from rectified reader`。

## Task 6: S1 验证、报告与 S2 交接

**Files:** Create `experiments/unified-system-refactor-261107/s1-results.md`；Modify 本批进度、来源适配清单及计划。

**Interfaces:** Consumes Task 0 基线与 Task 1～5；Produces S1 明确接纳状态、实际文件/行数、完整验证证据，以及 S2 所需接口清单。

- [ ] **Step 1: 检查补丁边界。** 生产改动只能是 13 个 donor 模块、ImageGeometry 和 reader 的额外上下文；必要测试/构建随之变化。明确导数桥、原始 reader/前端、观测因子切换及唯一地图写入者尚未实施，避免将 S1 宣称为整个系统重构完成。
- [ ] **Step 2: 最终 format→format-check→build→完整 CTest。** 保存实际测试集合、输出、退出码和时长；不复用历史 112/139 等计数。完整回归有失败必须解决或明确报告，不能静默忽略。
- [ ] **Step 3: S1 MH 全序列复测。** 用 Task 0 完全相同的命令、输入与配置，仅换为本分支新二进制及新的输出目录 `results/unified-system-refactor-261107/s1-mh01`。分别记录在线/最终精度、覆盖及运行资源；判断按已冻结预算，不自行以“只是接口改动”推定等价。
- [ ] **Step 4: 鱼眼阶段报告诚实分层。** S1 执行模型/Rig/原始域映射测试，并保留 Task 0 的 1927 帧 raw control 基线。当前交付分支尚未接入原始鱼眼生产前端，因此本阶段不把“当前 reader 校正后跑通鱼眼”当原始鱼眼候选；原始鱼眼控制—候选全序列配对属于 S2。
- [ ] **Step 5: 写结果和失败原因。** 列出使用技能、各项指标及适用范围、失败/未执行项目、来源适配、是否满足用户预算。没有新优化因素时不虚构性能改善或失败实验；S1 通过后再为 S2 编写独立计划。
- [ ] **Step 6: 最终范围审阅并 checkpoint。** 仅提交本批确需版本化的源码、测试、清单和摘要；生成二进制、轨迹、数据及临时源码不进提交。未经授权不 push。

## 自审与执行交接

本计划只覆盖设计 S0/S1：模型/导数→Rig→标定上下文→工作图像身份→reader 接入，依赖顺序明确。S2 的原始前端/因子接入、S3 地图拥有权、S4 异步协议、S5 完整无 GUI 构建和交付另列计划，不遗漏成隐含“已完成”。

自审检查：每个新模块有定义的公共签名和对应测试；五项 Review Focus 均有明确任务；测试 target 与 CTest 名称分别注册；来源 reader/test 的相反契约未被移植。预算和真实控制失败的处理遵循已批准设计，不能由实施者事后选择门限。

用户已确认本计划，按既定 implementer 委派策略和 subagent-driven-development 逐任务实施。执行前已核实本机 CMake/CTest 为 3.16.3，所有 CTest 命令改用 `cmake -E chdir build ctest`；本机不支持 `ctest --test-dir`，不能将其在根目录枚举 0 项当作通过。

执行中用户进一步明确：功能完成优先，不对耗时和精度设置过度考核。此前待确认的数值预算已撤回；S1 以接口/几何契约、完整运行、编译和回归测试验收，精度与资源数据只记录，不以其阻塞交付或追加调参实验。

执行适配：完整 CTest 已包含 MH_01 的3682帧CLI和评价。按用户功能优先要求，最终修复后的完整套件复用该运行作为 S1 候选证据，不另加 profile/online 记录配对基准；核心求解配置仍为默认1200/5/10/8/30、线程4/2/4。不作受控性能或在线精度等价承诺。

执行完成记录：S0～S1全部任务已按上述执行适配完成；最终format/check/full build和148/148CTest通过，MH_01有效3682/3682。Git checkpoint以工作区文件快照和来源清单替代，保留未提交结果；不标记为已创建提交。
