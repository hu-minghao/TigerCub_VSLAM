# Observation Coordinate and Noise Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Publish traceable coordinate uncertainty and use configured pixel covariance in production visual optimization and statistical gates.

**Architecture:** Immutable session noise shared by publisher/factory. Existing matching coordinates remain authoritative; fresh descriptors derive source/bearing information. A linear whitening adapter wraps existing costs; production gates use their joint squared normalized residual.

**Tech Stack:** C++17, Eigen, Ceres, existing OpenCV/CMake, no new dependencies.

**Spec:** docs/superpowers/specs/2026-11-08-observation-noise-design.md

## Global Constraints
- C++17, no new dependencies, functional cpp <500 lines.
- Preserve Observation aggregate layout, identity/idempotence, geometry/session rejection, and unbound legacy factory behavior.
- Patch weight is sqrt information, applied once. Effective covariance = base covariance / weight².
- Rectified right U uses marginal variance; mono DOF2, rectified stereo DOF3, raw stereo DOF4.
- Never introduce a fisheye rectification branch or derived-coordinate independent residual.
- Format then format-check then build -j2 then relevant tests; final full CTest via cmake -E chdir build ctest --output-on-failure.
- Do not commit or push this implementation automatically; preserve the authorized stage commit 543dc5a.

## Review Focus
- Pixel/weight edits after stamping refresh derivatives without changing measurement identity (Task1 test).
- Missing right v cannot produce a complete derived source pixel, and rectified supplied v remains unused by cost (Tasks1/2).
- Correlation whitening orientation, one application of patch weight, actual effective DOF (Task2).
- Async job owns immutable noise; foreign noise contexts rejected atomically (Tasks1/2).
- Mapping failure does not invalidate a valid matching-domain observation; invalid runtime config fails before I/O (Tasks1/2).

### Task 1: Noise context and fresh coordinate descriptors

**Files:** Create src/extras/vslam_keyframe_localization/observation_noise.h/.cpp; modify image_geometry.h/.cpp, observation_contract.h/.cpp; add tests/keyframe_observation_noise_test.cpp and extend geometry/contract tests or keep new focused test; register all paths in CMakeLists.txt, cmake/Extras.cmake, tests/CMakeLists.txt.

**Interfaces:**
- `struct PixelNoiseConfig { double sigma_u=1, sigma_v=1, correlation=0; };`
- `struct StereoNoiseConfig { PixelNoiseConfig left, right; double inlier_confidence=.95; };`
- `class ObservationNoise` constructor `(StereoNoiseConfig config, std::string coordinate_domain)`; const accessors `config()`, `domain()`, `version()`, `BaseCovariance(bool right)` and `Whitening(bool right)` returning const Matrix2d&, `ChiSquareThreshold(int dof)` returning double (2/3/4 only). Validate all finite, positive sigmas, abs(rho)<1, confidence in (0,1), actual covariance/whitening finite SPD. Allowed domains raw_sensor_pixel and rectified_pixel. Cache thresholds using analytic chi² CDF inversion/bisection; 95% reference 5.9914645471/7.8147279033/9.4877290368. Reject unsupported dof.
- `DefaultObservationNoise(bool raw)` returns shared_ptr<const ObservationNoise>, singleton per domain for backward-compatible default publisher/factory construction.
- Append shared_ptr<const ObservationNoise> noise to ObservationBinding. Publisher constructor adds optional final noise argument default {}; resolve singleton by geometry domain, reject mismatch. Batch Stamp rejects foreign noise pointer and preserves existing ids/pointer semantics. New binding captures noise.
- Add `ImageGeometry::WorkingBearingWithJacobian(pixel, bearing, Matrix<double,3,2>&)` and `ToSourcePixelWithJacobian(pixel, source, Matrix2d&)` bool methods. Existing ToSourcePixel unchanged semantic; analytic tangent-space inverse, finite/rank checks, source J chain. Raw source J exactly I. Do not change camera model virtual interface.
- CameraPixelMeasurement appends `factor_components` mask, optional Matrix2d `covariance` for complete measured 2D pixels, double `u_variance`, optional `SourcePixelEstimate source`, optional `BearingEstimate bearing`. SourcePixelEstimate fields pixel, jacobian, covariance, calibration_version, provenance enum kRawIdentity/kDerivedFromWorking. BearingEstimate fields direction, jacobian, covariance. All covariances are effective including patch weight; matrices initialized safely. For U-only no full covariance/source/bearing. factor_components is1 for rectified right,3 otherwise. StereoMeasurementGroup appends effective_dof, noise context's version replaces old literal.
- Fresh DescribeObservation computes metadata from current mutable pixels/weight. Missing/failed derived mapping leaves optional empty, never throws solely on source-map failure. Binding noise required for publisher-generated records; compatibility for hand-created older null bindings may reject clearly (no repository call sites outside publisher expected).

- [x] Write focused tests for invalid sigma/rho/confidence/domains, 95% quantiles and other confidence monotonicity, correlated whitening identity, stable version/config differences; source/bearing derivatives vs finite differences, rank2 covariance, raw boundary identity; descriptor pixel/weight mutation freshness, mono downgrade/U-only masks, foreign noise context whole-batch rejection.
- [x] Run new tests RED (build failure for absent interface acceptable; record expected failure).
- [x] Implement the interfaces, keeping expensive descriptor construction outside optimization validation where possible. No changes to factor production behavior in this task.
- [x] Run format, format-check, build -j2, new and existing extra_image_geometry/extra_observation_contract/extra_model_factors/extra_model_optimizer.
- [x] Write task report under experiments/observation-noise-261108/task-1-report.md with exact commands/results, files, concerns; no commit. Return short status.

### Task 2: Whitened factors, statistical gates, and production configuration

**Files:** stereo_factor_factory.h/.cpp plus a focused whitening adapter source/header if needed; euroc.h, euroc_cli.cpp, stereo_pipeline_config.cpp, euroc_pipeline.cpp, stereo_joint.h/.cpp, stereo_run_summary.cpp; tests/keyframe_observation_noise_factors_test.cpp and model optimizer/config integration tests; registration CMake files and relevant run docs.

**Interfaces:** Consume Task1 exact interfaces. `StereoConfig` adds `StereoNoiseConfig pixel_noise`; include observation_noise.h (must not introduce euroc include cycle). Factory constructor adds fourth optional shared_ptr<const ObservationNoise> noise={}, resolves default per domain when bound, rejects domain mismatch; validates binding noise POINTER identity. Keep old constructor calls source compatible.

- [x] Write/run RED tests: sigma2 residual half, squared norm quarter, anisotropic correlated independent oracle, weight once, null/partial Jacobian requests, finite-difference Jacobians; DOF2/3/4 gates just below/above thresholds using bound records; default unbound legacy remains byte-numerically equivalent.
- [x] Implement generic linear cost wrapper owning inner cost; set matching parameter sizes, W on residuals and all requested Jacobian blocks. Inner cost already includes weight. Raw4 W blockdiag(leftW,rightW); rawmono2 leftW; rectified3 leftW and scalar1/sigma_right_u (dummy mono third row unchanged). No copied source residuals.
- [x] Bound Inlier checks Valid and joint squared whitened residual vs cached chi² threshold for effective_dof; avoid calculating coordinate descriptors per cost/gate validation (use lightweight identity/measurement checks). Document threshold only used by unbound legacy path. Use pose angle-axis conversion or direct residual projection with same noise math; reject nonfinite residuals.
- [x] Production constructs one noise context from config and mode, passes same pointer publisher/factory. Inject factory into JointStereoOptimizer (default absent preserves duplicate legacy path/old gates); bound path costs and pruning use factory. Keep pipeline cpp under500 lines by extracting helper if necessary.
- [x] Add CLI flags --left-pixel-noise SU SV RHO, --right-pixel-noise SU SV RHO, --inlier-confidence P; central ValidateStereoPipelineConfig instantiates/validates noise before dataset I/O. --visual-sigma remains unchanged.
- [x] Manifest records noise version, configuration/covariances, confidence, stage scope (pose/window/joint), exclusions (RANSAC seed, IMU, photometric, loop-specific); ensure JSON finite/precise/locale independent. Archive format unchanged. Update run docs explaining units and derived coordinates.
- [x] Integration tests exercise actual pose optimization effect and synchronous plus actual async worker keep masks with noise changes on raw and rectified branches, and bound joint injection. Test invalid direct runtime config before I/O and new CLI parsing/help. Keep tests deterministic without broadening runtime/precision gates.
- [x] Run format, format-check, build -j2 and relevant tests, report exact evidence in task-2-report.md; no commit.

### Task 3: Whole review and functional acceptance

- [x] Independently review full diff against spec, covariance mathematics, missing components, and production solver paths; fix material findings with covering tests.
- [x] Run final format, format-check, build -j2, full CTest. Do not repeat unchanged tests after results pass unless new changes justify it.
- [x] Full MH_01 and raw fisheye functional runs in fresh results/observation-noise-261108 paths; verify exit codes/frame coverage/finite trajectories/manifests; use nondefault noise in at least bounded real-data smoke and default full runs. Record runtime/accuracy descriptively, never weaken test expectations.
- [x] Update experiment task_plan/findings/progress/results with evidence and final status; report stage commit543dc5a and working implementation status, skills, expected RED experiments and limitations.
