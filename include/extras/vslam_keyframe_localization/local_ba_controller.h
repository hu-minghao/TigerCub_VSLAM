#ifndef VSLAM_KEYFRAME_LOCAL_BA_CONTROLLER_H_
#define VSLAM_KEYFRAME_LOCAL_BA_CONTROLLER_H_

#include <filesystem>
#include <functional>
#include <memory>
#include <optional>

#include "extras/vslam_keyframe_localization/backend_load.h"
#include "extras/vslam_keyframe_localization/euroc.h"
#include "extras/vslam_keyframe_localization/local_ba_scheduler.h"

namespace keyframe {
class BundleWorker;
class FrontendTelemetry;
class JointStereoOptimizer;
class LocalMappingBackend;
struct PipelineHooks;
struct BundleSubmitMetrics;
struct StereoFactorFactory;

// M4d single local-BA scheduling owner. It selects background tagged BA,
// deferred scheduling, or bounded inline BA from configuration; callers never
// choose or hold the underlying scheduler.
class LocalBaController {
 public:
  LocalBaController(Camera camera, const StereoConfig& config,
                    std::shared_ptr<const StereoFactorFactory> factory,
                    std::filesystem::path output);
  // Non-owning adapter for tests that drive the underlying scheduler directly.
  LocalBaController(BundleWorker* worker, LocalBaScheduler* scheduler);
  ~LocalBaController();
  LocalBaController(const LocalBaController&) = delete;
  LocalBaController& operator=(const LocalBaController&) = delete;

  bool background() const { return worker_ != nullptr; }
  bool scheduled() const { return scheduler_ != nullptr; }
  std::optional<BundleLoadSnapshot> Load() const;
  void WaitUntilIdle();
  BundleSubmitMetrics ApplyFeedback(LocalMappingBackend& backend,
                                    bool finish = false);
  BundleSubmitMetrics Drain(LocalMappingBackend& backend);
  void ApplyBoundary(LocalMappingBackend& backend, int frame,
                     FrontendTelemetry& telemetry);
  void ScheduleKeyframe(LocalMappingBackend& backend,
                        StereoOptimizer& optimizer,
                        JointStereoOptimizer& joint_optimizer,
                        const StereoConfig& config, const PipelineHooks& hooks,
                        bool keyframe, int frame, FrontendTelemetry& telemetry);
  void Finish(LocalMappingBackend& backend,
              const std::function<void()>& cancel_checkpoint,
              FrontendTelemetry& telemetry);
  void Flush();
  LocalBaScheduleStatistics Statistics() const;
  void CancelPending(const std::string& reason);

 private:
  std::unique_ptr<BundleWorker> owned_worker_;
  std::unique_ptr<LocalBaScheduler> owned_scheduler_;
  BundleWorker* worker_ = nullptr;
  LocalBaScheduler* scheduler_ = nullptr;
};
}  // namespace keyframe
#endif  // VSLAM_KEYFRAME_LOCAL_BA_CONTROLLER_H_
