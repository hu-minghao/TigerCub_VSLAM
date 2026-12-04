#ifndef VSLAM_EXTRAS_RUNTIME_DATA_H_
#define VSLAM_EXTRAS_RUNTIME_DATA_H_

#include <deque>
#include <functional>
#include <memory>
#include <optional>
#include <unordered_map>
#include <utility>

#include "extras/vslam_keyframe_localization/euroc.h"
#include "extras/vslam_keyframe_localization/landmark_manager.h"
#include "extras/vslam_keyframe_localization/loop_event.h"
#include "extras/vslam_keyframe_localization/mapping_correction.h"
#include "extras/vslam_keyframe_localization/online_odometry.h"
#include "extras/vslam_keyframe_localization/tracking_result.h"

namespace keyframe {
struct MapBundle;
struct KeyframeEvent;
enum class FinalLoopStatus {
  kPending,
  kUnavailable,
  kNoNewLoop,
  kRejected,
  kCommitted
};
struct TrajectoryErrorSummary {
  std::optional<double> ate_cm, translation_cm, rotation_deg;
};
struct FinalLoopComparison {
  FinalLoopStatus status = FinalLoopStatus::kPending;
  TrajectoryErrorSummary before, after;
};
struct RuntimeBackendDiagnostics {
  double snapshot_wait_ms = 0, commit_wait_ms = 0;
  std::optional<BackendLoadFeedback> local_ba;
};
struct FrameDiagnostics {
  PoseDiagnostics pose;
  std::vector<Observation> candidates, accepted;
  int new_points = 0;
  double milliseconds = 0;
  MappingCorrection correction;
  std::optional<OnlinePoseSample> online_pose = std::nullopt;
  TrackingState tracking_state = TrackingState::kLost;
  TrackingQuality tracking_quality;
  bool relocalized = false;
  std::string tracking_reason;
  std::optional<RuntimeBackendDiagnostics> backend;
};
// Callbacks execute on the processing thread. References are valid only during
// the call. No ground truth, widget or display buffer enters the estimator.
struct PipelineHooks {
  std::function<void(const EurocReader&, int)> started;
  std::function<void()> before_frame, cancel_checkpoint,
      optimization_checkpoint;
  std::function<void(const std::function<void()>&)> before_frame_capture;
  std::function<void(const StereoImages&, const std::vector<StereoFrame>&,
                     const std::vector<Landmark>&, const std::vector<int>&,
                     const FrameDiagnostics&)>
      frame;
  std::function<void(const std::string&, int, int)> stage;
  std::function<void(const LoopEvent&)> loop;
  std::function<void(const std::vector<StereoFrame>&,
                     const std::vector<Landmark>&, const std::vector<int>&)>
      finished;
  std::function<void(std::shared_ptr<const MapBundle>)> map_ready;
  // Synchronous early tracking result. Copy for use after the callback returns.
  std::function<void(const TrackingResult&)> tracking;
  std::function<void(const KeyframeEvent&)> keyframe;
  std::function<void(std::vector<LandmarkDisplaySample>)> landmark_display;
  std::function<void(FinalLoopStatus, const std::vector<StereoFrame>&,
                     const std::vector<StereoFrame>&)>
      final_loop_comparison;
};
void ProcessEuroc(const std::filesystem::path& dataset,
                  const std::filesystem::path& output,
                  const StereoConfig& config, const PipelineHooks& hooks = {});
struct RuntimePose {
  int64_t timestamp = 0;
  CameraPose pose;
  bool keyframe = false;
  int frame = -1;
};
struct RuntimeMotion {
  bool pose_valid = false, interval_valid = false;
  Vector3 position = Vector3::Zero(), rpy_degrees = Vector3::Zero();
  double path_m = 0, displacement_m = 0, rotation_degrees = 0;
  double speed_mps = 0;
};
// Physical cam0 in the estimated map. The interval uses image timestamps.
RuntimeMotion SummarizeMotion(const std::vector<RuntimePose>& trajectory);
// Read-only data association derived from shared map points. Frame IDs refer to
// StereoFrame::id so the view can resolve positions from the displayed
// trajectory. Current edges start at the newest frame and end at a keyframe.
struct RuntimeAssociationEdge {
  int from = -1;
  int to = -1;
  int shared = 0;
};
struct RuntimeAssociations {
  std::vector<RuntimeAssociationEdge> keyframe_edges;
  std::vector<RuntimeAssociationEdge> current_edges;
  int keyframe_nodes = 0;
  int current_links = 0;
  int max_shared = 0;
};
RuntimeAssociations BuildRuntimeAssociations(
    const std::vector<StereoFrame>& frames, const std::vector<int>& keyframes,
    size_t max_keyframes = 200, size_t max_edges = 2500,
    size_t max_shared_per_point = 12, size_t max_edges_per_node = 6);
// Latest verified loop with the two left images and their inlier pixel pairs.
struct RuntimeLoopMatch {
  int reference = -1, current = -1;
  cv::Mat reference_image, current_image;
  std::vector<LoopMatchPixel> matches;
  bool valid = false;
};
enum class FeatureState { kTracked, kNew, kRejected, kLost };
struct RuntimeFeature {
  int id = -1;
  cv::Point2f pixel, right;
  bool stereo = false;
  double age_seconds = 0;
  FeatureState state = FeatureState::kTracked;
  std::vector<cv::Point2f> tail;
};
struct PlotSample {
  double seconds = 0, value = 0;
};
struct RuntimeMetrics {
  double translation_cm = 0, rotation_deg = 0, ate_cm = 0;
  int covered = 0, pairs = 0;
  bool ate_valid = false;
  std::vector<Vector3> truth;  // Aligned into the estimated map; display only.
  std::vector<PlotSample> translation_errors, rotation_errors;
  std::vector<PlotSample> translation_rmse, rotation_rmse, ate;
  std::string truth_status;
};
enum class LandmarkObservationRole { kMapOnly, kCurrentMono, kCurrentStereo };
struct RuntimeLandmark {
  Vector3 position;
  std::optional<LandmarkState> state;
  LandmarkObservationRole role;
};
struct RuntimeSnapshot {
  int generation = 0, frame = -1, total = 0, input_total = 0, keyframes = 0,
      landmarks = 0;
  int observations = 0, stereo_matches = 0, new_points = 0, tracked = 0;
  PoseDiagnostics pose;
  TrackingState tracking_state = TrackingState::kLost;
  TrackingQuality tracking_quality;
  bool relocalized = false;
  std::string tracking_reason;
  RuntimeAssociations associations;
  int stage_progress = 0, stage_total = 0;
  int64_t timestamp = 0;
  double seconds = 0, frame_ms = 0, compute_fps = 0;
  std::string phase = "ready", tracking_status;
  bool final = false;
  StereoImages images;
  std::vector<RuntimeFeature> features;
  std::vector<RuntimePose> trajectory, before_refinement;
  std::vector<std::pair<int, int>> loop_edges;
  MappingCorrection correction;
  std::optional<RuntimeBackendDiagnostics> backend;
  // Retained as the last online sample after final batch refinement.
  std::optional<OnlinePoseSample> online_pose = std::nullopt;
  LoopEvent latest_loop;
  int accepted_loops = 0;
  std::vector<LoopEvent> loop_history;
  RuntimeLoopMatch loop_match;
  std::vector<RuntimeLandmark> map;
  FinalLoopComparison final_loop_comparison;
  RuntimeMetrics metrics;
  RuntimeMotion motion;
  std::vector<PlotSample> frame_times, inlier_rates;
  StereoImageMode image_mode = StereoImageMode::kRectified;
};
class FeatureHistory {
 public:
  std::vector<RuntimeFeature> Update(const StereoFrame& frame,
                                     const FrameDiagnostics& diagnostics);

 private:
  struct Track {
    int frame = -1;
    int64_t first = 0;
    std::deque<cv::Point2f> tail;
  };
  std::unordered_map<int, Track> tracks_;
};
class RuntimeEvaluator;
class RuntimeRecorder {
 public:
  explicit RuntimeRecorder(const std::filesystem::path& dataset);
  ~RuntimeRecorder();
  void Start(const EurocReader& reader, int count);
  std::shared_ptr<RuntimeSnapshot> Frame(
      const StereoImages& images, const std::vector<StereoFrame>& frames,
      const std::vector<Landmark>& points, const std::vector<int>& keyframes,
      const FrameDiagnostics& diagnostics,
      const std::vector<LandmarkDisplaySample>& display = {});
  std::shared_ptr<RuntimeSnapshot> Finish(
      const std::vector<StereoFrame>& frames,
      const std::vector<Landmark>& points, const std::vector<int>& keyframes,
      const std::vector<LandmarkDisplaySample>& display = {});
  void RecordFinalLoopComparison(FinalLoopStatus status,
                                 const std::vector<StereoFrame>& before,
                                 const std::vector<StereoFrame>& after);
  std::shared_ptr<RuntimeSnapshot> Loop(const LoopEvent& event);

 private:
  void Geometry(RuntimeSnapshot& snapshot,
                const std::vector<StereoFrame>& frames,
                const std::vector<Landmark>& points,
                const std::vector<int>& keyframes,
                const std::vector<LandmarkDisplaySample>& display);
  std::unique_ptr<RuntimeEvaluator> evaluator_;
  FeatureHistory history_;
  Matrix3 rectification_ = Matrix3::Identity();
  StereoImageMode image_mode_ = StereoImageMode::kRectified;
  int total_ = 0, input_total_ = 0;
  int64_t first_ = 0;
  double compute_ms_ = 0;
  std::vector<PlotSample> frame_times_, inlier_rates_;
  std::vector<PlotSample> ate_history_;
  std::vector<std::pair<int, int>> loop_edges_;
  LoopEvent latest_loop_;
  std::vector<LoopEvent> loop_history_;
  int accepted_loops_ = 0;
  const EurocReader* reader_ = nullptr;
  RuntimeLoopMatch loop_match_;
  FinalLoopComparison final_loop_comparison_;
  std::vector<RuntimePose> before_final_loop_;
  std::shared_ptr<RuntimeSnapshot> last_;
};
}  // namespace keyframe
#endif
