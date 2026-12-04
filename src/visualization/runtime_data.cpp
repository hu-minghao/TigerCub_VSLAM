#include <algorithm>
#include <cmath>
#include <unordered_set>

#include "extras/vslam_keyframe_localization/runtime_metrics.h"

namespace keyframe {
RuntimeMotion SummarizeMotion(const std::vector<RuntimePose>& trajectory) {
  RuntimeMotion result;
  if (trajectory.empty()) return result;
  const auto& current = trajectory.back();
  const Matrix3 rotation = current.pose.rotation.transpose();
  const double degrees = 180 / std::acos(-1.0);
  const double horizontal = std::hypot(rotation(0, 0), rotation(1, 0));
  const double roll =
      horizontal > 1e-8 ? std::atan2(rotation(2, 1), rotation(2, 2)) : 0;
  const double yaw = horizontal > 1e-8
                         ? std::atan2(rotation(1, 0), rotation(0, 0))
                         : std::atan2(-rotation(0, 1), rotation(1, 1));
  result.position = current.pose.Center();
  result.rpy_degrees =
      Vector3(roll, std::atan2(-rotation(2, 0), horizontal), yaw) * degrees;
  result.pose_valid = true;
  const int64_t boundary = current.timestamp - 2000000000;
  if (boundary < trajectory.front().timestamp) return result;
  const auto end = std::lower_bound(
      trajectory.begin(), trajectory.end(), boundary,
      [](const RuntimePose& p, int64_t t) { return p.timestamp < t; });
  Vector3 start = end->pose.Center();
  Eigen::Quaterniond start_rotation(end->pose.rotation.transpose());
  if (end->timestamp != boundary) {
    const auto previous = end - 1;
    const double fraction = double(boundary - previous->timestamp) /
                            (end->timestamp - previous->timestamp);
    start =
        previous->pose.Center() + fraction * (start - previous->pose.Center());
    start_rotation = Eigen::Quaterniond(previous->pose.rotation.transpose())
                         .slerp(fraction, start_rotation);
  }
  Vector3 previous = start;
  for (auto it = end; it != trajectory.end(); ++it) {
    const Vector3 position = it->pose.Center();
    result.path_m += (position - previous).norm();
    previous = position;
  }
  result.displacement_m = (result.position - start).norm();
  result.rotation_degrees = Eigen::AngleAxisd(start_rotation.conjugate() *
                                              Eigen::Quaterniond(rotation))
                                .angle() *
                            degrees;
  result.interval_valid = true;
  result.speed_mps = result.path_m / 2.0;
  return result;
}

std::vector<RuntimeFeature> FeatureHistory::Update(
    const StereoFrame& frame, const FrameDiagnostics& diagnostics) {
  std::unordered_set<int> active;
  std::vector<RuntimeFeature> result;
  for (const auto& o : frame.observations) {
    active.insert(o.point);
    auto& track = tracks_[o.point];
    const bool same = track.frame == frame.id;
    const bool continuous = track.frame == frame.id - 1 || same;
    if (!continuous || track.tail.empty()) {
      track.first = frame.timestamp;
      track.tail.clear();
    }
    if (!same)
      track.tail.push_back(o.pixel);
    else if (!track.tail.empty())
      track.tail.back() = o.pixel;
    track.frame = frame.id;
    while (track.tail.size() > 10) track.tail.pop_front();
    RuntimeFeature feature;
    feature.id = o.point;
    feature.pixel = o.pixel;
    feature.right = {o.right, o.right_y};
    feature.stereo = o.right >= 0 && o.right_y >= 0;
    feature.age_seconds = (frame.timestamp - track.first) * 1e-9;
    feature.state = continuous && track.tail.size() > 1 ? FeatureState::kTracked
                                                        : FeatureState::kNew;
    feature.tail.assign(track.tail.begin(), track.tail.end());
    result.push_back(std::move(feature));
  }
  std::unordered_set<int> candidates;
  for (const auto& o : diagnostics.candidates) {
    candidates.insert(o.point);
    if (active.count(o.point)) continue;
    RuntimeFeature f;
    f.id = o.point;
    f.pixel = o.pixel;
    f.state = FeatureState::kRejected;
    if (tracks_.count(o.point))
      f.age_seconds = (frame.timestamp - tracks_.at(o.point).first) * 1e-9;
    result.push_back(f);
  }
  for (auto it = tracks_.begin(); it != tracks_.end();) {
    if (active.count(it->first)) {
      ++it;
      continue;
    }
    // Failed temporal LK has no valid current location: mark its last location.
    if (!candidates.count(it->first) && !it->second.tail.empty()) {
      RuntimeFeature f;
      f.id = it->first;
      f.pixel = it->second.tail.back();
      f.state = FeatureState::kLost;
      f.age_seconds = (frame.timestamp - it->second.first) * 1e-9;
      result.push_back(f);
    }
    it = tracks_.erase(it);
  }
  return result;
}
RuntimeRecorder::RuntimeRecorder(const std::filesystem::path& dataset)
    : evaluator_(std::make_unique<RuntimeEvaluator>(dataset)) {}
RuntimeRecorder::~RuntimeRecorder() = default;
void RuntimeRecorder::Start(const EurocReader& reader, int count) {
  reader_ = &reader;
  total_ = count;
  input_total_ = static_cast<int>(reader.timestamps().size());
  first_ = reader.timestamps().front();
  rectification_ = reader.rectification();
  image_mode_ = reader.imageMode();
}
namespace {
std::vector<RuntimePose> DisplayTrajectory(
    const std::vector<StereoFrame>& frames, const Matrix3& rectification) {
  std::vector<RuntimePose> trajectory;
  trajectory.reserve(frames.size());
  for (const auto& frame : frames) {
    auto pose = frame.pose;
    // Runtime evaluator and export both use physical cam0 orientation.
    pose.rotation =
        (frame.pose.rotation.transpose() * rectification).transpose();
    pose.translation = -pose.rotation * frame.pose.Center();
    trajectory.push_back({frame.timestamp, pose, frame.keyframe, frame.id});
  }
  return trajectory;
}

TrajectoryErrorSummary ErrorSummary(const RuntimeMetrics& metrics) {
  TrajectoryErrorSummary result;
  if (metrics.ate_valid) result.ate_cm = metrics.ate_cm;
  if (metrics.pairs > 0) {
    result.translation_cm = metrics.translation_cm;
    result.rotation_deg = metrics.rotation_deg;
  }
  return result;
}

std::vector<RuntimeLandmark> DisplayLandmarks(
    const std::vector<Landmark>& points,
    const std::vector<LandmarkDisplaySample>& display,
    const std::vector<Observation>& observations) {
  std::unordered_map<int, bool> current;
  for (const auto& observation : observations)
    current[observation.point] |= observation.right >= 0;
  const auto role = [&](int id) {
    const auto found = current.find(id);
    if (found == current.end()) return LandmarkObservationRole::kMapOnly;
    return found->second ? LandmarkObservationRole::kCurrentStereo
                         : LandmarkObservationRole::kCurrentMono;
  };
  std::vector<RuntimeLandmark> result;
  if (!display.empty()) {
    result.reserve(display.size());
    for (const auto& sample : display)
      result.push_back({sample.position, sample.state, role(sample.id)});
  } else {
    const size_t stride = std::max<size_t>(1, (points.size() + 1999) / 2000);
    for (size_t id = 0; id < points.size(); id += stride)
      if (points[id].position.allFinite())
        result.push_back({points[id].position, std::nullopt, role(id)});
  }
  return result;
}
}  // namespace

void RuntimeRecorder::RecordFinalLoopComparison(
    FinalLoopStatus status, const std::vector<StereoFrame>& before,
    const std::vector<StereoFrame>& after) {
  final_loop_comparison_ = {status, {}, {}};
  before_final_loop_.clear();
  if (status != FinalLoopStatus::kCommitted) return;
  before_final_loop_ = DisplayTrajectory(before, rectification_);
  final_loop_comparison_.before =
      ErrorSummary(evaluator_->Evaluate(before_final_loop_, true));
  final_loop_comparison_.after = ErrorSummary(
      evaluator_->Evaluate(DisplayTrajectory(after, rectification_), true));
}

void RuntimeRecorder::Geometry(
    RuntimeSnapshot& s, const std::vector<StereoFrame>& frames,
    const std::vector<Landmark>& points, const std::vector<int>& keyframes,
    const std::vector<LandmarkDisplaySample>& display) {
  s.total = total_;
  s.input_total = input_total_;
  s.keyframes = static_cast<int>(keyframes.size());
  s.landmarks = static_cast<int>(points.size());
  s.trajectory = DisplayTrajectory(frames, rectification_);
  s.map = DisplayLandmarks(points, display, frames.back().observations);
  s.metrics = evaluator_->Evaluate(s.trajectory);
  if (s.metrics.ate_valid) {
    const PlotSample sample{s.seconds, s.metrics.ate_cm};
    if (s.final && !ate_history_.empty())
      ate_history_.back() = sample;
    else
      ate_history_.push_back(sample);
  }
  s.metrics.ate = ate_history_;
  s.motion = SummarizeMotion(s.trajectory);
  s.associations = BuildRuntimeAssociations(frames, keyframes);
  s.tracked = static_cast<int>(std::count_if(
      s.features.begin(), s.features.end(), [](const RuntimeFeature& f) {
        return f.state == FeatureState::kTracked;
      }));
}
std::shared_ptr<RuntimeSnapshot> RuntimeRecorder::Frame(
    const StereoImages& images, const std::vector<StereoFrame>& frames,
    const std::vector<Landmark>& points, const std::vector<int>& keyframes,
    const FrameDiagnostics& diagnostics,
    const std::vector<LandmarkDisplaySample>& display) {
  auto s = std::make_shared<RuntimeSnapshot>();
  const auto& frame = frames.back();
  s->frame = frame.id;
  s->timestamp = frame.timestamp;
  s->seconds = (frame.timestamp - first_) * 1e-9;
  s->phase = "tracking";
  s->tracking_status = frame.status;
  s->observations = static_cast<int>(frame.observations.size());
  s->new_points = diagnostics.new_points;
  s->correction = diagnostics.correction;
  s->backend = diagnostics.backend;
  s->online_pose = diagnostics.online_pose;
  s->pose = diagnostics.pose;
  s->tracking_state = diagnostics.tracking_state;
  s->tracking_quality = diagnostics.tracking_quality;
  s->relocalized = diagnostics.relocalized;
  s->tracking_reason = diagnostics.tracking_reason;
  s->frame_ms = diagnostics.milliseconds;
  compute_ms_ += s->frame_ms;
  s->compute_fps = compute_ms_ > 0 ? frames.size() * 1000 / compute_ms_ : 0;
  s->image_mode = image_mode_;
  s->images = {images.left.clone(), images.right.clone(),
               images.left_exposure_seconds, images.right_exposure_seconds};
  s->loop_edges = loop_edges_;
  s->latest_loop = latest_loop_;
  s->accepted_loops = accepted_loops_;
  s->loop_history = loop_history_;
  s->loop_match = loop_match_;
  s->features = history_.Update(frame, diagnostics);
  for (const auto& f : s->features)
    if (f.stereo) ++s->stereo_matches;
  frame_times_.push_back({s->seconds, s->frame_ms});
  if (s->pose.inputs)
    inlier_rates_.push_back(
        {s->seconds, 100.0 * s->pose.refined_inliers / s->pose.inputs});
  s->frame_times = frame_times_;
  s->inlier_rates = inlier_rates_;
  Geometry(*s, frames, points, keyframes, display);
  last_ = s;
  return s;
}
std::shared_ptr<RuntimeSnapshot> RuntimeRecorder::Loop(const LoopEvent& event) {
  latest_loop_ = event;
  loop_history_.push_back(event);
  constexpr size_t kMaxLoopHistory = 200;
  if (loop_history_.size() > kMaxLoopHistory)
    loop_history_.erase(
        loop_history_.begin(),
        loop_history_.begin() + (loop_history_.size() - kMaxLoopHistory));
  if (!event.match_pixels.empty() && event.reference >= 0 &&
      event.current >= 0 && reader_ &&
      event.reference < static_cast<int>(reader_->timestamps().size()) &&
      event.current < static_cast<int>(reader_->timestamps().size())) {
    StereoImages reference = reader_->Read(event.reference);
    StereoImages current = reader_->Read(event.current);
    if (!reference.left.empty() && !current.left.empty()) {
      loop_match_.reference = event.reference;
      loop_match_.current = event.current;
      loop_match_.reference_image = reference.left.clone();
      loop_match_.current_image = current.left.clone();
      loop_match_.matches = event.match_pixels;
      loop_match_.valid = true;
    }
  }
  if (event.accepted && event.reference >= 0 && event.current >= 0) {
    const auto same_pair = [&event](const std::pair<int, int>& edge) {
      return (edge.first == event.reference && edge.second == event.current) ||
             (edge.first == event.current && edge.second == event.reference);
    };
    if (std::none_of(loop_edges_.begin(), loop_edges_.end(), same_pair)) {
      loop_edges_.emplace_back(event.reference, event.current);
      ++accepted_loops_;
    }
  }
  auto snapshot = last_ ? std::make_shared<RuntimeSnapshot>(*last_)
                        : std::make_shared<RuntimeSnapshot>();
  snapshot->loop_edges = loop_edges_;
  snapshot->latest_loop = latest_loop_;
  snapshot->accepted_loops = accepted_loops_;
  snapshot->loop_history = loop_history_;
  snapshot->loop_match = loop_match_;
  last_ = snapshot;
  return snapshot;
}
std::shared_ptr<RuntimeSnapshot> RuntimeRecorder::Finish(
    const std::vector<StereoFrame>& frames, const std::vector<Landmark>& points,
    const std::vector<int>& keyframes,
    const std::vector<LandmarkDisplaySample>& display) {
  auto s = last_ ? std::make_shared<RuntimeSnapshot>(*last_)
                 : std::make_shared<RuntimeSnapshot>();
  s->final_loop_comparison = final_loop_comparison_;
  if (s->final_loop_comparison.status == FinalLoopStatus::kPending)
    s->final_loop_comparison.status = FinalLoopStatus::kUnavailable;
  s->phase = "completed";
  s->final = true;
  if (frames.empty()) return s;
  s->before_refinement = before_final_loop_.empty()
                             ? s->trajectory
                             : std::move(before_final_loop_);
  FrameDiagnostics final_diagnostics;
  final_diagnostics.accepted = frames.back().observations;
  s->features = history_.Update(frames.back(), final_diagnostics);
  s->observations = static_cast<int>(frames.back().observations.size());
  s->stereo_matches = 0;
  for (const auto& f : s->features)
    if (f.stereo) ++s->stereo_matches;
  Geometry(*s, frames, points, keyframes, display);
  return s;
}
}  // namespace keyframe
