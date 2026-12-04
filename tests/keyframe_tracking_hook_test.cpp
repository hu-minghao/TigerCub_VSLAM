#include <fstream>
#include <iostream>
#include <set>
#include <sstream>

#include "extras/vslam_keyframe_localization/local_mapping_backend.h"
#include "extras/vslam_keyframe_localization/runtime_data.h"
#include "extras/vslam_keyframe_localization/tracking_result.h"
#include "keyframe_frontend_fixture.h"

namespace {
using namespace keyframe;
using keyframe_test::Check;
StereoConfig Config(StereoImageMode mode) {
  StereoConfig config;
  config.image_mode = mode;
  config.max_frames = 3;
  config.features = 600;
  config.keyframe_gap = 1;
  config.bundle_adjustment = false;
  return config;
}
void Success(const std::filesystem::path& input,
             const std::filesystem::path& out, StereoImageMode mode) {
  auto config = Config(mode);
  int tracking = 0, mapped = 0;
  TrackingResult latest;
  std::vector<TrackingResult> copies;
  PipelineHooks hooks;
  double expected_exposure = 0;
  std::shared_ptr<const StereoObservationGeometry> geometry;
  std::shared_ptr<const ObservationNoise> noise;
  int added_after_tracking = 0;
  std::vector<KeyframeEvent> events;
  hooks.keyframe = [&](const KeyframeEvent& event) {
    events.push_back(event);
    Check(event.frame == mapped && (event.frame == 0 || tracking == mapped + 1),
          "ordinary keyframe admission must follow early tracking");
  };
  hooks.started = [&](const EurocReader& reader, int) {
    expected_exposure = reader.Read(0).left_exposure_seconds;
  };
  hooks.tracking = [&](const TrackingResult& result) {
    Check(result.frame.id == tracking && mapped == tracking &&
              result.frame.timestamp == 1000000000LL + tracking * 50000000LL &&
              result.pose_valid && result.map_version.has_value() &&
              result.source_token.has_value(),
          "tracking callback order/timestamp/validity");
    Check(
        result.frame.id == 0
            ? (result.state == TrackingState::kInitializing &&
               result.frame.observations.size() >= 30 && result.frame.keyframe)
            : (!result.frame.keyframe &&
               result.quality.input_observations > 0 &&
               result.quality.inlier_ratio &&
               *result.quality.inlier_ratio <= 1),
        "tracking callback must precede ordinary keyframe insertion");
    for (const auto& observation : result.frame.observations) {
      const auto& binding = *observation.binding;
      if (!geometry) {
        geometry = binding.geometry;
        noise = binding.noise;
      }
      Check(binding.geometry == geometry && binding.noise == noise &&
                binding.frame == result.frame.id &&
                binding.timestamp == result.frame.timestamp &&
                binding.exposure_seconds[0] == expected_exposure &&
                result.noise_version == binding.noise->version() &&
                result.calibration_version ==
                    binding.geometry->left().workingCalibrationVersion(),
            "early result lost production binding identity");
      Check(binding.geometry->kind() ==
                (mode == StereoImageMode::kRawModel
                     ? StereoFactorKind::kModelPixel
                     : StereoFactorKind::kRectifiedStereo),
            "early result mode identity");
    }
    latest = result;
    copies.push_back(result);
    ++tracking;
  };
  hooks.frame = [&](const StereoImages&, const auto& frames, const auto& points,
                    const auto& keys, const auto& diagnostics) {
    Check(tracking == mapped + 1 && frames.back().keyframe &&
              keys.size() == frames.size() && points.size() >= 30,
          "legacy callback lost postmapping data");
    std::set<ObservationGroupId> early;
    for (const auto& o : latest.frame.observations)
      early.insert(o.binding->group);
    for (const auto& o : frames.back().observations) {
      Check(o.binding && o.binding->exposure_seconds[0] == expected_exposure,
            "backend seed commit lost real exposure");
      if (o.point >= static_cast<int>(points.size()) - diagnostics.new_points)
        Check(!early.count(o.binding->group) || mapped == 0,
              "new mapping group contaminated early result");
    }
    if (mapped > 0) added_after_tracking += diagnostics.new_points;
    ++mapped;
  };
  ProcessEuroc(input, out, config, hooks);
  Check(tracking == 3 && mapped == 3 && added_after_tracking > 0 &&
            copies[0].frame.id == 0 &&
            copies[0].frame.observations.size() >= 30,
        "missing callback or copied result mutated");
  Check(events.size() == 9,
        "each admitted frame needs proposed, accepted and terminal");
  for (int id = 0; id < 3; ++id)
    Check(events[3 * id].stage == KeyframeStage::kProposed &&
              events[3 * id + 1].stage == KeyframeStage::kAccepted &&
              events[3 * id + 2].stage == KeyframeStage::kProcessed &&
              events[3 * id].reasons != 0,
          "production lifecycle order/reasons missing");
  Check(std::filesystem::exists(out / "keyframe_events.csv"),
        "missing lifecycle CSV");
  hooks.keyframe = {};
  // A consumer exception must propagate once, without recursively publishing
  // Lost.
  hooks.frame = {};
  int calls = 0;
  hooks.tracking = [&](const auto&) {
    ++calls;
    throw std::runtime_error("consumer");
  };
  bool threw = false;
  try {
    ProcessEuroc(input, out / "consumer", config, hooks);
  } catch (const std::runtime_error& e) {
    threw = std::string(e.what()) == "consumer";
  }
  Check(threw && calls == 1,
        "tracking callback exception was swallowed/repeated");
}
void MandatorySeedsAfterDeadline(const std::filesystem::path& input,
                                 const std::filesystem::path& output) {
  auto config = Config(StereoImageMode::kRawModel);
  config.max_frames = 2;
  config.local_map_tracking = true;
  config.tracking_budget.max_observations = 80;
  config.tracking_budget.max_points = 30;
  config.tracking_budget.soft_time_ms = 1e-12;
  int tracked = 0, mapped = 0;
  PipelineHooks hooks;
  hooks.tracking = [&](const TrackingResult& result) {
    Check(
        result.quality.normalized_rmse.has_value(),
        "bootstrap evidence looked up points outside pinned selected snapshot");
    Check(result.pose_valid && result.work.soft_time_exceeded &&
              result.frame.observations.size() <= 80 &&
              result.work.projection_attempts == 0,
          "expired frame skipped mandatory pose or exceeded budget");
    Check(result.state == (result.frame.id == 0 ? TrackingState::kInitializing
                                                : TrackingState::kDegraded),
          "deadline overrode initialization/degradation priority");
    ++tracked;
  };
  hooks.frame = [&](const auto&, const auto& frames, const auto&, const auto&,
                    const auto&) {
    Check(frames.back().keyframe && frames.back().observations.size() <= 80,
          "expired mandatory seed preparation failed/cap exceeded");
    ++mapped;
  };
  ProcessEuroc(input, output, config, hooks);
  Check(tracked == 2 && mapped == 2,
        "expired mandatory initialization/keyframe missing");
}
std::string ReadText(const std::filesystem::path& path) {
  std::ifstream input(path);
  Check(bool(input), "missing events file");
  return {std::istreambuf_iterator<char>(input), {}};
}
void AcceptedCancellation(const std::filesystem::path& input,
                          const std::filesystem::path& out, bool consumer) {
  PipelineHooks hooks;
  bool accepted = false;
  int mapped = 0, cancelled = 0, consumer_calls = 0;
  hooks.frame = [&](const auto&, const auto&, const auto&, const auto&,
                    const auto&) { ++mapped; };
  hooks.keyframe = [&](const KeyframeEvent& event) {
    ++consumer_calls;
    if (event.stage == KeyframeStage::kAccepted) {
      accepted = true;
      if (consumer) throw std::runtime_error("event consumer");
    }
    if (event.stage == KeyframeStage::kCancelled) ++cancelled;
  };
  hooks.cancel_checkpoint = [&] {
    if (accepted) throw std::runtime_error("stop,\"now\"\nnext");
  };
  bool threw = false;
  try {
    ProcessEuroc(input, out, Config(StereoImageMode::kRawModel), hooks);
  } catch (const std::runtime_error& e) {
    threw = std::string(e.what()) ==
            (consumer ? "event consumer" : "stop,\"now\"\nnext");
  }
  const auto csv = ReadText(out / "keyframe_events.csv");
  Check(threw && mapped == 0 && accepted &&
            csv.find("cancelled") != std::string::npos &&
            csv.find("processed") == std::string::npos,
        "accepted cancellation leaked a formal frame or terminal event");
  Check(consumer ? (consumer_calls == 2 && cancelled == 0) : cancelled == 1,
        "event consumer exception recursed or accepted ticket missed "
        "cancellation");
  if (!consumer)
    Check(csv.find("\"stop,\"\"now\"\"\nnext\"") != std::string::npos,
          "lifecycle CSV must escape commas, quotes and newlines");
}
void Failure(const std::filesystem::path& root, bool initial) {
  std::filesystem::remove_all(root / "output");
  keyframe_test::Fixture(root / "input");
  const int blank_id = initial ? 0 : 1;
  for (int side = 0; side < 2; ++side) {
    const auto name =
        std::to_string(1000000000LL + blank_id * 50000000LL) + ".png";
    cv::imwrite(
        (root / "input" / (side ? "cam1" : "cam0") / "data" / name).string(),
        cv::Mat::zeros(480, 640, CV_8U));
  }
  int lost = 0, valid = 0;
  PipelineHooks hooks;
  // Remove the ordinary frame-zero checkpoint to observe whether the failure
  // path writes a fresh partial trajectory before or after the Lost callback.
  hooks.before_frame = [&] {
    if (valid == 1) std::filesystem::remove(root / "output/progress.csv");
  };
  hooks.tracking = [&](const TrackingResult& result) {
    if (result.pose_valid) {
      ++valid;
      return;
    }
    ++lost;
    Check(result.map_version.has_value() &&
              (initial ? *result.map_version == 0 : *result.map_version > 0),
          "failed initialization/precommit token missing");
    Check(result.state == TrackingState::kLost && result.frame.id == blank_id,
          "failure callback must contain current Lost frame");
    Check(!std::filesystem::exists(root / "output/progress.csv"),
          "Lost must be published before partial output");
  };
  bool threw = false;
  try {
    auto config = Config(StereoImageMode::kRawModel);
    config.record_optimization_stages = true;
    ProcessEuroc(root / "input", root / "output", config, hooks);
  } catch (const InsufficientKeyframeSupport& e) {
    threw = initial && e.tracked_count == 0 && e.seed_count == 0;
  } catch (const std::runtime_error& e) {
    threw = !initial && std::string(e.what()) ==
                            "Tracking and relocalization failed at frame 1";
  }
  Check(threw && lost == 1 && valid == (initial ? 0 : 1),
        "failure callback must fire once before original exception");
  const auto early = ReadText(root / "output/early_tracking.csv");
  const auto publication = ReadText(root / "output/publication.csv");
  Check(std::count(early.begin(), early.end(), '\n') == (initial ? 2 : 3) &&
            early.find(",0,0,") != std::string::npos &&
            publication.find(
                std::to_string(blank_id) + "," +
                std::to_string(1000000000LL + blank_id * 50000000LL) + ",0,") !=
                std::string::npos,
        "Lost publication validity or exactly-once logging failed");
  const auto tum = ReadText(root / "output/early_tracking.tum");
  Check(std::count(tum.begin(), tum.end(), '\n') == (initial ? 0 : 1),
        "invalid Lost pose leaked into valid-only TUM");
  Check(initial || std::filesystem::exists(root / "output/progress.csv"),
        "tracking failure lost partial output");
}
}  // namespace
int main(int argc, char** argv) {
  try {
    Check(argc == 2, "root required");
    const std::filesystem::path root = argv[1];
    keyframe_test::Fixture(root / "input");
    Success(root / "input", root / "raw", StereoImageMode::kRawModel);
    Success(root / "input", root / "rectified", StereoImageMode::kRectified);
    MandatorySeedsAfterDeadline(root / "input", root / "deadline");
    AcceptedCancellation(root / "input", root / "cancelled", false);
    AcceptedCancellation(root / "input", root / "event_consumer", true);
    Failure(root / "blank", true);
    Failure(root / "failed", false);
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
