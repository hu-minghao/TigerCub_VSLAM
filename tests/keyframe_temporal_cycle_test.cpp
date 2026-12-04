#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

#include "extras/vslam_keyframe_localization/local_map_snapshot.h"
#include "extras/vslam_keyframe_localization/runtime_data.h"
#include "extras/vslam_keyframe_localization/stereo_factor_factory.h"
#include "extras/vslam_keyframe_localization/stereo_pipeline_config.h"
#include "extras/vslam_keyframe_localization/stereo_temporal_cycle.h"
#include "keyframe_frontend_fixture.h"

// Test-only link interposition injects one failure after real stereo matching
// and filtering. Normal Track still uses the real optimizer. No estimator API
// or production branch exists for this deterministic rollback fault.
namespace cycle_fault {
bool enabled = false;
int calls = 0;
int original_inputs = 0;
keyframe::PoseDiagnostics original_diagnostics;
keyframe::StereoFrame original;
}  // namespace cycle_fault
#define VSLAM_TRACK_SYMBOL                                                 \
  "_ZNK8keyframe15StereoOptimizer5TrackERNS_11StereoFrameERKSt6vectorINS_" \
  "8LandmarkESaIS4_EEPNS_15PoseDiagnosticsE"
extern "C" bool RealCycleTrack(
    const keyframe::StereoOptimizer*, keyframe::StereoFrame&,
    const std::vector<keyframe::Landmark>&,
    keyframe::PoseDiagnostics*) asm("__real_" VSLAM_TRACK_SYMBOL);
extern "C" bool WrappedCycleTrack(
    const keyframe::StereoOptimizer*, keyframe::StereoFrame&,
    const std::vector<keyframe::Landmark>&,
    keyframe::PoseDiagnostics*) asm("__wrap_" VSLAM_TRACK_SYMBOL);
extern "C" bool WrappedCycleTrack(const keyframe::StereoOptimizer* optimizer,
                                  keyframe::StereoFrame& frame,
                                  const std::vector<keyframe::Landmark>& points,
                                  keyframe::PoseDiagnostics* diagnostics) {
  if (!cycle_fault::enabled || frame.id != 1)
    return RealCycleTrack(optimizer, frame, points, diagnostics);
  ++cycle_fault::calls;
  if (cycle_fault::calls == 1) {
    const bool result = RealCycleTrack(optimizer, frame, points, diagnostics);
    cycle_fault::original_inputs = diagnostics->inputs;
    cycle_fault::original_diagnostics = *diagnostics;
    // Make rollback cohort restoration observable even on a clean static pair:
    // emulate one inlier removed by the first solve before the anchor attempt.
    if (result && frame.observations.size() > 30) frame.observations.pop_back();
    cycle_fault::original = frame;
    return result;
  }
  frame.observations.clear();
  *diagnostics = {};
  frame.pose.translation.setConstant(1e6);
  return false;
}
#undef VSLAM_TRACK_SYMBOL

namespace {
using keyframe::Observation;
using keyframe::StereoTemporalCycle;
void Check(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}
cv::Mat Texture() {
  cv::Mat image(240, 320, CV_8UC1);
  cv::RNG random(98173);
  random.fill(image, cv::RNG::UNIFORM, 0, 256);
  cv::GaussianBlur(image, image, {5, 5}, .8);
  return image;
}
cv::Mat Shift(const cv::Mat& image) {
  cv::Mat result;
  const cv::Mat warp = (cv::Mat_<double>(2, 3) << 1, 0, 2.25, 0, 1, -.25);
  cv::warpAffine(image, result, warp, image.size(), cv::INTER_LINEAR,
                 cv::BORDER_REFLECT_101);
  return result;
}
void Same(const Observation& a, const Observation& b) {
  Check(a.point == b.point && a.pixel == b.pixel && a.right == b.right &&
            a.right_y == b.right_y && a.weight == b.weight,
        "Cycle must preserve every survivor measurement field");
}
// Snapshot grid selection may reorder observations, but never their identity
// or measurement fields. Reject duplicates rather than matching an arbitrary
// ID.
void SameCohort(const std::vector<Observation>& expected,
                const std::vector<Observation>& actual) {
  Check(expected.size() == actual.size(), "Survivor cohort size changed");
  std::unordered_map<int, const Observation*> by_point;
  for (const auto& observation : expected)
    Check(by_point.emplace(observation.point, &observation).second,
          "Expected survivor point identity must be unique");
  for (const auto& observation : actual) {
    const auto found = by_point.find(observation.point);
    Check(found != by_point.end(), "Unexpected or duplicate survivor point");
    Same(*found->second, observation);
    by_point.erase(found);
  }
  Check(by_point.empty(), "Missing survivor point");
}
void IndependentRightPath() {
  const auto old = Texture(), now = Shift(old);
  const std::vector<Observation> before{{7, {100, 100.7f}, 92, 100, .7f},
                                        {8, {150, 130.7f}, 142, 130, .8f}};
  std::vector<Observation> after{
      {7, {102.25f, 100.45f}, 94.25f, 99.75f, .7f},
      {8, {152.25f, 130.45f}, 146.25f, 129.75f, .8f}};
  const auto original = after;
  StereoTemporalCycle gate(old, now, before);
  gate.Filter(after);
  Check(
      after.size() == 1 && after.front().point == 7,
      "Independent right path must reject wrong current stereo correspondence");
  Same(after.front(), original.front());
  Check(gate.statistics().right_tracks_attempted == 2 &&
            gate.statistics().right_tracks_valid == 2 &&
            gate.statistics().measurement_checks == 2 &&
            gate.statistics().rejection_events == 1,
        "Independent right measurements and filter events must be counted");
  after = original;  // Simulate recovery reintroducing the rejected ID.
  gate.Filter(after);
  Check(after.size() == 1 && gate.statistics().right_tracks_attempted == 2 &&
            gate.statistics().measurement_checks == 4 &&
            gate.statistics().rejection_events == 2,
        "Repeated checks must reuse flow and reject reintroduced mismatches");
}
void MissingAndDuplicateHistory() {
  const auto image = Texture();
  const std::vector<Observation> before{{1, {100, 100}, 92, 100},
                                        {1, {110, 110}, 102, 110},
                                        {2, {150, 130}, -1, -1}};
  std::vector<Observation> after{{1, {50, 50}, 40, 50},
                                 {2, {60, 60}, 50, 60},
                                 {3, {70, 70}, 60, 70},
                                 {4, {80, 80}, -1, -1}};
  const auto original = after;
  StereoTemporalCycle gate(image, image, before);
  gate.Filter(after);
  Check(after.size() == original.size(), "Unassessable tracks must survive");
  for (size_t i = 0; i < after.size(); ++i) Same(after[i], original[i]);
  Check(gate.statistics().right_tracks_attempted == 0 &&
            gate.statistics().unassessable_checks == 4,
        "Duplicate IDs must not select an arbitrary old right measurement");
  after.clear();
  gate.Filter(after);
}
void OcclusionAndBounds() {
  const auto image = Texture();
  const std::vector<Observation> before{{1, {100, 100}, 92, 100},
                                        {2, {15, 40}, 1, 40}};
  std::vector<Observation> after{{1, {102, 100}, 94, 100},
                                 {2, {17, 40}, 3, 40}};
  StereoTemporalCycle gate(image, cv::Mat::zeros(image.size(), CV_8UC1),
                           before);
  gate.Filter(after);
  Check(after.empty(),
        "Failed or outside right flow must reject the measurement");
  Check(gate.statistics().measurement_checks == 2 &&
            gate.statistics().rejection_events == 2,
        "Unavailable flow for an evaluable old ID is a rejection");
  StereoTemporalCycle empty(image, image, {});
  std::vector<Observation> none;
  empty.Filter(none);
  Check(empty.statistics().right_tracks_attempted == 0,
        "Empty input needs no LK");
}
void MalformedIsTransactional() {
  const auto image = Texture();
  const std::vector<Observation> before{{7, {100, 100}, 92, 100}};
  StereoTemporalCycle gate(image, image, before);
  std::vector<Observation> after{{7, {100, 100}, 96, 100},
                                 {8, {110, 110}, 102, 110}};
  after.back().pixel.x = std::numeric_limits<float>::quiet_NaN();
  bool threw = false;
  try {
    gate.Filter(after);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  Check(threw && after.size() == 2 && after.front().right == 96 &&
            gate.statistics().measurement_checks == 0,
        "Malformed input must throw before mutation or filter counters");
  for (const auto& bad :
       {cv::Mat(), cv::Mat(240, 320, CV_8UC3), cv::Mat(120, 320, CV_8UC1)}) {
    threw = false;
    try {
      StereoTemporalCycle invalid(image, bad, before);
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    Check(threw, "Malformed or inconsistent image pair must be rejected");
  }
}

std::string Read(const std::filesystem::path& file) {
  std::ifstream stream(file);
  std::ostringstream text;
  text << stream.rdbuf();
  return text.str();
}
void EarlyReplayRejection(const std::filesystem::path& output) {
  keyframe::StereoConfig config;
  config.map_input = "nonexistent-map";
  config.stereo_temporal_cycle = true;
  bool direct = false;
  try {
    keyframe::ProcessEuroc("nonexistent-dataset", output, config);
  } catch (const std::invalid_argument& error) {
    direct = std::string(error.what()).find("unavailable with --refine-map") !=
             std::string::npos;
  }
  Check(direct && !std::filesystem::exists(output),
        "Direct replay must reject before output");
  std::vector<std::string> args{
      "test",          "--euroc-dir",    "nonexistent-dataset", "--output",
      output.string(), "--stereo-cycle", "--refine-map",        "absent"};
  std::vector<char*> argv;
  for (auto& arg : args) argv.push_back(arg.data());
  bool correct = false;
  try {
    keyframe::RunEuroc(static_cast<int>(argv.size()), argv.data());
  } catch (const std::exception& error) {
    correct = std::string(error.what()).find("unavailable with --refine-map") !=
              std::string::npos;
  }
  Check(
      correct && !std::filesystem::exists(output),
      "Cycle replay must be rejected before reading data or creating outputs");
}
void BaselineClearsCycle(const std::filesystem::path& output) {
  std::vector<std::string> args{"test",
                                "--euroc-dir",
                                "nonexistent-dataset",
                                "--output",
                                output.string() + "-baseline",
                                "--stereo-cycle",
                                "--baseline",
                                "--refine-map",
                                "absent"};
  std::vector<char*> argv;
  for (auto& arg : args) argv.push_back(arg.data());
  bool read_attempt = false;
  try {
    keyframe::RunEuroc(static_cast<int>(argv.size()), argv.data());
  } catch (const std::exception& error) {
    read_attempt =
        std::string(error.what()).find("Cannot read nonexistent-dataset") !=
        std::string::npos;
  }
  Check(read_attempt,
        "Ordered baseline must clear cycle before replay validation");
}
uint64_t Counter(const std::string& json, const std::string& name) {
  const std::string key = "\"" + name + "\":";
  const auto begin = json.find(key);
  Check(begin != std::string::npos, "Missing native coverage counter");
  return std::stoull(json.substr(begin + key.size()));
}
void RecoveryEntry(const std::filesystem::path& output) {
  const auto input = output / "recovery-input";
  cv::Mat texture(480, 640, CV_8UC1);
  cv::RNG random(98173);
  random.fill(texture, cv::RNG::UNIFORM, 0, 256);
  cv::GaussianBlur(texture, texture, {5, 5}, .8);
  for (int side = 0; side < 2; ++side) {
    const auto camera = input / ("cam" + std::to_string(side));
    std::filesystem::create_directories(camera / "data");
    std::ofstream calibration(camera / "sensor.yaml");
    calibration << "intrinsics: [400,400,320,240]\n"
                << "distortion_model: radial-tangential\n"
                << "distortion_coefficients: [0,0,0,0]\nresolution: [640,480]\n"
                << "T_BS: [1,0,0," << .1 * side
                << ",0,1,0,0,0,0,1,0,0,0,0,1]\n";
    std::ofstream times(camera / "data.csv");
    times << "1000000000,0.png\n2000000000,1.png\n";
    for (int frame = 0; frame < 2; ++frame) {
      const cv::Mat warp =
          (cv::Mat_<double>(2, 3) << 1, 0, 150 * frame - 8 * side, 0, 1, 0);
      cv::Mat image;
      cv::warpAffine(texture, image, warp, texture.size());
      Check(cv::imwrite(
                (camera / "data" / (std::to_string(frame) + ".png")).string(),
                image),
            "Cannot write deterministic recovery image");
    }
  }
  keyframe::StereoConfig config;
  config.anchor_tracking = false;
  config.bundle_adjustment = false;
  bool recovered = false;
  keyframe::PipelineHooks hooks;
  hooks.frame = [&](const keyframe::StereoImages&,
                    const std::vector<keyframe::StereoFrame>& frames,
                    const std::vector<keyframe::Landmark>&,
                    const std::vector<int>&,
                    const keyframe::FrameDiagnostics&) {
    if (frames.back().id == 1)
      recovered = frames.back().status == "relocalized";
  };
  bool early_recovered = false;
  hooks.tracking = [&](const keyframe::TrackingResult& result) {
    if (result.frame.id != 1) return;
    early_recovered = result.relocalized && result.pose_valid &&
                      result.quality.input_observations >= 30 &&
                      result.quality.inlier_ratio &&
                      *result.quality.inlier_ratio <= 1;
  };
  keyframe::ProcessEuroc(input, output / "recovery-off", config, hooks);
  Check(early_recovered, "Early tracking result lost real recovery evidence");
  Check(recovered,
        "Large-displacement fixture must exercise real ORB recovery");
  config.stereo_temporal_cycle = true;
  bool rejected = false;
  int recovery_lost = 0;
  hooks.tracking = [&](const keyframe::TrackingResult& result) {
    if (result.frame.id != 1) return;
    Check(!result.pose_valid &&
              result.state == keyframe::TrackingState::kLost &&
              result.relocalized &&
              result.reason.find("Stereo recovery validation failed") !=
                  std::string::npos,
          "Recovered stereo rejection must publish Lost with its original "
          "reason");
    ++recovery_lost;
  };
  try {
    keyframe::ProcessEuroc(input, output / "recovery-on", config, hooks);
  } catch (const std::runtime_error& error) {
    rejected = std::string(error.what()) == "Stereo recovery validation failed";
  }
  Check(rejected && recovery_lost == 1,
        "Recovery must publish Lost then reject old IDs failing right temporal "
        "flow");
  Check(Read(output / "recovery-on/run.json").find("\"completed\":false") !=
            std::string::npos,
        "Expected tracking failure must not fabricate completed output");
}
void AnchorRollback(const std::filesystem::path& dataset,
                    const std::filesystem::path& output) {
  keyframe::StereoConfig config;
  // This fixture interposes the cold Track call to inject the anchor fault.
  config.realtime_priority = false;
  config.max_frames = 2;
  config.bundle_adjustment = false;
  config.stereo_temporal_cycle = true;
  bool checked = false;
  std::unordered_map<keyframe::TrackId, int> global_points;
  const auto same_rollback = [&](const std::vector<Observation>& actual) {
    Check(actual.size() == cycle_fault::original.observations.size(),
          "Rollback survivor cohort changed");
    for (size_t i = 0; i < actual.size(); ++i) {
      auto expected = cycle_fault::original.observations[i];
      Check(expected.binding && actual[i].binding == expected.binding,
            "Rollback must preserve immutable group and track identity");
      const auto found = global_points.find(expected.binding->track);
      Check(found != global_points.end(), "Rollback track absent from frame 0");
      // The GNU wrapper sees compact solver slots; frame 0 independently
      // supplies the global landmark identity required at public callbacks.
      expected.point = found->second;
      Same(actual[i], expected);
    }
  };
  keyframe::PipelineHooks hooks;
  hooks.frame = [&](const keyframe::StereoImages&,
                    const std::vector<keyframe::StereoFrame>& frames,
                    const std::vector<keyframe::Landmark>&,
                    const std::vector<int>&,
                    const keyframe::FrameDiagnostics& diagnostics) {
    if (frames.back().id == 0) {
      for (const auto& observation : frames.back().observations) {
        Check(bool(observation.binding), "Frame 0 requires bound tracks");
        Check(
            global_points.emplace(observation.binding->track, observation.point)
                .second,
            "Frame 0 track identity must be unique");
      }
    }
    if (frames.back().id != 1) return;
    Check(
        cycle_fault::calls == 2 && !cycle_fault::original.observations.empty(),
        "Fault must follow successful real initial Track and target anchor "
        "Track");
    Check(diagnostics.pose.inputs == cycle_fault::original_diagnostics.inputs &&
              diagnostics.pose.ransac_inliers ==
                  cycle_fault::original_diagnostics.ransac_inliers &&
              diagnostics.pose.refined_inliers ==
                  cycle_fault::original_diagnostics.refined_inliers,
          "Failed anchor Track must restore the original pose diagnostics");
    Check(
        diagnostics.accepted.size() ==
                cycle_fault::original.observations.size() &&
            frames.back().pose.translation ==
                cycle_fault::original.pose.translation &&
            frames.back().pose.rotation == cycle_fault::original.pose.rotation,
        "Failed anchor Track must restore the already-filtered original frame");
    same_rollback(diagnostics.accepted);
    same_rollback(frames.back().observations);
    checked = true;
  };
  bool early_checked = false;
  hooks.tracking = [&](const keyframe::TrackingResult& result) {
    if (result.frame.id != 1) return;
    Check(
        result.pose_valid &&
            result.quality.input_observations == cycle_fault::original_inputs &&
            result.quality.input_observations >
                result.quality.final_observations &&
            result.quality.final_observations ==
                static_cast<int>(cycle_fault::original.observations.size()) &&
            result.frame.pose.translation ==
                cycle_fault::original.pose.translation,
        "Anchor fallback must restore original pose and main input cohort");
    same_rollback(result.frame.observations);
    Check(result.frame.pose.rotation == cycle_fault::original.pose.rotation,
          "Early anchor fallback must restore original rotation");
    early_checked = true;
  };
  cycle_fault::enabled = true;
  cycle_fault::calls = 0;
  try {
    keyframe::ProcessEuroc(dataset, output / "anchor-rollback", config, hooks);
  } catch (...) {
    cycle_fault::enabled = false;
    throw;
  }
  cycle_fault::enabled = false;
  Check(checked && early_checked,
        "Anchor rollback must be exercised before early and legacy callbacks");
}

void PipelineChecks(const std::filesystem::path& dataset,
                    const std::filesystem::path& output) {
  keyframe::StereoConfig config;
  config.max_frames = 8;
  config.bundle_adjustment = false;

  keyframe::ProcessEuroc(dataset, output / "off", config);
  const auto off = Read(output / "off/run.json");
  Check(
      off.find("\"temporal_cycle\":{\"enabled\":false") != std::string::npos &&
          off.find("\"right_tracks_attempted\":0") != std::string::npos,
      "Default-off native manifest must report zero temporal work");
  for (const auto& name :
       {"right_tracks_attempted", "right_tracks_valid", "unassessable_checks",
        "measurement_checks", "rejection_events"})
    Check(Counter(off, name) == 0,
          "Disabled native cycle counters must all be zero");
  config.stereo_temporal_cycle = true;
  keyframe::StereoImages previous;
  std::vector<Observation> previous_observations;
  const auto first_track_limit =
      static_cast<size_t>(keyframe::EffectiveFeatureTarget(
          keyframe::ValidateStereoPipelineConfig(config)));
  keyframe::Camera camera;
  int compared = 0, removed = 0;
  keyframe::PipelineHooks hooks;
  hooks.started = [&](const keyframe::EurocReader& reader, int) {
    camera = reader.camera();
  };
  hooks.frame = [&](const keyframe::StereoImages& images,
                    const std::vector<keyframe::StereoFrame>& frames,
                    const std::vector<keyframe::Landmark>& points,
                    const std::vector<int>& keyframes,
                    const keyframe::FrameDiagnostics& diagnostics) {
    if (frames.back().id > 0 && frames.back().status != "relocalized") {
      keyframe::StereoFrontend frontend(camera);
      auto expected =
          frontend.Track(previous.left, images.left, previous_observations);
      frontend.MatchStereo(images, expected, false);
      const size_t original_count = expected.size();
      StereoTemporalCycle independent(previous.right, images.right,
                                      previous_observations);
      independent.Filter(expected);
      removed += static_cast<int>(original_count - expected.size());
      Check(expected.size() == diagnostics.candidates.size(),
            "Actual pipeline must apply cycle before initial pose inputs");
      SameCohort(expected, diagnostics.candidates);
      auto accepted = diagnostics.accepted;
      independent.Filter(accepted);
      Check(
          accepted.size() == diagnostics.accepted.size(),
          "Anchor output must still satisfy independent right temporal checks");
      ++compared;
    }
    previous = images;
    previous_observations = frames.back().observations;
    if (frames.back().id == 0) {
      Check(previous_observations.size() > first_track_limit,
            "Fixture must exercise the separate relocalization bootstrap");
      const auto& binding = *previous_observations.front().binding;
      const keyframe::StereoFactorFactory factory(
          camera, binding.geometry, binding.session, binding.noise);
      keyframe::LocalMapToken token;
      token.session = binding.session;
      token.reference_frame = frames.back().id;
      token.reference_timestamp = frames.back().timestamp;
      token.calibration_version =
          binding.geometry->left().workingCalibrationVersion();
      token.noise_version = binding.noise->version();
      const auto snapshot =
          keyframe::BuildLocalMapSnapshot({frames, points, keyframes}, token,
                                          {}, config.tracking_budget, factory);
      previous_observations = snapshot->FindFrame(0)->observations;
      previous_observations.resize(first_track_limit);
    }
  };
  keyframe::ProcessEuroc(dataset, output / "on", config, hooks);
  const auto on = Read(output / "on/run.json");
  Check(compared == 7 && removed > 0,
        "Real integration fixture must exercise rejected normal candidates");
  Check(on.find("\"temporal_cycle\":{\"enabled\":true") != std::string::npos &&
            on.find("\"right_tracks_attempted\":0") == std::string::npos,
        "Enabled native manifest must report real right temporal coverage");
  Check(
      Counter(on, "right_tracks_attempted") > 0 &&
          Counter(on, "right_tracks_valid") <=
              Counter(on, "right_tracks_attempted") &&
          Counter(on, "measurement_checks") > 0 &&
          Counter(on, "unassessable_checks") > 0 &&
          Counter(on, "rejection_events") > 0 &&
          Counter(on, "rejection_events") <= Counter(on, "measurement_checks"),
      "Native manifest must report meaningful and bounded event coverage");
  RecoveryEntry(output);
  AnchorRollback(dataset, output);
}
}  // namespace
int main(int argc, char** argv) {
  try {
    cv::setNumThreads(1);
    if (argc == 3 && std::string(argv[1]) == "--tracking-contracts") {
      const std::filesystem::path root = argv[2];
      keyframe_test::Fixture(root / "input");
      RecoveryEntry(root);
      AnchorRollback(root / "input", root);
      return 0;
    }
    IndependentRightPath();
    MissingAndDuplicateHistory();
    OcclusionAndBounds();
    MalformedIsTransactional();
    if (argc >= 2 && std::string(argv[1]) != "--pipeline-only") {
      EarlyReplayRejection(argv[1]);
      BaselineClearsCycle(argv[1]);
    }
    if (argc >= 4) PipelineChecks(argv[2], argv[3]);
    std::cout << "Temporal cycle checks passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
