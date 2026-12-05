#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <thread>
#include <vector>

#include "keyframe_frontend_fixture.h"
#include "tiger_vslam/pipeline_diagnostics.h"
#include "tiger_vslam/runtime_data.h"
#include "tiger_vslam/stereo_archive.h"

namespace {
using namespace keyframe;
using keyframe_test::Check;
std::string Text(const std::filesystem::path& path) {
  std::ifstream input(path);
  Check(bool(input), "missing diagnostic output");
  return {std::istreambuf_iterator<char>(input), {}};
}
std::string JsonField(const std::string& json, const std::string& key) {
  const auto begin = json.find("\"" + key + "\":");
  Check(begin != std::string::npos, "missing JSON field");
  const auto value = begin + key.size() + 3;
  const auto end = json.find_first_of(",}", value);
  return json.substr(value, end - value);
}
int Cli(const std::filesystem::path& input, const std::filesystem::path& out,
        const std::string& pose_every = {}) {
  std::vector<std::string> args{"test",
                                "--euroc-dir",
                                input.string(),
                                "--output",
                                out.string(),
                                "--max-frames",
                                "3",
                                "--features",
                                "600",
                                "--no-ba",
                                "--no-global-ba",
                                "--no-gui",
                                "--record-optimization-stages"};
  if (!pose_every.empty()) {
    args.push_back("--pose-every");
    args.push_back(pose_every);
  }
  std::vector<char*> argv;
  for (auto& a : args) argv.push_back(a.data());
  return RunEuroc(argv.size(), argv.data());
}
std::vector<std::string> PoseLines(const std::filesystem::path& log) {
  std::istringstream input(Text(log));
  std::vector<std::string> poses;
  std::string line;
  while (std::getline(input, line))
    if (line.find(" INFO pose ") != std::string::npos)
      poses.push_back(std::move(line));
  return poses;
}
std::vector<std::vector<std::string>> Csv(const std::filesystem::path& path) {
  std::istringstream input(Text(path));
  std::vector<std::vector<std::string>> result;
  std::string line;
  while (std::getline(input, line)) {
    std::vector<std::string> fields;
    std::istringstream row(line);
    std::string value;
    while (std::getline(row, value, ',')) fields.push_back(value);
    result.push_back(std::move(fields));
  }
  return result;
}
void PublicationClock(const std::filesystem::path& output) {
  using Clock = PipelineDiagnostics::Clock;
  const auto origin = Clock::now();
  PipelineDiagnostics log(output, Matrix3::Identity(), origin);
  Check(!std::filesystem::exists(output), "diagnostics must open lazily");
  TrackingResult valid;
  valid.frame.timestamp = 1000000000LL;
  valid.pose_valid = true;
  log.BeginFrame(Clock::now(), 12.5);
  log.Record(valid);
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  valid.frame.id = 1;
  valid.frame.timestamp += 50000000;
  valid.pose_valid = false;
  log.BeginFrame(Clock::now(), 30);
  log.Record(valid);
  const auto times = Csv(output / "publication.csv");
  Check(times.size() == 3 &&
            times[0] ==
                std::vector<std::string>{
                    "frame", "timestamp_ns", "pose_valid", "publish_elapsed_ms",
                    "compute_to_publish_ms", "publish_interval_ms",
                    "before_frame_wait_ms"},
        "publication schema or count changed");
  Check(times[1][5].empty() && std::stod(times[1][6]) == 12.5 &&
            std::stod(times[2][5]) >= 30 && std::stod(times[2][6]) == 30 &&
            std::stod(times[2][4]) >= 0 &&
            std::stod(times[2][4]) < std::stod(times[2][5]) &&
            times[2][2] == "0",
        "publication interval/wait/invalid semantics wrong");
  const auto tum = Text(output / "early_tracking.tum");
  Check(Csv(output / "early_tracking.csv")[2][8] == "0" &&
            std::count(tum.begin(), tum.end(), '\n') == 1,
        "Lost became a valid pose");
}
void HookBoundary(const std::filesystem::path& input,
                  const std::filesystem::path& output, StereoImageMode mode) {
  StereoConfig config;
  config.image_mode = mode;
  config.max_frames = 3;
  config.features = 600;
  config.keyframe_gap = 1;
  config.bundle_adjustment = false;
  config.record_optimization_stages = true;
  int calls = 0, mapped = 0;
  std::vector<std::string> saved;
  PipelineHooks hooks;
  hooks.before_frame = [] {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  };
  hooks.tracking = [&](const TrackingResult& result) {
    const auto rows = Csv(output / "early_tracking.csv");
    Check(mapped == calls && rows.size() == size_t(calls + 2) &&
              rows.back()[0] == std::to_string(result.frame.timestamp) &&
              rows.back()[8] == "1" &&
              rows.back()[9] == (result.frame.keyframe ? "1" : "0"),
          "diagnostics must capture exactly once at early callback");
    saved.push_back(Text(output / "early_tracking.csv"));
    ++calls;
  };
  hooks.frame = [&](const auto&, const auto&, const auto&, const auto&,
                    const auto&) {
    Check(calls == mapped + 1 &&
              Text(output / "early_tracking.csv") == saved.back(),
          "mapping mutated published diagnostic row");
    ++mapped;
  };
  ProcessEuroc(input, output, config, hooks);
  Check(calls == 3 && mapped == 3, "missing publication callback");
  const auto publication = Csv(output / "publication.csv");
  Check(publication.size() == 4 && publication[1][5].empty(),
        "missing timestamps or first interval fabricated");
  for (size_t i = 1; i < publication.size(); ++i)
    Check(
        std::stod(publication[i][6]) >= 10 && std::stod(publication[i][4]) >= 0,
        "explicit before_frame wait not recorded");
  int consumer_calls = 0;
  hooks.frame = {};
  hooks.tracking = [&](const auto&) {
    ++consumer_calls;
    throw std::runtime_error("consumer");
  };
  try {
    ProcessEuroc(input, output / "consumer", config, hooks);
    Check(false, "consumer exception swallowed");
  } catch (const std::runtime_error& e) {
    Check(std::string(e.what()) == "consumer", "consumer exception replaced");
  }
  Check(consumer_calls == 1 &&
            Csv(output / "consumer/publication.csv").size() == 2,
        "consumer exception recursively published Lost");
}
void PhotometricStageOrder(const std::filesystem::path& input,
                           const std::filesystem::path& output) {
  StereoConfig config;
  config.max_frames = 3;
  config.ba_iterations = config.global_iterations = 2;
  config.record_optimization_stages = true;
  config.photometric_bundle = true;
  const auto exists = [&](const std::string& stage) {
    return std::filesystem::exists(output / "optimization_stages" / stage /
                                   "stage.json");
  };
  bool photometric = false, refinement = false;
  PipelineHooks hooks;
  hooks.stage = [&](const std::string& stage, int, int) {
    if (stage == "photometric_ba") {
      Check(exists("post_local_mapping") && !exists("post_photometric"),
            "local mapping snapshot must precede photometric BA");
      photometric = true;
    }
    if (stage == "refining") {
      Check(photometric && exists("post_photometric") && !exists("post_refine"),
            "photometric BA snapshot must precede ordinary-frame refinement");
      refinement = true;
    }
  };
  ProcessEuroc(input, output, config, hooks);
  Check(refinement && exists("post_refine"),
        "photometric refinement diagnostics incomplete");
}
void Replay(const std::filesystem::path& input,
            const std::filesystem::path& output) {
  StereoConfig config;
  config.max_frames = 3;
  config.features = 600;
  config.bundle_adjustment = false;
  config.save_map = true;
  ProcessEuroc(input, output / "source", config);
  config.map_input = output / "source/online_map.bin";
  config.record_optimization_stages = true;
  ProcessEuroc(input, output / "replay", config);
  Check(std::filesystem::exists(
            output /
            "replay/optimization_stages/post_local_mapping/stage.json") &&
            !std::filesystem::exists(output / "replay/early_tracking.csv") &&
            !std::filesystem::exists(output / "replay/early_tracking.tum") &&
            !std::filesystem::exists(output / "replay/publication.csv"),
        "archive-only diagnostics created empty publication files");
  Check(Text(output / "source/trajectory.csv") ==
            Text(output / "replay/trajectory.csv"),
        "archive snapshot instrumentation changed poses");
}
}  // namespace
int main(int argc, char** argv) {
  try {
    Check(argc == 2, "root required");
    const std::filesystem::path root = argv[1];
    std::filesystem::remove_all(root);
    keyframe_test::Fixture(root / "input");
    StereoConfig standard;
    standard.max_frames = 3;
    standard.record_optimization_stages = true;
    const auto standard_output = root / "standard_finish";
    const auto stale_stage =
        standard_output / "optimization_stages/post_final_loop";
    std::filesystem::create_directories(stale_stage);
    std::ofstream(stale_stage / "stage.json") << "previous run";
    ProcessEuroc(root / "input", standard_output, standard);
    const auto standard_report = Text(standard_output / "run.json");
    const auto final_loops =
        Text(standard_output / "final_loop_refinement.json");
    Check(
        JsonField(final_loops, "new_loops") == "0" &&
            JsonField(final_loops, "solve_attempted") == "false" &&
            JsonField(final_loops, "committed") == "false" &&
            JsonField(final_loops, "keyframes_queried") ==
                JsonField(standard_report, "keyframes") &&
            JsonField(final_loops, "source_map_revision") ==
                JsonField(final_loops, "map_revision") &&
            !std::filesystem::exists(stale_stage),
        "A loop-free rescan must visit keyframes and preserve the source map");
    Check(
        standard_report.find("\"global_ba\"") == std::string::npos &&
            std::stod(JsonField(standard_report, "ordinary_refine_ms")) == 0 &&
            Text(standard_output / "progress.csv") ==
                Text(standard_output / "trajectory.csv"),
        "Default finalization must publish after local BA without refitting");
    PublicationClock(root / "clock");
    HookBoundary(root / "input", root / "hooks", StereoImageMode::kRectified);
    HookBoundary(root / "input", root / "raw_hooks",
                 StereoImageMode::kRawModel);
    PhotometricStageOrder(root / "input", root / "photometric");
    Replay(root / "input", root / "archive");
    Check(Cli(root / "input", root / "enabled") == 0, "diagnostic CLI failed");
    const auto default_poses = PoseLines(root / "enabled/run.log");
    Check(default_poses.size() == 1 &&
              default_poses[0].find("frame=0 ") != std::string::npos,
          "default pose sampling must include the first frame");
    Check(Cli(root / "input", root / "sampled_poses", "2") == 0,
          "pose sampling CLI failed");
    const auto poses = PoseLines(root / "sampled_poses/run.log");
    Check(poses.size() == 2 && poses[0].find("frame=0 ") != std::string::npos &&
              poses[1].find("frame=2 ") != std::string::npos &&
              poses[1].find("timestamp_ns=") != std::string::npos &&
              poses[1].find("tracking=") != std::string::npos &&
              poses[1].find("map_xyz_m=[") != std::string::npos &&
              poses[1].find("map_qxyzw=[") != std::string::npos,
          "sampled pose logs must include position and orientation");
    Check(Cli(root / "input", root / "silent_poses", "0") == 0 &&
              PoseLines(root / "silent_poses/run.log").empty(),
          "zero should disable pose logging");
    for (const auto* invalid : {"-1", "2x", "999999999999"}) {
      try {
        Cli(root / "input", root / "invalid_poses", invalid);
        Check(false, "invalid pose interval accepted");
      } catch (const std::invalid_argument& error) {
        Check(std::string(error.what()).find("--pose-every") !=
                  std::string::npos,
              "invalid pose interval reported as another error");
      }
    }
    for (const auto* stage : {"post_local_mapping"}) {
      const auto dir = root / "enabled/optimization_stages" / stage;
      const auto metadata = Text(dir / "stage.json");
      for (const auto* key :
           {"\"completed\":false", "\"diagnostic_snapshot\":true",
            "\"operation_enabled\":true",
            "\"session_id\":", "\"source_calibration_fingerprint\":",
            "\"working_calibration_fingerprint\":", "\"noise_version\":",
            "\"frames\":3", "\"landmarks\":"})
        Check(metadata.find(key) != std::string::npos,
              "missing stage identity");
      for (const auto* identity :
           {"session_id", "source_calibration_fingerprint",
            "working_calibration_fingerprint", "noise_version"})
        Check(JsonField(metadata, identity) ==
                  JsonField(Text(root / "enabled/run.json"), identity),
              "stage identity differs from production run");
      Check(JsonField(metadata, "stage") == "\"" + std::string(stage) + "\"",
            "stage metadata mislabeled");
      Check(
          Text(dir / "trajectory.csv") == Text(root / "enabled/trajectory.csv"),
          "disabled final optimization changed a diagnostic trajectory");
    }
    Check(Text(root / "enabled/run.json")
                  .find("\"record_optimization_stages\":true") !=
              std::string::npos,
          "run summary omitted diagnostic flag");
    StereoConfig config;
    config.max_frames = 3;
    config.features = 600;
    config.bundle_adjustment = false;
    ProcessEuroc(root / "input", root / "disabled", config);
    Check(!std::filesystem::exists(root / "disabled/optimization_stages") &&
              !std::filesystem::exists(root / "disabled/early_tracking.csv") &&
              !std::filesystem::exists(root / "disabled/publication.csv"),
          "diagnostics must default off");
    Check(Text(root / "disabled/trajectory.csv") ==
              Text(root / "enabled/trajectory.csv"),
          "diagnostic flag changed numeric estimation");
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
