#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <unordered_map>

#include "extras/vslam_keyframe_localization/runtime_data.h"
#include "extras/vslam_keyframe_localization/stereo_archive.h"
#include "keyframe_frontend_fixture.h"

using namespace keyframe;
using keyframe_test::Check;
namespace {
std::string Text(const std::filesystem::path& path) {
  std::ifstream f(path);
  Check(bool(f), "missing output");
  return {std::istreambuf_iterator<char>(f), {}};
}
size_t Count(const std::string& text, const std::string& key) {
  const auto start = text.find('"' + key + "\":");
  Check(start != std::string::npos, "missing JSON counter");
  return std::stoull(text.substr(start + key.size() + 3));
}
using Row = std::unordered_map<std::string, std::string>;
std::vector<Row> Csv(const std::filesystem::path& path) {
  std::istringstream input(Text(path));
  std::string line, value;
  std::getline(input, line);
  std::istringstream header(line);
  std::vector<std::string> names;
  while (std::getline(header, value, ',')) names.push_back(value);
  std::vector<Row> rows;
  while (std::getline(input, line)) {
    std::istringstream fields(line);
    Row row;
    for (const auto& name : names) {
      std::getline(fields, value, ',');
      row[name] = value;
    }
    rows.push_back(row);
  }
  return rows;
}
void Run(const std::filesystem::path& input,
         const std::filesystem::path& output, StereoImageMode mode,
         bool profile, bool ba = false,
         const std::filesystem::path& archive = {}) {
  StereoConfig c;
  c.image_mode = mode;
  c.max_frames = 4;
  c.features = 500;
  c.keyframe_gap = 2;
  c.bundle_adjustment = ba;
  c.ba_iterations = 2;
  c.profile_frontend = profile;
  c.save_map = mode == StereoImageMode::kRectified;
  c.map_input = archive;
  size_t observations = 0;
  bool finished = false;
  PipelineHooks hooks;
  hooks.finished = [&](const auto& frames, const auto& points, const auto&) {
    const auto json = Text(output / "landmark_quality.json");
    Check(json.find("\"completed\":true") != std::string::npos &&
              Count(json, "raw_points") == points.size() &&
              Count(json, "canonical_points") == points.size() &&
              Count(json, "scanned_frames") == frames.size(),
          "finished hook saw missing/inconsistent report");
    for (const auto& frame : frames) observations += frame.observations.size();
    Check(Count(json, "scanned_observations") == observations,
          "final report observation count mismatch");
    const char* source = !archive.empty() ? "archive_unknown"
                         : mode == StereoImageMode::kRectified
                             ? "rectified_stereo_seed"
                             : "raw_stereo_seed";
    Check(Count(json, source) == points.size(),
          "production origin provenance lost");
    if (profile) {
      const auto rows = Csv(output / "landmark_quality.csv");
      Check(rows.size() == points.size(), "CSV did not retain raw slots");
      for (size_t point = 0; point < points.size(); ++point) {
        size_t support = 0, keyframes = 0;
        for (const auto& frame : frames) {
          const bool seen =
              std::any_of(frame.observations.begin(), frame.observations.end(),
                          [&](const auto& o) {
                            return o.point == static_cast<int>(point);
                          });
          support += seen;
          keyframes += seen && frame.keyframe;
        }
        Check(std::stoull(rows[point].at("raw_frames")) == support &&
                  std::stoull(rows[point].at("raw_keyframes")) == keyframes,
              "CSV support differs from formal final frames");
        Check(rows[point].at("source") == source &&
                  (archive.empty()
                       ? rows[point].at("birth_reason") == "available"
                       : rows[point].at("birth_reason") == "unknown_birth"),
              "birth quality lost after final refinement or replay guessed "
              "birth");
      }
    } else {
      Check(!std::filesystem::exists(output / "landmark_quality.csv"),
            "profile off wrote point rows");
    }
    finished = true;
  };
  ProcessEuroc(input, output, c, hooks);
  const auto report = Text(output / "landmark_quality.json");
  const auto run = Text(output / "run.json");
  Check(
      finished && Count(report, "raw_points") == Count(run, "landmarks") &&
          Count(report, "scanned_observations") ==
              Count(Text(output / "observation_index.json"), "posting_entries"),
      "report/run/M1 index final totals differ");
  if (c.save_map) {
    const auto map = LoadStereoArchive(output / "visual_map.bin");
    Check(map.points.size() == Count(report, "raw_points") &&
              map.frames.size() == Count(report, "scanned_frames"),
          "report/archive slots differ");
  }
}
void Failure(const std::filesystem::path& input,
             const std::filesystem::path& output, bool cancel) {
  StereoConfig c;
  c.max_frames = 2;
  c.features = 400;
  c.bundle_adjustment = false;
  c.profile_frontend = true;
  PipelineHooks hooks;
  hooks.started = [&](const auto&, int) {
    if (!cancel)
      std::filesystem::create_directories(output / "landmark_quality.csv");
  };
  bool finished = false;
  hooks.finished = [&](const auto&, const auto&, const auto&) {
    finished = true;
  };
  hooks.cancel_checkpoint = [&] {
    if (cancel && std::filesystem::exists(output / "trajectory.csv"))
      throw std::runtime_error("report cancellation");
  };
  bool threw = false;
  try {
    ProcessEuroc(input, output, c, hooks);
  } catch (const std::runtime_error& e) {
    threw = true;
    if (cancel)
      Check(std::string(e.what()) == "report cancellation",
            "report replaced cancel exception");
  }
  Check(threw && !finished &&
            Text(output / "run.json").find("\"completed\":false") !=
                std::string::npos &&
            !std::filesystem::exists(output / "landmark_quality.json"),
        "failed/cancelled report completed the run");
}
void ReuseOutput(const std::filesystem::path& input,
                 const std::filesystem::path& output) {
  StereoConfig c;
  c.max_frames = 2;
  c.features = 400;
  c.bundle_adjustment = false;
  c.profile_frontend = true;
  ProcessEuroc(input, output, c);
  const auto old = Text(output / "landmark_quality.json");
  Check(Count(old, "scanned_frames") == 2 &&
            Csv(output / "landmark_quality.csv").size() ==
                Count(old, "raw_points"),
        "reuse fixture missing completed profiled output");
  std::ofstream(output / "landmark_quality.json.pending") << "old pending";
  c.max_frames = 1;
  c.profile_frontend = false;
  PipelineHooks hooks;
  hooks.finished = [&](const auto& frames, const auto& points, const auto&) {
    const auto current = Text(output / "landmark_quality.json");
    Check(
        Count(current, "scanned_frames") == frames.size() &&
            frames.size() == 1 &&
            Count(current, "raw_points") == points.size() &&
            !std::filesystem::exists(output / "landmark_quality.csv") &&
            !std::filesystem::exists(output / "landmark_quality.json.pending"),
        "reused non-profile output exposed stale quality artifacts");
  };
  ProcessEuroc(input, output, c, hooks);
}
void ReuseIncomplete(const std::filesystem::path& input,
                     const std::filesystem::path& output, bool cancel) {
  StereoConfig c;
  c.max_frames = 2;
  c.features = 400;
  c.bundle_adjustment = false;
  c.profile_frontend = true;
  ProcessEuroc(input, output, c);
  std::ofstream(output / "landmark_quality.json.pending") << "old pending";
  PipelineHooks hooks;
  bool started = false, finished = false;
  hooks.started = [&](const auto&, int) {
    started = true;
    Check(
        !std::filesystem::exists(output / "landmark_quality.json") &&
            !std::filesystem::exists(output / "landmark_quality.csv") &&
            !std::filesystem::exists(output / "landmark_quality.json.pending"),
        "accepted run did not invalidate previous quality artifacts");
    if (!cancel)
      std::filesystem::create_directories(output / "landmark_quality.csv");
  };
  hooks.finished = [&](const auto&, const auto&, const auto&) {
    finished = true;
  };
  hooks.cancel_checkpoint = [&] {
    if (cancel) throw std::runtime_error("reuse cancellation");
  };
  bool threw = false;
  try {
    ProcessEuroc(input, output, c, hooks);
  } catch (const std::runtime_error& e) {
    threw = true;
    if (cancel)
      Check(std::string(e.what()) == "reuse cancellation",
            "reused cancel changed exception");
    else
      Check(std::string(e.what()) == "Cannot open landmark quality CSV",
            "reused report failure changed exception");
  }
  Check(
      threw && started && !finished &&
          Text(output / "run.json").find("\"completed\":false") !=
              std::string::npos &&
          !std::filesystem::exists(output / "landmark_quality.json") &&
          !std::filesystem::exists(output / "landmark_quality.json.pending") &&
          (cancel ? !std::filesystem::exists(output / "landmark_quality.csv")
                  : std::filesystem::is_directory(output /
                                                  "landmark_quality.csv")),
      "reused incomplete run retained completed quality artifacts");
}
void CleanupFailure(const std::filesystem::path& input,
                    const std::filesystem::path& output) {
  StereoConfig c;
  c.max_frames = 1;
  c.features = 400;
  c.bundle_adjustment = false;
  c.profile_frontend = true;
  ProcessEuroc(input, output, c);
  const auto csv = output / "landmark_quality.csv";
  std::filesystem::remove(csv);
  std::filesystem::create_directory(csv);
  std::ofstream(csv / "preserve") << "unexpected directory contents";
  std::ofstream(output / "landmark_quality.json.pending") << "old pending";
  bool started = false, threw = false;
  PipelineHooks hooks;
  hooks.started = [&](const auto&, int) { started = true; };
  try {
    ProcessEuroc(input, output, c, hooks);
  } catch (const std::filesystem::filesystem_error&) {
    threw = true;
  }
  Check(
      threw && !started && std::filesystem::exists(csv / "preserve") &&
          !std::filesystem::exists(output / "landmark_quality.json") &&
          !std::filesystem::exists(output / "landmark_quality.json.pending") &&
          Text(output / "run.json").find("\"completed\":false") !=
              std::string::npos,
      "artifact cleanup failure was ignored or recursively deleted a "
      "directory");
}
}  // namespace
int main(int argc, char** argv) {
  try {
    Check(argc == 2, "root required");
    const std::filesystem::path root = argv[1];
    std::filesystem::remove_all(root);
    keyframe_test::Fixture(root / "input");
    Run(root / "input", root / "rectified", StereoImageMode::kRectified, true,
        true);
    Run(root / "input", root / "raw", StereoImageMode::kRawModel, true);
    Run(root / "input", root / "off", StereoImageMode::kRectified, false);
    Run(root / "input", root / "replay", StereoImageMode::kRectified, true,
        false, root / "rectified/visual_map.bin");
    ReuseOutput(root / "input", root / "reuse_profile");
    ReuseIncomplete(root / "input", root / "reuse_failure", false);
    ReuseIncomplete(root / "input", root / "reuse_cancel", true);
    CleanupFailure(root / "input", root / "cleanup_failure");
    Failure(root / "input", root / "failure", false);
    Failure(root / "input", root / "cancel", true);
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
