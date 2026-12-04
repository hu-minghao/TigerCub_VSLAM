#include <cmath>
#include <iostream>
#include <map>
#include <set>
#include <sstream>

#include "extras/vslam_keyframe_localization/local_mapping_backend.h"
#include "extras/vslam_keyframe_localization/runtime_data.h"
#include "keyframe_frontend_fixture.h"

namespace {
using namespace keyframe;
using keyframe_test::Check;
using Row = std::map<std::string, std::string>;
std::vector<std::string> Split(const std::string& line) {
  std::vector<std::string> fields;
  std::istringstream input(line);
  std::string value;
  while (std::getline(input, value, ',')) fields.push_back(value);
  if (!line.empty() && line.back() == ',') fields.emplace_back();
  return fields;
}
std::vector<Row> Csv(const std::filesystem::path& path, size_t columns) {
  std::ifstream input(path);
  Check(bool(input), "expected diagnostic CSV");
  std::string line;
  std::getline(input, line);
  const auto names = Split(line);
  Check(names.size() == columns, "diagnostic CSV schema changed");
  std::vector<Row> rows;
  while (std::getline(input, line)) {
    const auto fields = Split(line);
    Check(fields.size() == columns, "diagnostic CSV row width changed");
    Row row;
    for (size_t i = 0; i < columns; ++i) row[names[i]] = fields[i];
    rows.push_back(std::move(row));
  }
  return rows;
}
void Verify(const std::filesystem::path& output, bool enabled, bool profiling,
            size_t keyframes) {
  cv::FileStorage json((output / "run.json").string(), cv::FileStorage::READ);
  Check(json.isOpened() && int(json["completed"]) == 1,
        "synthetic production pipeline did not complete");
  const auto schedule = json["local_ba_schedule"];
  Check(!schedule.empty() && int(schedule["enabled"]) == enabled &&
            int(schedule["pending"]) == 0,
        "scheduler summary missing, incorrect mode or undrained intent");
  const int requested = int(schedule["requested"]);
  const int submitted = int(schedule["submitted"]);
  const int skipped = int(schedule["skipped"]);
  Check(requested == int(schedule["superseded"]) + submitted + skipped +
                         int(schedule["cancelled"]),
        "production scheduler lost or duplicated request terminals");
  Check(std::isfinite(double(schedule["drain_ms"])) &&
            double(schedule["drain_ms"]) >= 0,
        "scheduler drain duration invalid");
  if (enabled) {
    Check(requested == static_cast<int>(keyframes) && keyframes >= 2,
          "every committed keyframe must request optional BA exactly once");
    Check(submitted > 0 &&
              int(json["local_ba_budget"]["submitted"]) == submitted &&
              int(json["local_ba_budget"]["applied"]) +
                      int(json["local_ba_budget"]["stale_rejected"]) ==
                  submitted,
          "BA submissions and consumed results must be accounted once");
    Check(int(json["local_ba_budget"]["skipped"]) == skipped,
          "scheduler fabricated skipped feedback or submission metrics");
  } else {
    Check(requested == 0 && submitted == 0 && skipped == 0,
          "disabled scheduling produced requests");
  }
  Check(std::filesystem::exists(output / "local_ba_schedule.csv") ==
            (enabled && profiling),
        "schedule diagnostics must be opt-in and profiling-only");
  if (!enabled || !profiling) return;
  auto rows = Csv(output / "local_ba_schedule.csv", 11);
  std::set<std::string> requests, terminals;
  int deferred = 0, submitted_rows = 0;
  for (const auto& row : rows) {
    const auto& event = row.at("event");
    const auto& serial = row.at("request");
    const double wait = std::stod(row.at("wait_ms"));
    Check(std::isfinite(wait) && wait >= 0, "invalid schedule wait duration");
    if (event == "requested")
      Check(requests.insert(serial).second, "duplicate request event");
    else if (event == "deferred")
      ++deferred;
    else
      Check(terminals.insert(serial).second, "duplicate request terminal");
    if (event == "submitted") {
      ++submitted_rows;
      Check(!row.at("submit_revision").empty() &&
                !row.at("submit_geometry_generation").empty() &&
                std::stoi(row.at("service_frame")) >=
                    std::stoi(row.at("trigger_frame")),
            "submission lacks actual current source provenance");
    } else {
      Check(row.at("submit_revision").empty() &&
                row.at("submit_geometry_generation").empty(),
            "non-submission fabricated submit provenance");
    }
  }
  Check(requests == terminals && requests.size() == keyframes &&
            submitted_rows == submitted &&
            deferred == int(schedule["deferred"]),
        "schedule events do not agree with completed manifest");
  Check(Csv(output / "backend_load.csv", 27).size() == 18,
        "deferred scheduler changed B1 load diagnostic contract");
}
void Run(const std::filesystem::path& root, const std::string& mode) {
  StereoConfig config;
  config.max_frames = 6;
  config.features = 400;
  config.keyframe_gap = 1;
  config.ba_iterations = 2;
  config.defer_local_ba = mode == "enabled" || mode == "unprofiled";
  if (mode == "off") config.realtime_priority = false;
  config.profile_frontend = mode != "unprofiled";
  config.bundle_adjustment = mode != "disabled";
  config.dense_local_adjustment = mode == "synchronous";
  config.save_map = mode == "disabled";
  size_t admitted = 0, processed = 0, final_keyframes = 0;
  size_t final_frames = 0, final_postings = 0;
  PipelineHooks hooks;
  hooks.keyframe = [&](const KeyframeEvent& event) {
    admitted += event.stage == KeyframeStage::kAccepted;
    processed += event.stage == KeyframeStage::kProcessed;
  };
  hooks.finished = [&](const auto& frames, const auto&, const auto& keyframes) {
    Check(frames.size() == 6, "BA scheduling lost formal frame commits");
    final_keyframes = keyframes.size();
    final_frames = frames.size();
    for (const auto& frame : frames) {
      std::set<int> points;
      for (const auto& observation : frame.observations)
        points.insert(observation.point);
      final_postings += points.size();
    }
  };
  const auto output = root / mode;
  ProcessEuroc(root / "input", output, config, hooks);
  cv::FileStorage index((output / "observation_index.json").string(),
                        cv::FileStorage::READ);
  Check(index.isOpened() && int(index["stored_frames"]) == int(final_frames) &&
            int(index["posting_entries"]) == int(final_postings),
        "production observation index differs from final formal map");
  Check(admitted == processed && processed == final_keyframes,
        "optional scheduling prevented admitted keyframe processing");
  Verify(output, config.bundle_adjustment && !config.dense_local_adjustment,
         config.profile_frontend, final_keyframes);
  if (mode == "disabled") {
    config.save_map = false;
    config.map_input = output / "visual_map.bin";
    ProcessEuroc(root / "input", root / "replay", config);
    Verify(root / "replay", false, true, final_keyframes);
  }
}
}  // namespace
int main(int argc, char** argv) {
  try {
    Check(argc == 2, "output root required");
    const std::filesystem::path root = argv[1];
    std::filesystem::remove_all(root);
    keyframe_test::Fixture(root / "input");
    for (const std::string mode :
         {"default", "enabled", "unprofiled", "off", "disabled", "synchronous"})
      Run(root, mode);
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
