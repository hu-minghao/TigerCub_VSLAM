#include <cmath>
#include <iostream>
#include <map>
#include <sstream>

#include "extras/vslam_keyframe_localization/frontend_telemetry.h"
#include "extras/vslam_keyframe_localization/runtime_data.h"
#include "extras/vslam_keyframe_localization/tracking_result.h"
#include "keyframe_frontend_fixture.h"
namespace {
using namespace keyframe;
using keyframe_test::Check;
using Row = std::map<std::string, std::string>;
std::vector<std::string> Split(const std::string& s) {
  std::vector<std::string> fields;
  size_t start = 0;
  for (size_t i = 0; i <= s.size(); ++i)
    if (i == s.size() || s[i] == ',') {
      fields.push_back(s.substr(start, i - start));
      start = i + 1;
    }
  return fields;
}
std::vector<Row> Csv(const std::filesystem::path& path) {
  std::ifstream in(path);
  Check(bool(in), "CSV missing");
  std::string line;
  std::getline(in, line);
  auto keys = Split(line);
  std::vector<Row> rows;
  while (std::getline(in, line)) {
    auto values = Split(line);
    Check(keys.size() == values.size(), "CSV column count mismatch");
    Row row;
    for (size_t i = 0; i < keys.size(); ++i) row[keys[i]] = values[i];
    rows.push_back(std::move(row));
  }
  return rows;
}
void FlushFailure(const std::filesystem::path& root) {
  FrontendTelemetry telemetry(root, true);
  std::filesystem::create_symlink("/dev/full", root / "backend_load.csv");
  BackendResources resources;
  resources.optimization =
      BackendLoadFeedback{BackendOptimizationMode::kDisabled,
                          0,
                          std::chrono::steady_clock::now(),
                          {}};
  telemetry.RecordBackendLoad(0, "after_boundary", {}, resources);
  bool failed = false;
  try {
    telemetry.FlushBackendLoad();
  } catch (const std::runtime_error&) {
    failed = true;
  }
  Check(failed, "backend log flush silently ignored write failure");
}
void Pipeline(const std::filesystem::path& root) {
  keyframe_test::Fixture(root / "input");
  std::vector<std::pair<int64_t, bool>> reference;
  for (const std::string mode :
       {"disabled", "background", "synchronous", "off"}) {
    StereoConfig config;
    config.max_frames = 3;
    config.features = 400;
    config.keyframe_gap = 1;
    config.ba_iterations = 2;
    config.bundle_adjustment = mode != "disabled" && mode != "off";
    config.dense_local_adjustment = mode == "synchronous";
    config.profile_frontend = mode != "off";
    config.save_map = mode == "disabled";
    std::vector<std::pair<int64_t, bool>> results;
    PipelineHooks hooks;
    hooks.tracking = [&](const TrackingResult& r) {
      results.emplace_back(r.frame.timestamp, r.pose_valid);
    };
    const auto output = root / mode;
    ProcessEuroc(root / "input", output, config, hooks);
    Check(results.size() == 3, "tracking publication count changed");
    if (reference.empty()) reference = results;
    Check(results == reference,
          "load sampling changed timestamps or pose validity");
    if (mode == "off") {
      Check(!std::filesystem::exists(output / "backend_load.csv"),
            "profiling off created backend load log");
      continue;
    }
    auto rows = Csv(output / "backend_load.csv");
    auto budgets = Csv(output / "tracking_budget.csv");
    Check(rows.size() == 9 && budgets.size() == 3,
          "expected exactly three load rows per completed live frame");
    const char* phases[] = {"after_boundary", "before_admission",
                            "after_update"};
    long long previous_refresh = 0;
    for (size_t i = 0; i < rows.size(); ++i) {
      auto& r = rows[i];
      Check(r.at("frame") == std::to_string(i / 3) &&
                r.at("sample") == phases[i % 3] && r.at("mode") == mode,
            "phase/frame/mode ordering wrong");
      const auto source = std::stoll(r.at("source_sample_ns"));
      const auto refresh = std::stoll(r.at("refresh_ns"));
      Check(source > 0 && refresh >= source && refresh >= previous_refresh &&
                std::stod(r.at("sample_age_ms")) >= 0,
            "sample freshness clocks invalid");
      previous_refresh = refresh;
      for (const auto& field : r)
        if (field.first != "sample" && field.first != "mode" &&
            !field.second.empty())
          Check(std::isfinite(std::stod(field.second)),
                "nonfinite scalar in load CSV");
      if (i == 0 && mode == "background") {
        Check(r.at("queued") == "0" && r.at("running") == "0" &&
                  r.at("result_ready") == "0" &&
                  r.at("oldest_job_age_ms").empty() &&
                  r.at("solve_ms").empty() && r.at("usable").empty(),
              "idle background worker invented job history");
      }
      if (mode != "background")
        for (const auto* name :
             {"queued", "running", "result_ready", "stopping",
              "submission_available", "oldest_job_age_ms", "solve_ms", "usable",
              "active_frames", "fixed_frames", "ordinary_frames", "points",
              "observations", "scanned_frames", "scanned_observations",
              "iteration_limit"})
          Check(r.at(name).empty(),
                "nonbackground mode invented worker measurement");
      if (i % 3 == 1 && i / 3 > 0) {
        const auto& budget = budgets[i / 3];
        Check(
            r.at("map_revision") == budget.at("map_revision") &&
                r.at("geometry_generation") == budget.at("geometry_generation"),
            "before_admission does not join tracking source token");
      }
    }
    if (mode == "disabled") {
      config.save_map = false;
      config.map_input = output / "visual_map.bin";
      ProcessEuroc(root / "input", root / "replay", config, {});
      Check(!std::filesystem::exists(root / "replay/backend_load.csv"),
            "archive replay fabricated live samples");
    }
  }
}
}  // namespace
int main(int argc, char** argv) {
  try {
    Check(argc == 2, "root required");
    std::filesystem::remove_all(argv[1]);
    FlushFailure(std::filesystem::path(argv[1]) / "flush_failure");
    Pipeline(argv[1]);
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
