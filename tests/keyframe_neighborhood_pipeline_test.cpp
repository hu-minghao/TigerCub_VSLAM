#include <cmath>
#include <iostream>
#include <map>
#include <sstream>

#include "extras/vslam_keyframe_localization/frontend_telemetry.h"
#include "extras/vslam_keyframe_localization/stereo_run_summary.h"
#include "keyframe_frontend_fixture.h"

namespace {
using namespace keyframe;
using keyframe_test::Check;
using Row = std::map<std::string, std::string>;
std::vector<std::string> Split(const std::string& line) {
  std::vector<std::string> fields;
  std::istringstream input(line);
  std::string field;
  while (std::getline(input, field, ',')) fields.push_back(field);
  if (!line.empty() && line.back() == ',') fields.emplace_back();
  return fields;
}
std::vector<Row> Rows(const std::filesystem::path& path) {
  std::ifstream input(path);
  Check(bool(input), "expected neighborhood CSV");
  std::string line;
  std::getline(input, line);
  Check(line ==
            "frame,event,mode,candidate_frames,candidate_scans,active_scans,"
            "historical_scans,historical_frames,historical_observations,"
            "historical_shared_points,candidate_scan_truncated,"
            "no_historical_constraint,selection_ms",
        "neighborhood CSV contract changed");
  const auto fields = Split(line);
  std::vector<Row> rows;
  while (std::getline(input, line)) {
    const auto values = Split(line);
    Check(values.size() == fields.size(), "neighborhood row width changed");
    Row row;
    for (size_t i = 0; i < fields.size(); ++i) row[fields[i]] = values[i];
    rows.push_back(std::move(row));
  }
  return rows;
}
void Cli(std::vector<std::string> args) {
  std::vector<char*> argv;
  for (auto& arg : args) argv.push_back(arg.data());
  Check(RunEuroc(argv.size(), argv.data()) == 0, "production CLI failed");
}
void Run(const std::filesystem::path& root, const std::string& mode, bool raw,
         bool profiling, bool defer) {
  const auto output = root / (mode + (raw ? "-raw" : "-rectified") +
                              (profiling ? "-profiled" : "-unprofiled"));
  std::vector<std::string> args{"euroc",
                                "--euroc-dir",
                                (root / "input").string(),
                                "--output",
                                output.string(),
                                "--no-gui",
                                "--image-mode",
                                raw ? "raw" : "rectified",
                                "--ba-neighborhood",
                                mode,
                                "--max-frames",
                                "6",
                                "--features",
                                "400",
                                "--keyframe-gap",
                                "1",
                                "--ba-window",
                                "2",
                                "--ba-iterations",
                                "2",
                                "--no-global-ba",
                                "--cv-threads",
                                "1"};
  if (profiling) args.push_back("--profile-frontend");
  args.push_back(defer ? "--defer-local-ba" : "--no-realtime-priority");
  Cli(std::move(args));
  cv::FileStorage json((output / "run.json").string(), cv::FileStorage::READ);
  Check(json.isOpened() && int(json["completed"]) == 1 &&
            int(json["frames"]) == 6 && int(json["keyframes"]) >= 3,
        "production fixture must offer historical keyframes");
  Check(std::string(json["factor_kind"]) ==
            (raw ? "model_pixel" : "rectified_stereo"),
        "neighborhood changed the camera factor route");
  const auto n = json["local_ba_neighborhood"];
  Check(!n.empty() && std::string(n["mode"]) == mode &&
            int(n["candidate_frame_limit"]) == 64 &&
            int(n["candidate_scan_limit"]) == 24000 &&
            int(n["construction_scan_limit"]) == 24000,
        "neighborhood configuration is not traceable");
  Check(int(n["maximum_candidate_frames"]) > 0 &&
            int(n["maximum_candidate_scans"]) > 0 &&
            int(n["maximum_historical_frames"]) > 0 &&
            int(n["submitted_historical_observations"]) > 0 &&
            int(n["submitted_historical_shared_points"]) > 0,
        "production selection did not retain real shared history");
  Check(int(n["maximum_candidate_frames"]) <= 64 &&
            int(n["maximum_candidate_scans"]) <= 24000 &&
            int(n["maximum_active_scans"]) <= 24000 &&
            int(n["maximum_historical_scans"]) <= 6000 &&
            std::isfinite(double(n["maximum_selection_ms"])),
        "production neighborhood exceeded budgets or produced nonfinite time");
  Check(int(json["local_ba_schedule"]["enabled"]) == 1 &&
            std::filesystem::exists(output / "local_ba_neighborhood.csv") ==
                profiling,
        "profiling or scheduling changed independent neighborhood mode");
  if (!profiling) return;
  int observations = 0, shared = 0, no_history = 0, truncated = 0,
      submitted = 0;
  for (const auto& row : Rows(output / "local_ba_neighborhood.csv")) {
    Check(row.at("mode") == mode &&
              row.at("event").find("submit") != std::string::npos,
          "applied feedback was logged as a second selection");
    for (const auto& field : row)
      if (field.first != "event" && field.first != "mode")
        Check(std::isfinite(std::stod(field.second)) &&
                  std::stod(field.second) >= 0,
              "nonfinite or negative neighborhood diagnostic");
    std::ifstream feedback(output / "local_ba_feedback.csv");
    std::string line;
    std::getline(feedback, line);
    const auto header = Split(line);
    bool is_submitted = false, joined = false;
    while (std::getline(feedback, line)) {
      const auto fields = Split(line);
      Row sample;
      for (size_t i = 0; i < header.size(); ++i) sample[header[i]] = fields[i];
      if (sample["frame"] == row.at("frame") &&
          sample["event"] == row.at("event") &&
          (sample["submitted"] == "1" || sample["skipped"] == "1")) {
        is_submitted = sample["submitted"] == "1";
        joined = true;
        break;
      }
    }
    Check(joined, "diagnostic selection cannot join actual submit/skip event");
    if (!is_submitted) continue;
    ++submitted;
    observations += std::stoi(row.at("historical_observations"));
    shared += std::stoi(row.at("historical_shared_points"));
    no_history += std::stoi(row.at("no_historical_constraint"));
    truncated += std::stoi(row.at("candidate_scan_truncated"));
  }
  Check(submitted == int(json["local_ba_budget"]["submitted"]) &&
            observations == int(n["submitted_historical_observations"]) &&
            shared == int(n["submitted_historical_shared_points"]) &&
            no_history == int(n["submitted_no_historical_constraint"]) &&
            truncated == int(n["submitted_candidate_scan_truncated"]),
        "submitted summary totals disagree with selected windows");
}
void WriteFailure(const std::filesystem::path& root) {
  FrontendTelemetry telemetry(root, true);
  std::filesystem::create_symlink("/dev/full",
                                  root / "local_ba_neighborhood.csv");
  BundleSubmitMetrics selected;
  selected.submitted = true;
  selected.selection.neighborhood = LocalBaNeighborhood::kTemporal;
  bool rejected = false;
  try {
    // Finish can submit after the final frontend frame; errors must be checked
    // at the write rather than depending on another frame or the destructor.
    telemetry.RecordLocalBundle(4, "finish_submit", selected);
  } catch (const std::runtime_error&) {
    rejected = true;
  }
  Check(rejected,
        "finish neighborhood diagnostic silently ignored write failure");
}
void Legacy(const std::filesystem::path& root) {
  std::string reference;
  for (bool explicit_mode : {false, true}) {
    const auto output = root / (explicit_mode ? "explicit-legacy" : "default");
    std::vector<std::string> args{"euroc",
                                  "--euroc-dir",
                                  (root / "input").string(),
                                  "--output",
                                  output.string(),
                                  "--no-gui",
                                  "--no-ba",
                                  "--max-frames",
                                  "3",
                                  "--features",
                                  "400",
                                  "--profile-frontend",
                                  "--cv-threads",
                                  "1"};
    if (explicit_mode) {
      args.push_back("--ba-neighborhood");
      args.push_back("legacy");
    }
    Cli(std::move(args));
    cv::FileStorage json((output / "run.json").string(), cv::FileStorage::READ);
    Check(std::string(json["local_ba_neighborhood"]["mode"]) == "legacy" &&
              !std::filesystem::exists(output / "local_ba_neighborhood.csv"),
          "legacy default created new neighborhood diagnostics");
    std::ifstream input(output / "trajectory.csv");
    const std::string trajectory(std::istreambuf_iterator<char>(input), {});
    if (explicit_mode)
      Check(reference == trajectory,
            "explicit legacy changed disabled baseline");
    else
      reference = trajectory;
  }
}
void Telemetry(const std::filesystem::path& root) {
  FrontendTelemetry telemetry(root, true);
  Check(!std::filesystem::exists(root / "local_ba_neighborhood.csv"),
        "neighborhood CSV must be lazy");
  BundleSubmitMetrics selected;
  selected.submitted = true;
  selected.selection.neighborhood = LocalBaNeighborhood::kTemporal;
  selected.selection.historical_observations = 7;
  selected.selection.historical_shared_points = 3;
  selected.selection.candidate_scan_truncated = true;
  selected.selection.selection_ms = .25;
  telemetry.RecordLocalBundle(4, "submit", selected);
  selected.submitted = false;
  selected.applied_previous = true;
  telemetry.RecordLocalBundle(5, "boundary", selected);
  telemetry.FlushBackendLoad();
  Check(Rows(root / "local_ba_neighborhood.csv").size() == 1,
        "applied feedback duplicated a selected window");
  StereoRunSummaryContext context;
  context.local_ba_statistics = telemetry.local_ba_statistics();
  context.config.local_ba_budget.neighborhood = LocalBaNeighborhood::kTemporal;
  WriteStereoRunSummary(root, context);
  cv::FileStorage json((root / "run.json").string(), cv::FileStorage::READ);
  Check(
      int(json["local_ba_neighborhood"]["submitted_historical_observations"]) ==
              7 &&
          int(json["local_ba_neighborhood"]
                  ["submitted_historical_shared_points"]) == 3 &&
          int(json["local_ba_neighborhood"]
                  ["submitted_candidate_scan_truncated"]) == 1,
      "neighborhood summary double-counted apply feedback");
}
}  // namespace
int main(int argc, char** argv) {
  try {
    Check(argc == 2, "output root required");
    const std::filesystem::path root = argv[1];
    std::filesystem::remove_all(root);
    WriteFailure(root / "write-failure");
    Telemetry(root / "telemetry");
    keyframe_test::Fixture(root / "input");
    Legacy(root);
    for (const std::string mode : {"temporal", "covisibility"})
      for (bool raw : {false, true})
        for (bool profiling : {false, true})
          Run(root, mode, raw, profiling, raw != profiling);
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
