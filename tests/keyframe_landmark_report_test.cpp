#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>

#include "extras/vslam_keyframe_localization/landmark_quality_report.h"
#include "keyframe_landmark_origins_fixture.h"
#include "keyframe_test_locale.h"

using namespace keyframe;
using origins_test::Check;
using origins_test::Reject;
namespace {
struct Data {
  origins_test::Fixture fixture;
  std::vector<Landmark> points{{Vector3(0, 0, 100)}, {Vector3(0, 0, 100)},
                               {Vector3(0, 0, 100)}, {Vector3(0, 0, 100)},
                               {Vector3(0, 0, 100)}, {Vector3(0, 0, 100)}};
  LandmarkOriginSnapshot origins;
  std::vector<StereoFrame> frames;
  Data() {
    origins.origins.resize(points.size());
    origins.retained_capacity_bytes = 99999;
    for (int id = 0; id < 4; ++id) {
      StereoFrame f;
      f.id = id;
      f.keyframe = id == 1 || id == 3;
      frames.push_back(f);
    }
    Add(0, 0);
    Add(0, 3);
    Add(0, 5);
    Add(1, 0);
    Add(1, 0);
    Add(1, 1);
    Add(1, 3);
    Add(3, 2);
    Add(3, 3);
  }
  void Add(int frame, int point) {
    Observation o{point, {320, 240}, 319.6f, 240};
    frames[frame].observations.push_back(o);
    ObservationPublisher(fixture.session, fixture.factory->geometry())
        .Stamp(frames[frame]);
  }
  LandmarkQualityReport Report(const std::function<int(int)>& resolve = {}) {
    return BuildLandmarkQualityReport(origins, frames, points, *fixture.factory,
                                      resolve);
  }
};
void Relations() {
  Data d;
  const auto original = d.Report();
  Check(original.rows[1].hint == "candidate" &&
            original.rows[1].current.weak_depth,
        "weak depth changed candidate support evidence");
  auto r = d.Report([](int p) { return p == 0 ? 1 : p == 1 ? 2 : p; });
  Check(r.canonical_points == 4 && r.rows.size() == 6,
        "alias closure lost points");
  const auto& a = r.rows[0];
  Check(a.canonical == 2 && a.hint == "alias" && a.raw.frames == 2 &&
            a.raw.keyframes == 1 && a.merged.frames == 3 &&
            a.merged.keyframes == 2 && a.merged.first_keyframe == 1 &&
            a.merged.last_keyframe == 3,
        "duplicate/alias union support incorrect");
  Check(r.rows[2].hint == "confirmed" && r.rows[2].current.weak_depth &&
            r.rows[2].reference_frame == 1,
        "weak depth changed confirmed evidence");
  Check(r.rows[3].canonical == 3 && r.rows[3].hint == "confirmed" &&
            r.rows[4].hint == "unobserved" && r.rows[5].hint == "unsupported",
        "coincident XYZ or zero support inferred aliases");
  Check(r.rows[0].birth.reason == LandmarkQualityReason::kUnknownBirth &&
            r.current_histogram[3] + r.current_histogram[4] +
                    r.current_histogram[5] ==
                2 &&
            r.birth_histogram[6] == 6 && r.current_histogram[6] == 2,
        "birth raw/final canonical distribution incorrect");
  Check(r.scanned_frames == 4 && r.scanned_observations == 9 &&
            r.sources["archive_unknown"] == 6,
        "scan/source totals incorrect");
  Reject([&] { d.Report([](int) { return 9; }); });
  Reject([&] { d.Report([](int) { return -1; }); });
  Reject([&] { d.Report([](int p) { return p == 0 ? 1 : p == 1 ? 0 : p; }); });
  d.frames[0].observations[0].point = -1;
  Reject([&] { d.Report(); });
}
void CanonicalLifecycle() {
  Data d;
  for (int point : {0, 1, 2}) {
    d.origins.origins[point].birth_keyframe = point == 2 ? 3 : 1;
    d.origins.origins[point].source = LandmarkSource::kRectifiedStereoSeed;
  }
  const auto alias = [](int point) { return point == 0 ? 2 : point; };
  const auto report = BuildLandmarkQualityReport(
      d.origins, d.frames, d.points, *d.fixture.factory, alias, {}, 3);
  Check(report.rows[0].group_support_state == LandmarkState::kConfirmed &&
            report.rows[2].group_support_state == LandmarkState::kConfirmed &&
            report.rows[2].merged.keyframes == 2 &&
            report.rows[1].group_support_state == LandmarkState::kDormant &&
            report.rows[5].group_support_state == LandmarkState::kCandidate &&
            report.group_support_states.at("confirmed") == 2 &&
            report.group_support_states.at("dormant") == 1,
        "group lifecycle did not deduplicate or respect age/provenance");
}

void ReferenceAndBirth() {
  Data d;
  d.frames[1].observations[0].pixel.x += 100;
  d.frames[1].observations[1].pixel.x += 100;
  d.Add(3, 0);
  auto& birth = d.origins.origins[0];
  birth.source = LandmarkSource::kRectifiedStereoSeed;
  birth.birth_keyframe = 1;
  birth.point_left = {0, 0, 100};
  birth.measurement = d.frames[1].observations[0];
  auto r = d.Report();
  Check(r.rows[0].reference_frame == 3 && r.rows[0].current.inlier &&
            r.rows[0].birth.available() && !r.rows[0].birth.inlier &&
            r.rows[0].hint == "confirmed",
        "outlier birth or earliest reference semantics");
  const auto birth_before = r.rows[0].birth;
  d.points[0].position.z() += 5;
  const auto refined = d.Report();
  Check(refined.rows[0].birth.distance == birth_before.distance &&
            refined.rows[0].birth.sigma == birth_before.sigma &&
            refined.rows[0].birth.squared_error == birth_before.squared_error,
        "refined XYZ rewrote immutable birth quality");
  d.points[0].position.z() -= 5;
  d.frames[3].observations.back().pixel.x += 100;
  r = d.Report();
  Check(r.rows[0].current.reason == LandmarkQualityReason::kNoInlierReference &&
            r.rows[0].reference_frame == -1,
        "all outlier reference accepted");
  d.frames[1].observations[2].right = -1;
  d.Add(3, 1);
  Check(d.Report().rows[1].reference_frame == 3,
        "bad earlier candidate blocked later reference");
}
void RawRearGeometry() {
  origins_test::Fixture f(true);
  const Vector3 point(2, 2, -.2);
  const auto& rig = f.factory->geometry()->workingModel()->rig();
  Eigen::Vector2d left, right;
  Check(rig.ProjectLeft(point, left) && rig.ProjectRight(point, right),
        "rear fixture projection");
  StereoFrame frame;
  frame.keyframe = true;
  frame.observations = {{0,
                         {float(left.x()), float(left.y())},
                         float(right.x()),
                         float(right.y())}};
  ObservationPublisher(f.session, f.factory->geometry()).Stamp(frame);
  LandmarkOriginSnapshot origins;
  origins.origins.resize(1);
  const auto report =
      BuildLandmarkQualityReport(origins, {frame}, {{point}}, *f.factory);
  Check(report.rows[0].current.available() && report.rows[0].current.inlier &&
            report.rows[0].current.dof == 4 &&
            report.rows[0].current.distance > 2 &&
            report.rows[0].reference_frame == 0,
        "raw KB rear reference used z instead of actual camera range");
}
std::string Text(const std::filesystem::path& path) {
  std::ifstream f(path);
  Check(bool(f), "missing report output");
  return {std::istreambuf_iterator<char>(f), {}};
}
void Output(const std::filesystem::path& root) {
  Data d;
  keyframe_test::GroupedNumericLocale locale;
  std::filesystem::create_directories(root);
  WriteLandmarkQualityReport(root, true, d.origins, d.frames, d.points,
                             *d.fixture.factory);
  auto json = Text(root / "landmark_quality.json");
  Check(
      json.find("\"completed\":true") != std::string::npos &&
          json.find("\"retained_capacity_bytes\":99999") != std::string::npos &&
          json.find("\"mode\":\"statistics_only\"") != std::string::npos &&
          json.find(":nan") == std::string::npos,
      "invalid summary or memory owner budget");
  auto csv = Text(root / "landmark_quality.csv");
  Check(csv.find("nan") == std::string::npos &&
            csv.find("unknown_birth,0,,") != std::string::npos,
        "missing scalars serialized as numbers");
  const auto off = root / "off";
  std::filesystem::create_directories(off);
  WriteLandmarkQualityReport(off, false, d.origins, d.frames, d.points,
                             *d.fixture.factory);
  Check(!std::filesystem::exists(off / "landmark_quality.csv"),
        "profile off wrote CSV");
  const auto failed = root / "failed";
  std::filesystem::create_directories(failed / "landmark_quality.csv");
  Reject([&] {
    WriteLandmarkQualityReport(failed, true, d.origins, d.frames, d.points,
                               *d.fixture.factory);
  });
  Check(!std::filesystem::exists(failed / "landmark_quality.json"),
        "completed summary preceded CSV failure");
  const auto full = root / "full";
  std::filesystem::create_directories(full);
  std::filesystem::create_symlink("/dev/full", full / "landmark_quality.csv");
  Reject([&] {
    WriteLandmarkQualityReport(full, true, d.origins, d.frames, d.points,
                               *d.fixture.factory);
  });
  Check(!std::filesystem::exists(full / "landmark_quality.json"),
        "CSV flush failure completed JSON");
  const auto json_failed = root / "json_failed";
  std::filesystem::create_directories(json_failed);
  std::filesystem::create_symlink(
      "/dev/full", json_failed / "landmark_quality.json.pending");
  Reject([&] {
    WriteLandmarkQualityReport(json_failed, false, d.origins, d.frames,
                               d.points, *d.fixture.factory);
  });
  Check(!std::filesystem::exists(json_failed / "landmark_quality.json"),
        "JSON flush failure published completion");
  const auto row_cancel = root / "row_cancel";
  std::filesystem::create_directories(row_cancel);
  bool reached_rows = false;
  Reject([&] {
    WriteLandmarkQualityReport(
        row_cancel, true, d.origins, d.frames, d.points, *d.fixture.factory, {},
        [&] {
          if (std::filesystem::exists(row_cancel / "landmark_quality.csv")) {
            reached_rows = true;
            throw std::runtime_error("row cancel");
          }
        });
  });
  Check(reached_rows &&
            !std::filesystem::exists(row_cancel / "landmark_quality.json"),
        "point row cancellation published completed summary");
  const auto publish_cancel = root / "publish_cancel";
  std::filesystem::create_directories(publish_cancel);
  bool reached_publish = false;
  Reject([&] {
    WriteLandmarkQualityReport(
        publish_cancel, false, d.origins, d.frames, d.points,
        *d.fixture.factory, {}, [&] {
          if (std::filesystem::exists(publish_cancel /
                                      "landmark_quality.json.pending")) {
            reached_publish = true;
            throw std::runtime_error("publish cancel");
          }
        });
  });
  Check(reached_publish &&
            !std::filesystem::exists(publish_cancel / "landmark_quality.json"),
        "cancel after JSON close published completion");
  int calls = 0;
  try {
    BuildLandmarkQualityReport(d.origins, d.frames, d.points,
                               *d.fixture.factory, {}, [&] {
                                 if (++calls == 2)
                                   throw std::runtime_error("cancel sentinel");
                               });
    Check(false, "cancel swallowed");
  } catch (const std::runtime_error& e) {
    Check(std::string(e.what()) == "cancel sentinel",
          "cancel exception replaced");
  }
}
}  // namespace
int main(int argc, char** argv) {
  try {
    Check(argc == 2, "output root required");
    std::filesystem::remove_all(argv[1]);
    Relations();
    CanonicalLifecycle();
    ReferenceAndBirth();
    RawRearGeometry();
    Output(argv[1]);
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
