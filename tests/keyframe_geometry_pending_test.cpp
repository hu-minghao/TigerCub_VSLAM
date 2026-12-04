#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>

#include "extras/vslam_keyframe_localization/geometry_pending_view.h"
#include "extras/vslam_keyframe_localization/stereo_graph_correction.h"

namespace {
using namespace keyframe;
void Check(bool value, const std::string& message) {
  if (!value) throw std::runtime_error(message);
}
template <class E, class F>
void Throws(F f) {
  try {
    f();
  } catch (const E&) {
    return;
  }
  throw std::runtime_error("Expected exception");
}
bool Same(const CameraPose& a, const CameraPose& b) {
  return (a.rotation.array() == b.rotation.array()).all() &&
         (a.translation.array() == b.translation.array()).all();
}
bool Same(const Vector3& a, const Vector3& b) {
  return (a.array() == b.array()).all();
}
CameraPose Pose(double x) {
  CameraPose p;
  p.rotation = Eigen::AngleAxisd(x, Vector3(.3 + x, -.7, 1).normalized())
                   .toRotationMatrix();
  p.translation = Vector3(x, -.4 * x, .3 + x);
  return p;
}
GeometryFrameRecord FrameRecord(int id, int host, CameraPose world,
                                CameraPose capture, MapCoordinateEpoch e,
                                uint64_t seq = 2, uint64_t rev = 1) {
  GeometryFrameCache c;
  c.frame_id = id;
  c.last_seq = seq;
  c.revision = rev;
  c.keyframe = id == host;
  GraphCoordinateBasis b{host, e, Pose(.17)};
  c.coordinates = CaptureMapPose(world, b);
  c.frozen_from_anchor = {e, Compose(world, Inverse(capture))};
  c.source_anchor_pose = capture;
  return {c, b};
}
GeometryPointRecord PointRecord(int id, int host, Vector3 world,
                                CameraPose capture, MapCoordinateEpoch e,
                                uint64_t seq = 2, uint64_t rev = 1) {
  GeometryPointCache c;
  c.point_id = id;
  c.last_seq = seq;
  c.revision = rev;
  c.source_host_pose = capture;
  std::optional<GraphCoordinateBasis> b;
  if (host >= 0) {
    b = GraphCoordinateBasis{host, e, Pose(.17)};
    c.coordinates = CaptureMapPoint(world, *b);
  } else
    c.coordinates = CaptureUnhostedMapPoint(world, e);
  return {c, b};
}
struct Fixture {
  MapCoordinateEpoch e{74, 3};
  CameraPose l1 = Pose(.21), l2 = Pose(-.32), tail = Pose(.43),
             ordinary = Pose(.19);
  std::vector<StereoFrame> frames = std::vector<StereoFrame>(4);
  std::vector<Landmark> points = std::vector<Landmark>(3);
  std::shared_ptr<const GeometrySnapshot> root;
  std::shared_ptr<const FrozenGeometrySource> frozen;
  std::shared_ptr<const GeometryCorrection> correction;
  Fixture(bool identity = false) {
    GeometryArchiveBuilder b(e);
    frames[0].keyframe = true;
    frames[0].pose = l2;
    frames[1].anchor = 0;
    frames[1].pose = ordinary;
    frames[2].keyframe = true;
    frames[2].pose = tail;
    frames[3].anchor = 2;
    frames[3].pose = Pose(-.15);
    for (int i = 0; i < 4; ++i)
      b.PutFrame(FrameRecord(i, i == 0 ? 0 : (i == 1 ? 0 : 2),
                             (i == 0 || i == 2) ? l1 : frames[i].pose, l1, e));
    for (int i = 0; i < 3; ++i) {
      points[i].position = Vector3(.4 + i, -.3, 4 + i);
      b.PutPoint(PointRecord(i, i == 2 ? -1 : (i == 0 ? 0 : 2),
                             points[i].position, l1, e));
      if (i < 2) {
        Observation o;
        o.point = i;
        frames[i * 2].observations.push_back(o);
      }
    }
    root = b.Freeze(2);
    auto overlay = std::make_unique<GeometryOverlay>(e);
    overlay->PutFrame(FrameRecord(0, 0, l2, l2, e, 3, 2));
    overlay->PutFrame(FrameRecord(2, 2, tail, tail, e, 3, 2));
    PreparedGeometrySource prepared(root, *overlay, 3);
    frozen = prepared.Seal(overlay);
    correction = std::make_shared<GeometryCorrection>(
        e, std::vector<int>{0}, std::vector<CameraPose>{Pose(.11)},
        std::vector<CameraPose>{identity ? Pose(.11) : Pose(-.29)});
  }
  void Apply(const GeometryCorrection& c) {
    ApplyStereoPoseGraphCorrection({0, 2},
                                   {c.CorrectLiveAnchor(0, frames[0].pose),
                                    c.CorrectLiveAnchor(2, frames[2].pose)},
                                   frames, points);
  }
  void Compare(const PendingGeometryReadView& v) {
    for (int i = 0; i < 3; ++i)
      Check(Same(v.Point(i).world, points[i].position),
            "actual Apply point exact");
    for (int i = 0; i < 4; ++i) {
      Check(Same(v.Frame(i).world, frames[i].pose), "actual Apply frame exact");
      Check(Same(v.Frame(i).from_anchor, frames[i].from_anchor),
            "actual Apply frozen exact");
    }
  }
};
void OracleAndMaterialization(bool identity) {
  Fixture f(identity);
  GeometryReadOperation source(f.frozen);
  PendingGeometryReadView boundary(source, f.correction);
  f.Apply(*f.correction);
  f.Compare(boundary);
  Check(Same(source.PointRecord(0).source_host_pose_at_capture(), f.l1),
        "capture remains L1");
  Check(Same(source.FrameRecord(0).coordinates().world_cache, f.l2),
        "frozen boundary supplies L2");
  GeometryOverlay current(boundary.target_epoch());
  auto l3 = Pose(.61);
  current.PutFrame(FrameRecord(0, 0, l3, l3, boundary.target_epoch(), 4, 3));
  PendingGeometryReadView live(source, f.correction, &current);
  for (int i = 0; i < 3; ++i)
    Check(Same(live.Point(i).world, f.points[i].position),
          "BA cannot move old point");
  Check(Same(live.Frame(1).world, f.frames[1].pose) &&
            Same(live.Frame(1).from_anchor, f.frames[1].from_anchor),
        "BA cannot move old ordinary/frozen");
  Check(Same(live.Point(0).live_anchor_pose, l3) &&
            Same(live.Frame(1).live_anchor_pose, l3),
        "L3 independently returned");
  Check(Same(live.Frame(0).world, l3), "current KF wins");
  GraphCoordinateBasis b{0, live.target_epoch(), Pose(.77)};
  auto p = live.MaterializePoint(0, b);
  auto fr = live.MaterializeFrame(1, b);
  auto pc = CaptureMapPoint(live.Point(0).world, b);
  auto fc = CaptureMapPose(live.Frame(1).world, b);
  Check(Same(p.coordinates().world_cache, live.Point(0).world) &&
            Same(p.coordinates().graph_position, pc.graph_position),
        "point recapture exact");
  Check(
      Same(fr.coordinates().world_cache, live.Frame(1).world) &&
          Same(fr.coordinates().relative, fc.relative) &&
          Same(fr.frozen_from_anchor().from_anchor, live.Frame(1).from_anchor),
      "frame recapture exact world/frozen");
  Check(p.last_seq() == 2 && p.revision() == 1 && fr.last_seq() == 2 &&
            fr.revision() == 1 && Same(p.source_host_pose_at_capture(), l3) &&
            Same(fr.source_anchor_pose_at_capture(), l3),
        "materialization preserves semantic stamps/current capture");
  // Same-epoch target records exercise coefficient-distinct recapture without a
  // second physical correction (the current overlay is already self-contained).
  GeometryOverlay local(live.target_epoch());
  local.PutPoint(p);
  local.PutFrame(fr);
  local.PutFrame(live.MaterializeFrame(0, b));
  PendingGeometryReadView recapture(source, f.correction, &local);
  b.graph_pose = Pose(-.63);
  auto p3 = recapture.MaterializePoint(0, b);
  auto fr3 = recapture.MaterializeFrame(1, b);
  Check(Same(p3.coordinates().world_cache, p.coordinates().world_cache) &&
            Same(fr3.coordinates().world_cache, fr.coordinates().world_cache) &&
            Same(fr3.frozen_from_anchor().from_anchor,
                 fr.frozen_from_anchor().from_anchor),
        "same epoch exact world/frozen");
  Check(Same(p3.coordinates().graph_position,
             CaptureMapPoint(p.coordinates().world_cache, b).graph_position) &&
            Same(fr3.coordinates().relative,
                 CaptureMapPose(fr.coordinates().world_cache, b).relative),
        "different exact basis recaptured");
  Check(
      recapture.MaterializePoint(2, std::nullopt).coordinates().anchor_id == -1,
      "hostless materialization");
  Throws<std::invalid_argument>(
      [&] { live.MaterializePoint(0, std::nullopt); });
  Throws<std::invalid_argument>([&] { live.MaterializePoint(2, b); });
  b.anchor_id = 2;
  Throws<std::invalid_argument>([&] { live.MaterializeFrame(1, b); });
  const auto generations = current.generation();
  (void)live.Point(1);
  (void)live.Frame(3);
  Check(generations == current.generation(),
        "read/materialization does not mutate overlay");
  auto old_materialized = live.MaterializePoint(
      0, GraphCoordinateBasis{0, live.target_epoch(), Pose(.8)});
  Check(old_materialized.coordinates().anchor_id == 0,
        "old host retained before explicit rehost");
  auto old = live.Point(0).world;
  current.PutPoint(
      PointRecord(0, 2, Vector3(8, 2, 4), Pose(.2), live.target_epoch(), 5, 2));
  Throws<std::logic_error>([&] { live.Point(0); });
  PendingGeometryReadView written(source, f.correction, &current);
  Check(Same(old, f.points[0].position) && written.Point(0).anchor_id == 2 &&
            Same(written.Point(0).world, Vector3(8, 2, 4)),
        "explicit rehost wins after old capture");
  current.PutFrame(
      FrameRecord(1, 2, Pose(.92), Pose(.2), live.target_epoch(), 6, 2));
  PendingGeometryReadView ordinary_write(source, f.correction, &current);
  Check(Same(ordinary_write.Frame(1).world, Pose(.92)),
        "self-contained ordinary write wins");
}
void TwoCorrectionsAndCompleteAdoption() {
  Fixture f;
  PendingGeometryReadView first(GeometryReadOperation(f.frozen), f.correction);
  f.Apply(*f.correction);
  f.Compare(first);
  GeometryArchiveBuilder b(first.target_epoch());
  for (int i = 0; i < 4; ++i)
    b.PutFrame(first.MaterializeFrame(
        i, {i < 2 ? 0 : 2, first.target_epoch(), Pose(.12 + i * .1)}));
  for (int i = 0; i < 3; ++i)
    b.PutPoint(first.MaterializePoint(
        i, i == 2 ? std::optional<GraphCoordinateBasis>{}
                  : std::optional<GraphCoordinateBasis>{
                        {i == 0 ? 0 : 2, first.target_epoch(), Pose(.23)}}));
  auto root_n = b.Freeze(3);
  auto overlay = std::make_unique<GeometryOverlay>(first.target_epoch());
  // Adoption retains a later BA write. Both controls start the second
  // correction from this complete root plus overlay, never a nested pending
  // context.
  f.frames[0].pose = Pose(.81);
  overlay->PutFrame(FrameRecord(0, 0, f.frames[0].pose, f.frames[0].pose,
                                first.target_epoch(), 4, 3));
  PreparedGeometrySource token(root_n, *overlay, 4);
  auto source = token.Seal(overlay);
  auto correction = std::make_shared<GeometryCorrection>(
      first.target_epoch(), std::vector<int>{0, 2},
      std::vector<CameraPose>{Pose(.2), Pose(.3)},
      std::vector<CameraPose>{Pose(-.2), Pose(-.4)});
  PendingGeometryReadView second(GeometryReadOperation(source), correction);
  f.Apply(*correction);
  f.Compare(second);
  Throws<std::invalid_argument>([&] {
    PendingGeometryReadView wrong(GeometryReadOperation(f.frozen), correction);
  });
  Throws<std::invalid_argument>([&] {
    PendingGeometryReadView wrong(GeometryReadOperation(root_n), f.correction);
  });
}
void SelectionAndCurrentHostGuards() {
  Fixture f;
  GeometryReadOperation source(f.frozen);
  PendingGeometryReadView boundary(source, f.correction);
  const auto target = boundary.target_epoch();
  GeometryOverlay tie(target);
  tie.PutPoint(PointRecord(0, 0, Vector3(9, 8, 7), Pose(.1), target, 2, 1));
  tie.PutFrame(FrameRecord(1, 0, Pose(.88), Pose(.1), target, 2, 1));
  PendingGeometryReadView tied(source, f.correction, &tie);
  Check(Same(tied.Point(0).world, Vector3(9, 8, 7)) &&
            Same(tied.Frame(1).world, Pose(.88)),
        "equal logical stamp current wins");
  GeometryOverlay older(target);
  older.PutPoint(PointRecord(0, 0, Vector3(9, 8, 7), Pose(.1), target, 1, 1));
  older.PutFrame(FrameRecord(1, 0, Pose(.88), Pose(.1), target, 1, 1));
  PendingGeometryReadView old(source, f.correction, &older);
  Check(Same(old.Point(0).world, boundary.Point(0).world) &&
            Same(old.Frame(1).world, boundary.Frame(1).world),
        "newer source beats older current");
  GeometryOverlay fresh(target);
  fresh.PutPoint(PointRecord(99, 18, Vector3(2, 4, 8), Pose(.1), target));
  PendingGeometryReadView missing(source, f.correction, &fresh);
  Throws<std::invalid_argument>([&] { missing.Point(99); });
  fresh.PutFrame(FrameRecord(18, 19, Pose(.1), Pose(.1), target));
  PendingGeometryReadView nonkf(source, f.correction, &fresh);
  Throws<std::invalid_argument>([&] { nonkf.Point(99); });
  GeometryOverlay ba(target);
  const auto l3 = Pose(.67);
  ba.PutFrame(FrameRecord(2, 2, l3, l3, target, 4, 3));
  PendingGeometryReadView live(source, f.correction, &ba);
  Check(Same(live.Point(1).world, boundary.Point(1).world) &&
            Same(live.Frame(3).world, boundary.Frame(3).world) &&
            Same(live.Frame(3).from_anchor, boundary.Frame(3).from_anchor),
        "tail BA leaves physical result exact");
  Check(Same(live.Point(1).live_anchor_pose, l3) &&
            Same(live.Frame(3).live_anchor_pose, l3),
        "tail BA changes only live host");
  GraphCoordinateBasis provisional{2, target, Pose(-.71)};
  const auto materialized = live.MaterializePoint(1, provisional);
  Check(Same(materialized.coordinates().world_cache, boundary.Point(1).world) &&
            Same(materialized.coordinates().graph_position,
                 CaptureMapPoint(boundary.Point(1).world, provisional)
                     .graph_position),
        "provisional tail exact basis");
  auto bad = provisional;
  bad.epoch.session++;
  Throws<std::invalid_argument>([&] { live.MaterializePoint(1, bad); });
  bad = provisional;
  bad.epoch.global_epoch++;
  Throws<std::invalid_argument>([&] { live.MaterializeFrame(3, bad); });
  auto borrowed = std::make_unique<GeometryOverlay>(f.e);
  PendingGeometryReadView sealed_source(
      GeometryReadOperation(f.root, borrowed.get()), f.correction);
  PreparedGeometrySource token(f.root, *borrowed, 2);
  auto owner = token.Seal(borrowed);
  Throws<std::logic_error>([&] { sealed_source.Point(0); });
}
void AdmissionAndBorrowGuards() {
  Fixture f;
  GeometryReadOperation s(f.frozen);
  PendingGeometryReadView ok(s, f.correction);
  Check(ok.Point(0).world.allFinite(), "valid control");
  Throws<std::invalid_argument>([&] { PendingGeometryReadView v(s, nullptr); });
  GeometryOverlay wrong({75, 4});
  Throws<std::invalid_argument>(
      [&] { PendingGeometryReadView v(s, f.correction, &wrong); });
  Throws<std::invalid_argument>([&] { ok.Point(-1); });
  Throws<std::invalid_argument>([&] { ok.Frame(-1); });
  Throws<std::out_of_range>([&] { ok.Point(99); });
  Throws<std::out_of_range>([&] { ok.Frame(99); });
  GeometryOverlay current(ok.target_epoch());
  current.PutFrame(
      FrameRecord(0, 2, Pose(.2), Pose(.3), ok.target_epoch(), 1, 1));
  PendingGeometryReadView bad_role(s, f.correction, &current);
  Throws<std::invalid_argument>([&] { bad_role.Frame(0); });
  GeometryArchiveBuilder missing(f.e);
  missing.PutPoint(PointRecord(2000000000, 6, Vector3(1, 2, 4), Pose(.1), f.e));
  auto root = missing.Freeze(2);
  PendingGeometryReadView missing_host(GeometryReadOperation(root),
                                       f.correction);
  Throws<std::invalid_argument>([&] { missing_host.Point(2000000000); });
  GeometryArchiveBuilder nonkf(f.e);
  nonkf.PutPoint(PointRecord(2000000000, 6, Vector3(1, 2, 4), Pose(.1), f.e));
  nonkf.PutFrame(FrameRecord(6, 7, Pose(.2), Pose(.1), f.e));
  PendingGeometryReadView nonkf_host(GeometryReadOperation(nonkf.Freeze(2)),
                                     f.correction);
  Throws<std::invalid_argument>([&] { nonkf_host.Point(2000000000); });
  auto borrowed = std::make_unique<GeometryOverlay>(f.e);
  PendingGeometryReadView stale(GeometryReadOperation(f.root, borrowed.get()),
                                f.correction);
  borrowed->PutFrame(FrameRecord(0, 0, Pose(.7), Pose(.7), f.e, 3, 2));
  Throws<std::logic_error>([&] { stale.Frame(0); });
  GeometryArchiveBuilder sparse(f.e);
  sparse.PutPoint(PointRecord(2000000000, -1, Vector3(1, 2, 4), Pose(.1), f.e));
  auto sparse_root = sparse.Freeze(2);
  PendingGeometryReadView large(GeometryReadOperation(sparse_root),
                                f.correction);
  Check(Same(large.Point(2000000000).world, Vector3(1, 2, 4)),
        "sparse raw id value");
  auto cur = std::make_unique<GeometryOverlay>(ok.target_epoch());
  PendingGeometryReadView sealed_current(s, f.correction, cur.get());
  GeometryArchiveBuilder empty(ok.target_epoch());
  PreparedGeometrySource prep(empty.Freeze(0), *cur, 0);
  auto sealed = prep.Seal(cur);
  Throws<std::logic_error>([&] { sealed_current.Point(0); });
}
}  // namespace
int main() {
  try {
    OracleAndMaterialization(false);
    OracleAndMaterialization(true);
    TwoCorrectionsAndCompleteAdoption();
    SelectionAndCurrentHostGuards();
    AdmissionAndBorrowGuards();
    std::cout << "pending geometry passed\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
