#include "keyframe_prepared_map_write_fixture.h"

namespace {
using namespace prepared_test;
void ComparePoint(const GeometryPointRecord& a, const GeometryPointRecord& b) {
  const auto x = a.coordinates(), y = b.coordinates();
  Check(a.id() == b.id() && a.last_seq() == b.last_seq() &&
            a.revision() == b.revision() && Same(a.epoch(), b.epoch()) &&
            x.anchor_id == y.anchor_id && Same(x.cache_epoch, y.cache_epoch) &&
            Same(x.world_cache, y.world_cache) &&
            Same(x.graph_position, y.graph_position) &&
            Same(a.source_host_pose_at_capture(),
                 b.source_host_pose_at_capture()),
        "point full coefficients and stamps");
  auto ba = a.basis_at_capture(), bb = b.basis_at_capture();
  Check(ba.has_value() == bb.has_value(), "point basis presence");
  if (ba)
    Check(ba->anchor_id == bb->anchor_id && Same(ba->epoch, bb->epoch) &&
              Same(ba->graph_pose, bb->graph_pose),
          "point exact basis");
}
void CompareFrame(const GeometryFrameRecord& a, const GeometryFrameRecord& b) {
  const auto x = a.coordinates(), y = b.coordinates();
  const auto ba = a.basis_at_capture(), bb = b.basis_at_capture();
  const auto fa = a.frozen_from_anchor(), fb = b.frozen_from_anchor();
  Check(
      a.id() == b.id() && a.last_seq() == b.last_seq() &&
          a.revision() == b.revision() && a.keyframe() == b.keyframe() &&
          Same(a.epoch(), b.epoch()) && x.anchor_id == y.anchor_id &&
          Same(x.cache_epoch, y.cache_epoch) && Same(x.relative, y.relative) &&
          Same(x.world_cache, y.world_cache) && ba.anchor_id == bb.anchor_id &&
          Same(ba.epoch, bb.epoch) && Same(ba.graph_pose, bb.graph_pose) &&
          Same(fa.epoch, fb.epoch) && Same(fa.from_anchor, fb.from_anchor) &&
          Same(a.source_anchor_pose_at_capture(),
               b.source_anchor_pose_at_capture()),
      "frame full coefficients and stamps");
}
void PairedParity() {
  Fixture f, control;
  GeometryReadOperation oldg(f.groot, &f.geometry);
  ObservationReadView oldo(f.oroot, &f.observations);
  auto oldrange = oldo.RawObservations(10);
  auto oldpoint = oldg.PointRecord(1);
  const auto gg = f.geometry.generation(), og = f.observations.generation();
  auto b = f.Batch();
  PreparedMapWrite token(f.geometry, f.observations, b);
  token.Validate();
  ComparePoint(oldg.PointRecord(1), oldpoint);
  Check(f.geometry.generation() == gg && f.observations.generation() == og &&
            oldo.RawObservers(1) == std::vector<int>({10, 20, 90, 91}),
        "prepare is unpublished");
  for (auto p : b.points) control.geometry.PutPoint(p);
  for (auto fr : b.frames) control.geometry.PutFrame(fr);
  for (auto r : b.observation_frames) control.observations.PutFrame(r);
  auto lease = token.Commit();
  Check(lease->sequence() == 3 && Same(lease->epoch(), f.e) &&
            lease->point_write_count() == 2 &&
            lease->frame_write_count() == 3 &&
            lease->observation_write_count() == 3,
        "lease metadata");
  Check(f.geometry.generation() == gg + 1 &&
            f.observations.generation() == og + 1 &&
            control.geometry.generation() == gg + 5 &&
            control.observations.generation() == og + 3,
        "batch generations increment once");
  Throws<std::logic_error>([&] { oldg.PointRecord(1); });
  Throws<std::logic_error>([&] { oldo.RawObservers(1); });
  GeometryReadOperation g(f.groot, &f.geometry),
      cg(control.groot, &control.geometry);
  for (int id : {1, 99, 2000000000})
    ComparePoint(g.PointRecord(id), cg.PointRecord(id));
  for (int id : {10, 20, 30, 90})
    CompareFrame(g.FrameRecord(id), cg.FrameRecord(id));
  ObservationReadView o(f.oroot, &f.observations),
      co(control.oroot, &control.observations);
  for (int id : {10, 20, 30, 90, 91}) {
    auto x = o.RawObservations(id), y = co.RawObservations(id);
    Check(x.size() == y.size() && x.info().last_seq == y.info().last_seq &&
              x.info().revision == y.info().revision &&
              x.info().keyframe == y.info().keyframe &&
              x.info().session == y.info().session &&
              x.info().frame_id == y.info().frame_id,
          "raw full metadata");
    for (size_t i = 0; i < x.size(); ++i) Payload(x.at(i), y.at(i));
  }
  for (int p : {1, 2, 7, 8, 2000000000})
    Check(o.RawObservers(p) == co.RawObservers(p), "posting parity");
  Check(o.RawObservers(1) == std::vector<int>({30, 90, 91}) &&
            f.observations.posting_entry_count() ==
                control.observations.posting_entry_count(),
        "shared posting merged once and untouched member retained");
  Payload(oldrange.at(0), Obs(1, 10));
  AliasBuilder aliases(MakeIdentityAliases(f.e));
  aliases.Unite(1, 2);
  auto revision = MaterializeAliases(aliases.Freeze());
  CanonicalObservationReadView canonical(o, revision, 3),
      canonical_control(co, revision, 3), before_barrier(o, revision, 2);
  Check(canonical.Observations(10).size() == 1 &&
            before_barrier.Observations(10).size() == 2,
        "canonical barrier duplicate semantics");
  Payload(canonical.Observations(10).at(0),
          canonical_control.Observations(10).at(0));
  Check(canonical.Observers(2) == canonical_control.Observers(2),
        "canonical alias membership");
  Throws<std::logic_error>([&] { token.Validate(); });
  Throws<std::logic_error>([&] { token.Commit(); });
}
void OneSided() {
  Fixture f;
  const auto gg = f.geometry.generation(), og = f.observations.generation();
  ObservationReadView o(f.oroot, &f.observations);
  LocalMapWriteBatch b;
  b.sequence = 3;
  b.points = {Point(1)};
  PreparedMapWrite p(f.geometry, f.observations, std::move(b));
  p.Commit();
  Check(f.geometry.generation() == gg + 1 &&
            f.observations.generation() == og &&
            o.RawObservations(10).size() == 2,
        "geometry-only leaves observations usable");
  GeometryReadOperation g(f.groot, &f.geometry);
  b = {};
  b.sequence = 4;
  b.observation_frames = {Raw(10, {}, true, 4, 2)};
  PreparedMapWrite q(f.geometry, f.observations, std::move(b));
  q.Commit();
  Check(f.geometry.generation() == gg + 1 &&
            f.observations.generation() == og + 1,
        "observation-only leaves geometry generation");
  ComparePoint(g.PointRecord(1), Point(1));
}
}  // namespace
int main() {
  try {
    PairedParity();
    OneSided();
    std::cout << "prepared paired map parity passed\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
