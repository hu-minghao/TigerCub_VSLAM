#ifndef VSLAM_TESTS_KEYFRAME_PREPARED_MAP_WRITE_FIXTURE_H_
#define VSLAM_TESTS_KEYFRAME_PREPARED_MAP_WRITE_FIXTURE_H_

#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <thread>

#include "extras/vslam_keyframe_localization/canonical_observations.h"
#include "extras/vslam_keyframe_localization/geometry_store_internal.h"
#include "extras/vslam_keyframe_localization/observation_store_internal.h"
#include "extras/vslam_keyframe_localization/prepared_map_write_internal.h"

namespace keyframe {
class MapWriteTestPeer {
 public:
  static const void* Posting(const ObservationOverlay& o, int p) {
    return o.impl_->postings.at(p).data();
  }
  static const std::vector<int>& StagedPosting(const PreparedMapWrite& token,
                                               int point) {
    return token.impl_->lease->impl_->observations.posting_updates.at(point);
  }
  static void Generation(GeometryOverlay& o, uint64_t n) {
    o.impl_->generation = n;
  }
  static void Generation(ObservationOverlay& o, uint64_t n) {
    o.impl_->generation = n;
  }
  static std::string State(const GeometryOverlay& g,
                           const ObservationOverlay& o) {
    std::ostringstream s;
    s << g.impl_->generation << ':' << g.impl_->max_seq << ':'
      << g.impl_->sealed << ':' << o.impl_->generation << ':'
      << o.impl_->posting_entries;
    for (const auto& e : g.impl_->points)
      s << "p" << e.first << ':' << e.second.get();
    for (const auto& e : g.impl_->frames)
      s << "g" << e.first << ':' << e.second.get();
    for (const auto& e : o.impl_->frames)
      s << "f" << e.first << ':' << e.second.get();
    for (const auto& e : o.impl_->postings) {
      s << "i" << e.first << ':' << e.second.data();
      for (int id : e.second) s << ',' << id;
    }
    return s.str();
  }
  static void Sealed(GeometryOverlay& o, bool b) { o.impl_->sealed = b; }
};
}  // namespace keyframe
namespace prepared_test {
using namespace keyframe;
inline void Check(bool b, const char* message) {
  if (!b) throw std::runtime_error(message);
}
template <class E, class F>
void Throws(F f) {
  try {
    f();
  } catch (const E&) {
    return;
  }
  throw std::runtime_error("expected rejection");
}
inline bool Same(const CameraPose& a, const CameraPose& b) {
  return (a.rotation.array() == b.rotation.array()).all() &&
         (a.translation.array() == b.translation.array()).all();
}
inline bool Same(const Vector3& a, const Vector3& b) {
  return (a.array() == b.array()).all();
}
inline bool Same(MapCoordinateEpoch a, MapCoordinateEpoch b) {
  return a.session == b.session && a.global_epoch == b.global_epoch;
}
inline CameraPose Pose(double a) {
  CameraPose p;
  p.rotation = Eigen::AngleAxisd(a, Vector3(.3 + a, -.7, 1).normalized())
                   .toRotationMatrix();
  p.translation = Vector3(a, -.4 * a, .3 + a);
  return p;
}
inline GeometryPointRecord Point(int id, uint64_t seq = 3, uint64_t rev = 2,
                                 MapCoordinateEpoch e = {74, 3}) {
  GeometryPointCache c;
  c.point_id = id;
  c.last_seq = seq;
  c.revision = rev;
  c.source_host_pose = Pose(.3 + seq * .1);
  GraphCoordinateBasis b{10, e, Pose(-.17 - seq * .1)};
  c.coordinates = CaptureMapPoint(Vector3(1 + seq, -.4, 5.7), b);
  return {c, b};
}
inline GeometryFrameRecord Frame(int id, bool kf = true, uint64_t seq = 3,
                                 uint64_t rev = 2,
                                 MapCoordinateEpoch e = {74, 3}) {
  GeometryFrameCache c;
  c.frame_id = id;
  c.keyframe = kf;
  c.last_seq = seq;
  c.revision = rev;
  c.source_anchor_pose = Pose(.3);
  GraphCoordinateBasis b{kf ? id : (id == 10 ? 90 : 10), e,
                         Pose(-.17 - seq * .1)};
  c.coordinates = CaptureMapPose(Pose(.21 + seq * .1), b);
  c.frozen_from_anchor = CaptureFrozenAnchorRelation(Pose(.43), Pose(-.32), e);
  return {c, b};
}
inline Observation Obs(int p, float x = 1) {
  Observation o;
  o.point = p;
  o.pixel = {x, x + 1};
  o.right = x + 2;
  o.right_y = x + 3;
  o.weight = x * .125f;
  return o;
}
inline FrozenObservationFrame Raw(int id, std::vector<Observation> obs,
                                  bool kf = true, uint64_t seq = 3,
                                  uint64_t rev = 2, uint64_t session = 74) {
  return {{session, id, kf, seq, rev}, std::move(obs)};
}
inline void Payload(const Observation& a, const Observation& b) {
  Check(a.point == b.point && a.pixel == b.pixel && a.right == b.right &&
            a.right_y == b.right_y && a.weight == b.weight,
        "complete raw payload");
}
struct Fixture {
  MapCoordinateEpoch e{74, 3};
  GeometryOverlay geometry{e};
  ObservationOverlay observations{74};
  std::shared_ptr<const GeometrySnapshot> groot;
  std::shared_ptr<const ObservationSnapshot> oroot;
  Fixture() {
    GeometryArchiveBuilder g(e);
    g.PutPoint(Point(99, 1, 1));
    g.PutFrame(Frame(90, true, 1, 1));
    groot = g.Freeze(1);
    ObservationArchiveBuilder o(74);
    o.PutFrame(Raw(90, {Obs(1, 90)}, true, 1, 1));
    oroot = o.Freeze(1);
    geometry.PutPoint(Point(1, 2, 1));
    geometry.PutFrame(Frame(10, true, 2, 1));
    geometry.PutFrame(Frame(20, false, 2, 1));
    observations.PutFrame(Raw(10, {Obs(1, 10), Obs(7)}, true, 2, 1));
    observations.PutFrame(Raw(20, {Obs(1, 20), Obs(8)}, false, 2, 1));
    observations.PutFrame(Raw(91, {Obs(1, 91)}, true, 2, 1));
  }
  LocalMapWriteBatch Batch() const {
    LocalMapWriteBatch b;
    b.sequence = 3;
    b.points = {Point(1), Point(2000000000)};
    b.frames = {Frame(10), Frame(20, false), Frame(30)};
    b.observation_frames = {Raw(10, {Obs(2, 11), Obs(2, 12)}),
                            Raw(20, {Obs(8, 21)}, false),
                            Raw(30, {Obs(1, 30), Obs(7)})};
    return b;
  }
};
}  // namespace prepared_test
#endif  // VSLAM_TESTS_KEYFRAME_PREPARED_MAP_WRITE_FIXTURE_H_
