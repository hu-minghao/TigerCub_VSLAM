#include <atomic>
#include <cstdlib>
#include <iostream>
#include <new>
#include <stdexcept>
#include <thread>

#include "extras/vslam_keyframe_localization/bundle_worker.h"
#include "extras/vslam_keyframe_localization/local_map_snapshot.h"
#include "extras/vslam_keyframe_localization/local_mapping_backend.h"

namespace {
thread_local long allocation_budget = -1;
thread_local size_t allocation_calls = 0;
void Allocation() {
  if (allocation_budget >= 0) {
    ++allocation_calls;
    if (allocation_budget-- == 0) throw std::bad_alloc();
  }
}
void* Allocate(size_t n) {
  Allocation();
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void* Aligned(size_t n, size_t alignment) {
  Allocation();
  void* p = nullptr;
  if (posix_memalign(&p, alignment, n ? n : 1) == 0) return p;
  throw std::bad_alloc();
}
}  // namespace
void* operator new(size_t n) { return Allocate(n); }
void* operator new[](size_t n) { return Allocate(n); }
void* operator new(size_t n, std::align_val_t a) {
  return Aligned(n, size_t(a));
}
void* operator new[](size_t n, std::align_val_t a) {
  return Aligned(n, size_t(a));
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, size_t) noexcept { std::free(p); }
void operator delete[](void* p, size_t) noexcept { std::free(p); }
void operator delete(void* p, std::align_val_t) noexcept { std::free(p); }
void operator delete[](void* p, std::align_val_t) noexcept { std::free(p); }
void operator delete(void* p, size_t, std::align_val_t) noexcept {
  std::free(p);
}
void operator delete[](void* p, size_t, std::align_val_t) noexcept {
  std::free(p);
}

namespace {
using namespace keyframe;
void Check(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}
template <class F>
void Reject(F call) {
  bool rejected = false;
  try {
    call();
  } catch (const std::exception&) {
    rejected = true;
  }
  Check(rejected, "invalid observation owner access accepted");
}
struct Fixture {
  Camera camera{200, 200, 320, 240, .2};
  StereoConfig config;
  SessionId session = NewObservationSession();
  std::shared_ptr<const StereoFactorFactory> factory;
  explicit Fixture(bool raw) {
    auto model = std::make_shared<StereoModelContext>(camera, 640, 480);
    if (raw) {
      CameraCalibration calibration{CameraProjection::kKannalaBrandt4,
                                    640,
                                    480,
                                    {200, 200, 320, 240},
                                    {.01, .001, 0, 0}};
      Eigen::Matrix4d left = Eigen::Matrix4d::Identity(), right = left;
      right(0, 3) = .2;
      model = std::make_shared<StereoModelContext>(calibration, calibration,
                                                   left, right);
      camera = model->nominalCamera();
    }
    ImageGeometrySpec left;
    left.camera_id = raw ? 0 : 2;
    left.source_camera_id = 0;
    left.domain = raw ? MeasurementDomain::kRawSensorPixel
                      : MeasurementDomain::kRectifiedPixel;
    left.source_model = left.working_model =
        MakeCameraModel(model->rig().left().calibration());
    left.calibration_version = left.working_calibration_version =
        model->fingerprint();
    left.processing_version = "owner-observations";
    auto right = left;
    right.camera_id = raw ? 1 : 3;
    right.source_camera_id = 1;
    auto geometry = std::make_shared<StereoObservationGeometry>(
        camera, model, model, ImageGeometry(left), ImageGeometry(right));
    factory = std::make_shared<StereoFactorFactory>(camera, geometry, session);
  }
  void Initialize(LocalMappingBackend& b) {
    KeyframeProposal p;
    p.source = b.CurrentToken();
    p.frame.id = 0;
    p.frame.timestamp = 100;
    p.demand.requested = true;
    for (int i = 0; i < 30; ++i) {
      StereoSeed s;
      s.position = Vector3((i % 6 - 3) * .1, (i / 6 - 2) * .1, 5);
      Eigen::Vector2d left, right;
      const auto& rig = factory->geometry()->workingModel()->rig();
      Check(rig.ProjectLeft(s.position, left) &&
                rig.ProjectRight(s.position, right),
            "seed fixture outside actual camera model");
      s.measurement = {-1,
                       {float(left.x()), float(left.y())},
                       float(right.x()),
                       float(right.y())};
      p.seeds.push_back(s);
    }
    b.Process(*b.Admit(std::move(p)).ticket);
  }
};
void ExactProjection(const LocalMappingBackend& b) {
  const auto map = b.Read();
  for (const auto& frame : map.frames) {
    const auto range = b.Observations(frame.id);
    Check(range.size() == frame.observations.size(),
          "formal/index measurement count mismatch");
    for (size_t ordinal = 0; ordinal < range.size(); ++ordinal) {
      const auto actual = range.at(ordinal);
      const auto& expected = frame.observations[ordinal];
      Check(actual.point == expected.point && actual.pixel == expected.pixel &&
                actual.right == expected.right &&
                actual.right_y == expected.right_y &&
                actual.weight == expected.weight &&
                actual.binding == expected.binding,
            "formal/index actual measurement mismatch");
    }
  }
  for (size_t point = 0; point < map.points.size(); ++point) {
    std::vector<int> expected;
    size_t support = 0;
    for (const auto& frame : map.frames) {
      bool present = false;
      for (const auto& observation : frame.observations)
        present |= observation.point == int(point);
      if (present) {
        expected.push_back(frame.id);
        support += frame.keyframe;
      }
    }
    Check(b.Observers(int(point)) == expected &&
              b.KeyframeSupport(int(point)) == support,
          "formal/index reverse membership mismatch");
  }
}
// Missing append/import wiring, duplicate postings, historical raw-ID rewrites,
// payload-only changes and pose-only rebuilding must all be observable here.
void Projection(bool raw) {
  Fixture f(raw);
  LocalMappingBackend b(f.camera, f.config, f.session, f.factory);
  Check(b.ObservationStatistics().stored_frames == 0, "new owner not empty");
  f.Initialize(b);
  ExactProjection(b);
  auto old = b.Observations(0);
  Check(old.size() == 30 && b.Observers(0) == std::vector<int>{0} &&
            b.KeyframeSupport(0) == 1,
        "promotion missing observations");
  StereoFrame ordinary = b.Read().frames[0];
  ordinary.id = 1;
  ordinary.timestamp = 200;
  ordinary.observations = {ordinary.observations[0], ordinary.observations[0],
                           ordinary.observations[1]};
  b.CommitOrdinary(ordinary, b.CurrentToken());
  Check(b.Observations(1).size() == 3 &&
            b.Observers(0) == std::vector<int>({0, 1}) &&
            b.KeyframeSupport(0) == 1,
        "ordinary duplicate membership incorrect");
  ExactProjection(b);
  auto stats = b.ObservationStatistics();
  Check(stats.stored_frames == 2 && stats.posting_entries == 32 &&
            stats.last_updated_frames == 1 &&
            stats.last_updated_observations == 3 &&
            stats.total_updated_frames == 2,
        "append rebuilt history or stats incorrect");
  auto stable = b.Observations(1);
  b.ApplyLegacyUpdate("no-op", [](LocalMapWriteView) { return false; });
  Check(b.ObservationStatistics().total_updated_frames == 2,
        "false no-op rewrote records");
  b.ApplyLegacyUpdate("pose only", [](LocalMapWriteView m) {
    m.frames[0].pose.translation.x() += .1;
    return true;
  });
  Check(b.Observations(1).info().revision == stable.info().revision &&
            b.ObservationStatistics().total_updated_frames == 2,
        "pose update rewrote observation record");
  const auto original_binding = b.Observations(1).at(0).binding;
  b.ApplyLegacyUpdate("binding identity", [](LocalMapWriteView m) {
    auto binding = *m.frames[1].observations[0].binding;
    ++binding.group;
    m.frames[1].observations[0].binding =
        std::make_shared<const ObservationBinding>(std::move(binding));
    return true;
  });
  Check(b.Observations(1).at(0).binding != original_binding &&
            b.ObservationStatistics().total_updated_frames == 3,
        "binding-only observation identity update was skipped");
  b.ApplyLegacyUpdate("historical association", [](LocalMapWriteView m) {
    m.frames[0].observations.erase(m.frames[0].observations.begin());
    auto o = m.frames[1].observations[0];
    o.point = 2;
    o.pixel.x += .25f;
    o.right_y += .5f;
    o.weight = .75f;
    o.binding.reset();
    m.frames[1].observations = {o};
    return true;
  });
  Check(b.Observers(0).empty() && b.Observers(1) == std::vector<int>{0} &&
            b.Observers(2) == std::vector<int>({0, 1}) &&
            b.KeyframeSupport(2) == 1,
        "historical raw membership stale");
  Check(b.Observers(0).empty(), "legal unused point must have no observers");
  ExactProjection(b);
  auto updated = b.Observations(1).at(0);
  Check(updated.point == 2 &&
            updated.pixel.x == ordinary.observations[0].pixel.x + .25f &&
            updated.right_y == ordinary.observations[0].right_y + .5f &&
            updated.weight == .75f && updated.binding,
        "actual measurement payload lost");
  Check(old.size() == 30 && old.at(0).point == 0 && stable.size() == 3 &&
            stable.at(0).point == 0,
        "old immutable range invalidated");
  Check(b.ObservationStatistics().total_updated_frames == 5,
        "legacy touched unrelated records");
  LocalMappingBackend imported(f.camera, f.config, f.session, f.factory);
  imported.Import(b.Read().frames, b.Read().points, b.Read().keyframes);
  Check(imported.Observers(2) == std::vector<int>({0, 1}) &&
            imported.Observations(1).size() == 1 &&
            imported.ObservationStatistics().last_updated_frames == 2,
        "import projection incomplete");
  ExactProjection(imported);
  Reject([&] { b.Observations(-1); });
  Reject([&] { b.Observations(2); });
  Reject([&] { b.Observers(-1); });
  Reject([&] { b.Observers(30); });
  Reject([&] { b.KeyframeSupport(-1); });
  std::atomic<bool> rejected{false};
  std::thread other([&] {
    try {
      b.Observers(0);
    } catch (const std::logic_error&) {
      rejected = true;
    }
  });
  other.join();
  Check(rejected, "off-thread index read accepted");
  b.ApplyLegacyUpdate("nested", [&](LocalMapWriteView) {
    Reject([&] { b.Observations(0); });
    Reject([&] { b.Observers(0); });
    Reject([&] { b.KeyframeSupport(0); });
    Reject([&] { b.ObservationStatistics(); });
    return false;
  });
  for (bool role : {false, true}) {
    LocalMappingBackend failed(f.camera, f.config, f.session, f.factory);
    f.Initialize(failed);
    Reject([&] {
      failed.ApplyLegacyUpdate("invalid mutation", [&](LocalMapWriteView m) {
        if (role)
          m.frames[0].keyframe = false;
        else
          m.frames[0].observations[0].point = 999;
        return true;
      });
    });
    Reject([&] { failed.Observations(0); });
    Reject([&] { failed.Observers(0); });
    Reject([&] { failed.ObservationStatistics(); });
  }
}
void RangeOutlivesOwner() {
  Fixture f(false);
  const auto range = [&] {
    LocalMappingBackend b(f.camera, f.config, f.session, f.factory);
    f.Initialize(b);
    const auto pending = b.Admit(KeyframeProposal{});
    Check(!pending.ticket && b.ObservationStatistics().stored_frames == 1,
          "rejected proposal changed index");
    KeyframeProposal p;
    p.source = b.CurrentToken();
    p.frame.id = 1;
    p.frame.timestamp = 200;
    p.demand.requested = true;
    const auto ticket = *b.Admit(std::move(p)).ticket;
    Check(b.Cancel(ticket, "stop") &&
              b.ObservationStatistics().stored_frames == 1,
          "cancel changed index");
    return b.Observations(0);
  }();
  Check(range.size() == 30 && range.at(29).binding && range.at(29).point == 29,
        "range lost records after owner destruction");
}
void AllocationAtomicity() {
  Fixture f(false);
  for (int kind = 0; kind < 3; ++kind) {
    bool completed = false;
    for (long limit = 0; limit < 500 && !completed; ++limit) {
      LocalMappingBackend b(f.camera, f.config, f.session, f.factory);
      f.Initialize(b);
      StereoFrame append = b.Read().frames[0];
      append.id = 1;
      append.timestamp = 200;
      auto frames = b.Read().frames;
      auto points = b.Read().points;
      auto keys = b.Read().keyframes;
      LocalMappingBackend imported(f.camera, f.config, f.session, f.factory);
      KeyframeProposal proposal;
      proposal.source = b.CurrentToken();
      proposal.frame = append;
      proposal.demand.requested = true;
      std::optional<KeyframeTicket> ticket;
      if (kind == 1) ticket = b.Admit(std::move(proposal)).ticket;
      const auto source = b.CurrentToken();
      allocation_budget = limit;
      bool failed = false;
      try {
        if (kind == 0) b.CommitOrdinary(std::move(append), source);
        if (kind == 1) b.Process(*ticket);
        if (kind == 2)
          imported.Import(std::move(frames), std::move(points),
                          std::move(keys));
      } catch (const std::bad_alloc&) {
        failed = true;
      }
      allocation_budget = -1;
      if (failed) {
        Check(b.Read().frames.size() == 1 && b.Read().points.size() == 30 &&
                  b.ObservationStatistics().stored_frames == 1 &&
                  b.Observers(0) == std::vector<int>{0} &&
                  b.CurrentToken().revision == 1,
              "allocation failure partially appended formal map/index");
        Check(imported.Read().frames.empty() &&
                  imported.ObservationStatistics().stored_frames == 0,
              "allocation failure partially imported formal map/index");
      } else
        completed = true;
    }
    Check(completed,
          "allocation failure sweep never reached successful commit");
  }
}
void LandmarkRetirement(bool raw, bool aliases) {
  Fixture f(raw);
  LocalMappingBackend b(f.camera, f.config, f.session, f.factory, aliases);
  f.Initialize(b);
  Check(b.PointState(0) == LandmarkState::kCandidate,
        "new point not candidate");
  const auto observation = b.Read().frames[0].observations.front();
  StereoFrame ordinary;
  ordinary.id = 1;
  ordinary.timestamp = 101;
  ordinary.observations = {observation};
  ordinary.observations.front().binding.reset();
  b.CommitOrdinary(ordinary, b.CurrentToken());

  KeyframeProposal proposal;
  proposal.source = b.CurrentToken();
  proposal.frame = b.Read().frames[0];
  proposal.frame.id = 2;
  proposal.frame.timestamp = 102;
  for (auto& item : proposal.frame.observations) item.binding.reset();
  proposal.demand.requested = true;
  b.Process(*b.Admit(std::move(proposal)).ticket);
  Check(b.PointState(0) == LandmarkState::kConfirmed, "second KF not counted");

  b.ApplyLegacyUpdate("remove KF support", [](LocalMapWriteView map) {
    for (int id : {0, 2})
      map.frames[id].observations.erase(map.frames[id].observations.begin());
    return true;
  });
  Check(b.PointState(0) == LandmarkState::kCandidate &&
            b.Observers(0) == std::vector<int>{1},
        "ordinary frame support must keep the slot live");

  b.ApplyLegacyUpdate("transfer final support", [](LocalMapWriteView map) {
    auto moved = map.frames[1].observations.front();
    moved.binding.reset();
    map.frames[1].observations.clear();
    map.frames[2].observations.push_back(std::move(moved));
    return true;
  });
  Check(b.Observers(0) == std::vector<int>{2} &&
            b.PointState(0) == LandmarkState::kCandidate,
        "same transaction transfer incorrectly retired point");

  SnapshotRequirements request;
  request.point_ids = {0, 1};
  const auto before = b.CaptureSnapshot(request, f.config.tracking_budget);
  const auto token = b.CurrentToken();
  const auto xyz = b.Read().points[0].position;
  b.ApplyLegacyUpdate("remove final support", [](LocalMapWriteView map) {
    map.frames[2].observations.pop_back();
    return true;
  });
  Check(
      b.Observers(0).empty() && b.RetiredLandmarkCount() == (aliases ? 0 : 1) &&
          b.Read().points.size() == 30 && b.Read().points[0].position == xyz &&
          b.CurrentToken().geometry_generation > token.geometry_generation,
      "retirement changed stable slots or failed to invalidate old tokens");
  const auto after = b.CaptureSnapshot(request, f.config.tracking_budget);
  Check(before->FindPoint(0) && after->FindPoint(1) &&
            bool(after->FindPoint(0)) == aliases &&
            b.PointState(0) ==
                (aliases ? LandmarkState::kCandidate : LandmarkState::kRetired),
        "retirement not reflected in new tracking snapshot");
  ExactProjection(b);
  if (!aliases) {
    ordinary.id = 3;
    ordinary.timestamp = 103;
    const auto current = b.CurrentToken();
    Reject([&] { b.CommitOrdinary(ordinary, current); });
    Check(b.Read().frames.size() == 3 &&
              b.CurrentToken().revision == current.revision,
          "retired ID rejection changed the formal map");
  }
}

void CandidateDormancy(bool raw) {
  Fixture f(raw);
  f.config.ba_window = 2;
  LocalMappingBackend b(f.camera, f.config, f.session, f.factory);
  f.Initialize(b);
  const auto old = b.Read().frames[0].observations.front();
  for (int id = 1; id <= 2; ++id) {
    KeyframeProposal p;
    p.source = b.CurrentToken();
    p.frame.id = id;
    p.frame.timestamp = 100 + id;
    p.demand.requested = true;
    for (const auto& o : b.Read().frames[0].observations) {
      if (o.point == 0) continue;
      auto next = o;
      next.binding.reset();
      p.frame.observations.push_back(std::move(next));
    }
    p.seeds.emplace_back();
    p.seeds[0].position = Vector3(.25, .25, 5);
    Eigen::Vector2d left, right;
    const auto& rig = f.factory->geometry()->workingModel()->rig();
    Check(rig.ProjectLeft(p.seeds[0].position, left) &&
              rig.ProjectRight(p.seeds[0].position, right),
          "dormancy fixture seed projection");
    p.seeds[0].measurement = {-1,
                              {float(left.x()), float(left.y())},
                              float(right.x()),
                              float(right.y())};
    b.Process(*b.Admit(std::move(p)).ticket);
    Check(b.PointState(0) ==
              (id == 1 ? LandmarkState::kCandidate : LandmarkState::kDormant),
          "candidate grace window is not measured in committed keyframes");
  }
  Check(b.PointState(1) == LandmarkState::kConfirmed &&
            b.Observers(0) == std::vector<int>{0},
        "dormancy changed confirmed state or detached historical support");
  StereoFrame recovered;
  recovered.id = 3;
  recovered.timestamp = 103;
  recovered.observations = {old};
  recovered.observations[0].binding.reset();
  b.CommitOrdinary(std::move(recovered), b.CurrentToken());
  Check(b.PointState(0) == LandmarkState::kCandidate,
        "fresh ordinary support did not reactivate candidate");
}

void BundleReconciliation() {
  Fixture f(false);
  LocalMappingBackend b(f.camera, f.config, f.session, f.factory);
  std::vector<Landmark> points;
  for (int j = 0; j < 40; ++j)
    points.push_back(
        {Vector3((j % 8 - 4) * .12, (j / 8 - 2) * .13, 3 + .03 * j)});
  std::vector<StereoFrame> frames(3);
  for (int id = 0; id < 3; ++id) {
    auto& frame = frames[id];
    frame.id = id;
    frame.timestamp = 100 + id;
    frame.keyframe = true;
    frame.anchor = id;
    frame.pose.translation.x() = .03 * id;
    for (int j = 0; j < 40; ++j) {
      const auto local = frame.pose.Transform(points[j].position);
      const float x = f.camera.fx * local.x() / local.z() + f.camera.cx;
      const float y = f.camera.fy * local.y() / local.z() + f.camera.cy;
      frame.observations.push_back(
          {j,
           {x, y},
           float(x - f.camera.fx * f.camera.baseline / local.z()),
           y});
    }
  }
  {
    LocalMappingBackend pose_only(f.camera, f.config, f.session, f.factory);
    auto perturbed = frames;
    perturbed[2].pose.translation.x() += .02;
    pose_only.Import(std::move(perturbed), points, {0, 1, 2});
    const auto before = pose_only.Observations(2);
    const auto source = pose_only.CurrentToken();
    BundleWorker worker(f.camera, 2, 20, f.factory);
    Check(worker
              .SubmitTagged(
                  pose_only.Read().frames, pose_only.Read().points,
                  pose_only.Read().keyframes,
                  {source, source.reference_frame, source.reference_timestamp})
              .submitted,
          "pose-only BA did not submit");
    const auto solved = pose_only.ApplyBundleFeedback(worker, true);
    Check(
        solved.applied_previous && solved.geometry_changed &&
            pose_only.ObservationStatistics().total_updated_frames == 3 &&
            pose_only.Observations(2).info().revision == before.info().revision,
        "pose-only BA replaced observation records");
    ExactProjection(pose_only);
  }
  frames[2].observations[0].pixel.y += 30;
  frames[2].observations[0].right_y += 30;
  frames[2].observations.push_back(frames[2].observations[0]);
  frames[2].pose.translation.x() += .02;
  b.Import(std::move(frames), std::move(points), {0, 1, 2});
  auto old = b.Observations(2);
  auto fixed = b.Observations(0);
  BundleWorker worker(f.camera, 2, 20, f.factory);
  const auto token = b.CurrentToken();
  Check(worker
            .SubmitTagged(
                b.Read().frames, b.Read().points, b.Read().keyframes,
                {token, token.reference_frame, token.reference_timestamp})
            .submitted,
        "real BA outlier fixture did not submit");
  const auto result = b.ApplyBundleFeedback(worker, true);
  Check(result.applied_previous && result.geometry_changed &&
            b.Observations(2).size() == 40 && old.size() == 41 &&
            b.Observations(2).at(39).point == 0 &&
            b.Observers(0) == std::vector<int>({0, 1, 2}),
        "BA selected outlier pruning lost unselected duplicate or index");
  Check(b.Observations(0).info().revision == fixed.info().revision &&
            b.ObservationStatistics().last_updated_frames == 1,
        "BA rebuilt unchanged or unmerged history");
  ExactProjection(b);
  const auto statistics = b.ObservationStatistics();
  BundleWorker stale(f.camera, 2, 0, f.factory);
  Check(stale
            .SubmitTagged(
                b.Read().frames, b.Read().points, b.Read().keyframes,
                {token, token.reference_frame, token.reference_timestamp})
            .submitted,
        "stale BA did not submit");
  Check(b.ApplyBundleFeedback(stale, true).stale_rejected == 1 &&
            b.ObservationStatistics().total_updated_frames ==
                statistics.total_updated_frames,
        "stale BA replaced observation records");
}

}  // namespace
int main() {
  try {
    Projection(false);
    Projection(true);
    RangeOutlivesOwner();
    AllocationAtomicity();
    LandmarkRetirement(false, false);
    LandmarkRetirement(true, false);
    LandmarkRetirement(false, true);
    CandidateDormancy(false);
    CandidateDormancy(true);
    BundleReconciliation();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
