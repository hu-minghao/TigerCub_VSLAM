#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <iostream>
#include <new>
#include <thread>

#include "extras/vslam_keyframe_localization/bundle_worker.h"
#include "extras/vslam_keyframe_localization/local_map_snapshot.h"
#include "keyframe_landmark_origins_fixture.h"

namespace {
thread_local long allocation_budget = -1;
thread_local size_t origin_allocations = 0;
void Allocation(size_t n) {
  if (allocation_budget >= 0) {
    if (n == 30 * sizeof(keyframe::LandmarkOrigin) ||
        n == 60 * sizeof(keyframe::LandmarkOrigin))
      ++origin_allocations;
    if (allocation_budget-- == 0) throw std::bad_alloc();
  }
}
void* Allocate(size_t n) {
  Allocation(n);
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void* Aligned(size_t n, size_t alignment) {
  Allocation(n);
  void* p = nullptr;
  if (!posix_memalign(&p, alignment, n ? n : 1)) return p;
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
using namespace origins_test;
// Wrong world/local coordinates, pre-stamp measurements, inferred source, or
// rewriting earlier IDs must fail these exact birth facts.
void Promotion(bool raw) {
  Fixture f(raw);
  LocalMappingBackend owner(f.camera, f.config, f.session, f.factory);
  Check(owner.LandmarkOrigins().origins.empty(), "new owner has origins");
  const auto proposal = f.Proposal(owner);
  owner.Process(*owner.Admit(proposal).ticket);
  Consistent(owner, 30, 1);
  const auto before = owner.LandmarkOrigins();
  Check(before.retained_capacity_bytes >=
            before.origins.size() * sizeof(LandmarkOrigin),
        "snapshot retained bytes not measured");
  for (size_t i = 0; i < 30; ++i) {
    const auto& origin = before.origins[i];
    const auto& seed = proposal.seeds[i];
    const auto& actual = owner.Read().frames[0].observations[i];
    Check(origin.source == (raw ? LandmarkSource::kRawStereoSeed
                                : LandmarkSource::kRectifiedStereoSeed) &&
              origin.birth_keyframe == 0 &&
              origin.point_left == std::array<double, 3>{seed.position.x(),
                                                         seed.position.y(),
                                                         seed.position.z()} &&
              origin.measurement.point == int(i) &&
              SameObservation(origin.measurement, actual) &&
              origin.measurement.binding &&
              origin.measurement.binding->exposure_seconds ==
                  std::array<double, 2>{.01, .02},
          "birth fact missing or captured before stamping");
    Check(owner.Read().points[i].position.x() == seed.position.x() - 1,
          "fixture failed to distinguish seed and world coordinates");
  }
  auto next = f.Proposal(owner);
  next.frame.observations = owner.Read().frames[0].observations;
  owner.Process(*owner.Admit(next).ticket);
  Consistent(owner, 60, 2);
  const auto after = owner.LandmarkOrigins();
  for (size_t i = 30; i < 60; ++i)
    Check(after.origins[i].birth_keyframe == 1 &&
              after.origins[i].measurement.point == int(i) &&
              after.origins[i].measurement.binding->frame == 1,
          "append origins not aligned with stable point slots");
  Check(before.origins.size() == 30 &&
            before.origins[0].measurement.binding->frame == 0,
        "by-value snapshot changed after append");
  owner.ApplyLegacyUpdate("association and geometry", [](LocalMapWriteView m) {
    m.points[0].position.x() += 2;
    m.frames[0].observations.erase(m.frames[0].observations.begin());
    m.frames[1].observations[0].point = 1;
    m.frames[1].observations[0].pixel.x += .2f;
    m.frames[1].observations[0].binding.reset();
    return true;
  });
  SameOrigins(after, owner.LandmarkOrigins());
  auto ordinary = owner.Read().frames.back();
  ordinary.id = 2;
  ordinary.timestamp += 100;
  owner.CommitOrdinary(ordinary, owner.CurrentToken());
  SameOrigins(after, owner.LandmarkOrigins());
  Consistent(owner, 60, 3);
  LocalMappingBackend imported(f.camera, f.config, f.session, f.factory);
  imported.Import(owner.Read().frames, owner.Read().points,
                  owner.Read().keyframes);
  Consistent(imported, 60, 3);
  for (const auto& origin : imported.LandmarkOrigins().origins)
    Check(origin.source == LandmarkSource::kArchiveUnknown &&
              origin.birth_keyframe == -1 && !origin.measurement.binding,
          "import guessed unknown birth facts");
}
void RejectionAndAccess() {
  Fixture f;
  LocalMappingBackend owner(f.camera, f.config, f.session, f.factory);
  auto stale = f.Proposal(owner);
  ++stale.source.revision;
  Check(!owner.Admit(stale).ticket, "stale proposal accepted");
  auto ticket = *owner.Admit(f.Proposal(owner)).ticket;
  owner.Cancel(ticket, "cancel");
  Reject([&] { owner.Process(ticket); });
  Consistent(owner, 0, 0);
  auto bad = f.Proposal(owner);
  bad.seeds[0].position.z() = -1;
  ticket = *owner.Admit(std::move(bad)).ticket;
  Reject([&] { owner.Process(ticket); });
  Consistent(owner, 0, 0);
  f.Initialize(owner);
  const auto stable = owner.LandmarkOrigins();
  LocalMappingBackend invalid(f.camera, f.config, f.session, f.factory);
  auto frames = owner.Read().frames;
  frames[0].id = 7;
  Reject([&] { invalid.Import(frames, owner.Read().points, {0}); });
  Consistent(invalid, 0, 0);
  ticket = *owner.Admit(f.Proposal(owner)).ticket;
  owner.ApplyLegacyUpdate("invalidate pending", [](LocalMapWriteView m) {
    m.points[0].position.x() += .1;
    return true;
  });
  Reject([&] { owner.Process(ticket); });
  SameOrigins(stable, owner.LandmarkOrigins());
  std::atomic<bool> rejected{false};
  std::thread other([&] {
    try {
      owner.LandmarkOrigins();
    } catch (const std::logic_error&) {
      rejected = true;
    }
  });
  other.join();
  Check(rejected, "off-thread origin snapshot accepted");
  owner.ApplyLegacyUpdate("nested", [&](LocalMapWriteView) {
    Reject([&] { owner.LandmarkOrigins(); });
    return false;
  });
  SnapshotRequirements requirements;
  requirements.host_frames = {0};
  owner.CaptureSnapshot(requirements, {}, [&](int id) {
    Reject([&] { owner.LandmarkOrigins(); });
    return id;
  });
  Reject([&] {
    owner.ApplyLegacyUpdate("failure", [](LocalMapWriteView) -> bool {
      throw std::runtime_error("failure");
    });
  });
  Reject([&] { owner.LandmarkOrigins(); });
  Check(stable.origins[0].measurement.binding->frame == 0,
        "snapshot lost binding after owner fenced");
  const auto lifetime = [&] {
    LocalMappingBackend temporary(f.camera, f.config, f.session, f.factory);
    f.Initialize(temporary);
    return temporary.LandmarkOrigins();
  }();
  Check(lifetime.origins.size() == 30 &&
            lifetime.origins[29].measurement.binding->frame == 0,
        "snapshot did not outlive owner");
}
// Sweep every allocation, including the origin preparation and owner reserve.
void AllocationAtomicity() {
  Fixture f;
  f.config.keyframe_lifecycle_evaluation = true;
  bool observed_retained_spare_capacity = false;
  for (int kind = 0; kind < 3; ++kind) {
    const bool import = kind == 2;
    const bool append = kind == 1;
    bool complete = false;
    size_t max_origin_allocations = 0;
    long failures = 0;
    for (long limit = 0; limit < 1000 && !complete; ++limit) {
      LocalMappingBackend owner(f.camera, f.config, f.session, f.factory);
      LocalMappingBackend imported(f.camera, f.config, f.session, f.factory);
      if (append) f.Initialize(owner);
      const auto original = owner.LandmarkOrigins();
      auto proposal = f.Proposal(owner);
      std::optional<KeyframeTicket> ticket;
      std::vector<StereoFrame> frames;
      std::vector<Landmark> points;
      if (import) {
        f.Initialize(owner);
        frames = owner.Read().frames;
        points = owner.Read().points;
      } else
        ticket = owner.Admit(std::move(proposal)).ticket;
      origin_allocations = 0;
      allocation_budget = limit;
      bool failed = false;
      try {
        if (import)
          imported.Import(std::move(frames), std::move(points), {0});
        else
          owner.Process(*ticket);
      } catch (const std::bad_alloc&) {
        failed = true;
      }
      allocation_budget = -1;
      max_origin_allocations =
          std::max(max_origin_allocations, origin_allocations);
      if (failed) {
        ++failures;
        Consistent(import ? imported : owner, append ? 30 : 0, append ? 1 : 0);
        const auto unchanged = (import ? imported : owner).LandmarkOrigins();
        SameOrigins(original, unchanged);
        if (append && unchanged.retained_capacity_bytes >
                          unchanged.origins.capacity() * sizeof(LandmarkOrigin))
          observed_retained_spare_capacity = true;
        Check((import ? imported : owner).CurrentToken().revision ==
                  (append ? 1u : 0u),
              "failed origin preparation advanced revision");
        if (!import)
          Check(owner.TakeEvents().back().stage == KeyframeStage::kCancelled,
                "failed promotion not cancelled");
      } else {
        Consistent(import ? imported : owner, append ? 60 : 30, append ? 2 : 1);
        complete = true;
      }
    }
    Check(complete && max_origin_allocations >= (import ? 1u : 2u),
          "allocation sweep missed origin preparation/reserve");
    std::cout << (import   ? "import"
                  : append ? "append"
                           : "promotion")
              << " atomic through " << failures
              << " allocations; origin blocks=" << max_origin_allocations
              << '\n';
  }
  Check(observed_retained_spare_capacity,
        "snapshot omitted manager capacity retained after failed append");
}
void BundlePreservesOrigins() {
  Fixture f;
  LocalMappingBackend owner(f.camera, f.config, f.session, f.factory);
  f.Initialize(owner);
  for (int id = 1; id < 3; ++id) {
    auto p = f.Proposal(owner);
    p.seeds.clear();
    p.frame = owner.Read().frames[0];
    p.frame.id = id;
    p.frame.timestamp = 100 + id * 100;
    p.frame.pose.translation.x() += .02 * id;
    owner.Process(*owner.Admit(std::move(p)).ticket);
  }
  const auto before = owner.LandmarkOrigins();
  BundleWorker worker(f.camera, 2, 20, f.factory);
  const auto token = owner.CurrentToken();
  Check(
      worker
          .SubmitTagged(
              owner.Read().frames, owner.Read().points, owner.Read().keyframes,
              {token, token.reference_frame, token.reference_timestamp})
          .submitted,
      "BA fixture failed to submit");
  const auto solved = owner.ApplyBundleFeedback(worker, true);
  Check(solved.applied_previous && solved.geometry_changed,
        "BA fixture did not change geometry");
  SameOrigins(before, owner.LandmarkOrigins());
  Consistent(owner, 30, 3);
}
}  // namespace
int main() {
  try {
    Promotion(false);
    Promotion(true);
    RejectionAndAccess();
    AllocationAtomicity();
    BundlePreservesOrigins();
    Check(
        std::string(LandmarkSourceName(LandmarkSource::kRectifiedStereoSeed)) ==
                "rectified_stereo_seed" &&
            std::string(LandmarkSourceName(LandmarkSource::kRawStereoSeed)) ==
                "raw_stereo_seed" &&
            std::string(LandmarkSourceName(LandmarkSource::kArchiveUnknown)) ==
                "archive_unknown",
        "source serialization");
  } catch (const std::exception& e) {
    allocation_budget = -1;
    std::cerr << e.what() << '\n';
    return 1;
  }
}
