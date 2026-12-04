#include <cstdlib>
#include <new>

#include "keyframe_prepared_map_write_fixture.h"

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
using namespace prepared_test;
std::string State(const Fixture& f) {
  return MapWriteTestPeer::State(f.geometry, f.observations);
}
void Control() {
  Fixture f;
  PreparedMapWrite p(f.geometry, f.observations, f.Batch());
  p.Validate();
  p.Commit();
  Check(ObservationReadView(f.oroot, &f.observations).RawObservers(1) ==
            std::vector<int>({30, 90, 91}),
        "negative fixture valid control");
}
template <class E = std::invalid_argument, class F>
void RejectBatch(F mutate) {
  Control();
  Fixture f;
  auto before = State(f);
  ObservationReadView old(f.oroot, &f.observations);
  GeometryReadOperation oldg(f.groot, &f.geometry);
  auto b = f.Batch();
  mutate(b);
  Throws<E>(
      [&] { PreparedMapWrite p(f.geometry, f.observations, std::move(b)); });
  Check(State(f) == before, "rejection preserves exact paired state");
  Payload(old.RawObservations(10).at(0), Obs(1, 10));
  Check(oldg.PointRecord(1).revision() == 1,
        "old geometry query survives rejection");
}
void Admission() {
  RejectBatch([](auto& b) { b = {}; });
  RejectBatch([](auto& b) { b.sequence = 0; });
  RejectBatch([](auto& b) { b.points.push_back(b.points[0]); });
  RejectBatch([](auto& b) { b.frames.push_back(b.frames[0]); });
  RejectBatch(
      [](auto& b) { b.observation_frames.push_back(b.observation_frames[0]); });
  RejectBatch(
      [](auto& b) { b.frames.back() = Frame(30, true, 4); });  // late stamp
  RejectBatch(
      [](auto& b) { b.points.back() = Point(2000000000, 3, 2, {75, 3}); });
  RejectBatch(
      [](auto& b) { b.points.back() = Point(2000000000, 3, 2, {74, 4}); });
  RejectBatch([](auto& b) {
    b.observation_frames.back() = Raw(30, {}, true, 3, 2, 75);
  });
  RejectBatch(
      [](auto& b) { b.observation_frames.back() = Raw(30, {}, true, 4); });
  RejectBatch([](auto& b) { b.points[0] = Point(1, 3, 1); });
  RejectBatch([](auto& b) { b.frames[0] = Frame(10, true, 3, 1); });
  RejectBatch(
      [](auto& b) { b.observation_frames[0] = Raw(10, {}, true, 3, 1); });
  RejectBatch([](auto& b) {
    b.sequence = 1;
    b.points = {Point(1, 1, 2)};
    b.frames.clear();
    b.observation_frames.clear();
  });
  RejectBatch([](auto& b) {
    b.sequence = 1;
    b.points.clear();
    b.frames = {Frame(10, true, 1, 2)};
    b.observation_frames.clear();
  });
  RejectBatch([](auto& b) {
    b.sequence = 1;
    b.points.clear();
    b.frames.clear();
    b.observation_frames = {Raw(10, {}, true, 1, 2)};
  });
  RejectBatch([](auto& b) { b.frames[0] = Frame(10, false); });
  RejectBatch([](auto& b) { b.observation_frames[0] = Raw(10, {}, false); });
  RejectBatch(
      [](auto& b) { b.observation_frames.back() = Raw(30, {}, false); });
  // Opposite-store roles without an incoming record in that store.
  RejectBatch([](auto& b) {
    b.frames = {Frame(91, false)};
    b.observation_frames.clear();
  });
  RejectBatch([](auto& b) {
    b.frames.clear();
    b.observation_frames = {Raw(10, {}, false)};
  });
  Fixture f;
  ObservationOverlay wrong(75);
  auto before = MapWriteTestPeer::State(f.geometry, wrong);
  Throws<std::invalid_argument>(
      [&] { PreparedMapWrite p(f.geometry, wrong, f.Batch()); });
  Check(before == MapWriteTestPeer::State(f.geometry, wrong),
        "store session failure atomic");
}
void GeometryOnlyRoleMismatch() {
  Fixture f;
  f.geometry.PutFrame(Frame(88, true, 2, 1));
  auto incoming = Raw(88, {Obs(1, 88)}, false, 3, 1);
  // This ordinary raw record is valid by itself. No retained raw frame88 can
  // reject it during observation staging: only the opposite geometry role can.
  ObservationOverlay raw_control(74);
  raw_control.PutFrame(incoming);
  auto accepted =
      ObservationReadView(f.oroot, &raw_control).RawObservations(88);
  Check(!accepted.info().keyframe && accepted.info().last_seq == 3 &&
            raw_control.generation() == 1,
        "standalone raw role control is accepted");
  Payload(accepted.at(0), Obs(1, 88));
  GeometryReadOperation oldg(f.groot, &f.geometry);
  ObservationReadView oldraw(f.oroot, &f.observations);
  Check(oldg.FrameRecord(88).keyframe(), "only geometry retains frame88");
  Throws<std::out_of_range>([&] { oldraw.RawObservations(88); });
  const auto state = State(f);
  const auto gg = f.geometry.generation(), og = f.observations.generation();
  LocalMapWriteBatch batch;
  batch.sequence = 3;
  batch.points = {Point(1)};
  batch.observation_frames = {incoming};
  Throws<std::invalid_argument>([&] {
    PreparedMapWrite rejected(f.geometry, f.observations, std::move(batch));
  });
  Check(State(f) == state && f.geometry.generation() == gg &&
            f.observations.generation() == og,
        "opposite geometry role rejection preserves both exact stores");
  Check(oldg.PointRecord(1).revision() == 1 && oldg.FrameRecord(88).keyframe(),
        "geometry queries survive isolated role rejection");
  Payload(oldraw.RawObservations(10).at(0), Obs(1, 10));
  Throws<std::out_of_range>([&] { oldraw.RawObservations(88); });
}
void BoundaryGuards() {
  Control();
  for (int kind = 0; kind < 4; ++kind) {
    Fixture f;
    if (kind == 0) MapWriteTestPeer::Sealed(f.geometry, true);
    if (kind == 1) MapWriteTestPeer::Generation(f.geometry, UINT64_MAX);
    if (kind == 2) MapWriteTestPeer::Generation(f.observations, UINT64_MAX);
    auto state = State(f);
    if (kind == 0)
      Throws<std::logic_error>(
          [&] { PreparedMapWrite p(f.geometry, f.observations, f.Batch()); });
    if (kind == 1 || kind == 2)
      Throws<std::overflow_error>(
          [&] { PreparedMapWrite p(f.geometry, f.observations, f.Batch()); });
    if (kind == 3) {
      bool rejected = false;
      std::thread other([&] {
        try {
          PreparedMapWrite p(f.geometry, f.observations, f.Batch());
        } catch (const std::logic_error&) {
          rejected = true;
        }
      });
      other.join();
      Check(rejected, "off-thread preparation");
    }
    Check(State(f) == state, "boundary preparation atomic");
  }
  for (int kind = 0; kind < 5; ++kind) {
    Fixture f;
    auto batch = f.Batch();
    // One-sided tokens still validate the OTHER captured generation.
    if (kind == 0) {
      batch.frames.clear();
      batch.points.clear();
    }
    if (kind == 1) batch.observation_frames.clear();
    PreparedMapWrite p(f.geometry, f.observations, std::move(batch));
    if (kind == 0) f.geometry.PutPoint(Point(88));
    if (kind == 1) f.observations.PutFrame(Raw(88, {}));
    if (kind == 2) MapWriteTestPeer::Sealed(f.geometry, true);
    auto state = State(f);
    if (kind < 3) {
      Throws<std::logic_error>([&] { p.Validate(); });
      Throws<std::logic_error>([&] { p.Commit(); });
    }
    if (kind == 3) {
      bool v = false, c = false;
      std::thread other([&] {
        try {
          p.Validate();
        } catch (const std::logic_error&) {
          v = true;
        }
        try {
          p.Commit();
        } catch (const std::logic_error&) {
          c = true;
        }
      });
      other.join();
      Check(v && c, "off-thread validate and commit");
    }
    if (kind == 4) {
      PreparedMapWrite q(f.geometry, f.observations, f.Batch());
      q.Commit();
      state = State(f);
      Throws<std::logic_error>([&] { p.Commit(); });
      Throws<std::logic_error>([&] { q.Commit(); });
    }
    Check(State(f) == state, "invalid commit preserves both stores");
  }
  // Untouched exhausted generations are permitted.
  for (bool geometry_only : {false, true}) {
    Fixture f;
    LocalMapWriteBatch b;
    b.sequence = 3;
    if (geometry_only) {
      b.points = {Point(1)};
      MapWriteTestPeer::Generation(f.observations, UINT64_MAX);
    } else {
      b.observation_frames = {Raw(10, {})};
      MapWriteTestPeer::Generation(f.geometry, UINT64_MAX);
    }
    PreparedMapWrite p(f.geometry, f.observations, std::move(b));
    p.Commit();
  }
}
void FaultInjection() {
  size_t failures = 0, successful_allocations = 0;
  bool succeeded = false;
  for (long fail = 0; fail < 10000; ++fail) {
    Fixture f;
    auto batch = f.Batch();
    const auto state = State(f);
    auto old =
        ObservationReadView(f.oroot, &f.observations).RawObservations(10);
    allocation_calls = 0;
    allocation_budget = fail;
    std::unique_ptr<PreparedMapWrite> p;
    try {
      p = std::make_unique<PreparedMapWrite>(f.geometry, f.observations,
                                             std::move(batch));
    } catch (const std::bad_alloc&) {
      allocation_budget = -1;
      ++failures;
      Check(State(f) == state, "allocation failure prepare strong guarantee");
      Payload(old.at(0), Obs(1, 10));
      continue;
    }
    allocation_budget = -1;
    successful_allocations = allocation_calls;
    Check(State(f) == state, "successful prepare still unpublished");
    allocation_calls = 0;
    allocation_budget = 0;
    std::shared_ptr<const LocalMapWriteLease> lease;
    try {
      lease = p->Commit();
    } catch (...) {
      allocation_budget = -1;
      throw;
    }
    allocation_budget = -1;
    Check(allocation_calls == 0 && lease->sequence() == 3,
          "valid commit performs zero allocations");
    Check(ObservationReadView(f.oroot, &f.observations).RawObservers(1) ==
              std::vector<int>({30, 90, 91}),
          "fail-all commit actually publishes");
    Payload(old.at(0), Obs(1, 10));
    succeeded = true;
    break;
  }
  Check(succeeded && failures > 20 && successful_allocations == failures,
        "bounded exhaustive preparation allocation failures");
  std::cout << "prepare failed at each of " << failures
            << " allocations; successful Commit allocations=0\n";
}
void ObservationFaultInjection() {
  size_t failures = 0;
  bool succeeded = false;
  for (long fail = 0; fail < 10000; ++fail) {
    Fixture f;
    auto frames = f.Batch().observation_frames;
    const auto state = State(f);
    auto old =
        ObservationReadView(f.oroot, &f.observations).RawObservations(10);
    allocation_calls = 0;
    allocation_budget = fail;
    std::unique_ptr<PreparedObservationWrite> prepared;
    try {
      prepared = std::make_unique<PreparedObservationWrite>(f.observations,
                                                            std::move(frames));
    } catch (const std::bad_alloc&) {
      allocation_budget = -1;
      ++failures;
      Check(State(f) == state, "observation prepare allocation failure atomic");
      Payload(old.at(0), Obs(1, 10));
      continue;
    }
    allocation_budget = -1;
    Check(State(f) == state, "observation prepare is unpublished");
    Check(allocation_calls == failures,
          "each prepare allocation was exercised");
    allocation_calls = 0;
    allocation_budget = 0;
    try {
      prepared->Validate();
      prepared->Commit();
    } catch (...) {
      allocation_budget = -1;
      throw;
    }
    allocation_budget = -1;
    Check(allocation_calls == 0, "observation commit must not allocate");
    Check(ObservationReadView(f.oroot, &f.observations).RawObservers(1) ==
              std::vector<int>({30, 90, 91}),
          "allocation-free observation commit installs final postings");
    Payload(old.at(0), Obs(1, 10));
    succeeded = true;
    break;
  }
  Check(succeeded && failures > 10, "exhaustive observation prepare failures");
  std::cout << "observation prepare failed at each of " << failures
            << " allocations; Validate/Commit allocations=0\n";
}
}  // namespace
int main() {
  try {
    Admission();
    GeometryOnlyRoleMismatch();
    BoundaryGuards();
    FaultInjection();
    ObservationFaultInjection();
  } catch (const std::exception& e) {
    allocation_budget = -1;
    std::cerr << e.what() << '\n';
    return 1;
  }
}
