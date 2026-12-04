#include <atomic>
#include <condition_variable>
#include <cstdlib>
#include <mutex>
#include <new>

#include "keyframe_prepared_map_write_fixture.h"

namespace {
struct Watched {
  const void* address = nullptr;
  std::atomic<int> deletion_thread{0};
};
Watched watched[4];
std::atomic<bool> watching{false};
thread_local bool backend_thread = false;
void Observe(void* p) noexcept {
  if (watching.load(std::memory_order_acquire)) {
    for (auto& w : watched)
      if (p && p == w.address)
        w.deletion_thread.store(backend_thread ? 2 : 1,
                                std::memory_order_release);
  }
  std::free(p);
}
void* Allocate(size_t n) {
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void* Aligned(size_t n, size_t a) {
  void* p = nullptr;
  if (posix_memalign(&p, a, n ? n : 1) == 0) return p;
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
void operator delete(void* p) noexcept { Observe(p); }
void operator delete[](void* p) noexcept { Observe(p); }
void operator delete(void* p, size_t) noexcept { Observe(p); }
void operator delete[](void* p, size_t) noexcept { Observe(p); }
void operator delete(void* p, std::align_val_t) noexcept { Observe(p); }
void operator delete[](void* p, std::align_val_t) noexcept { Observe(p); }
void operator delete(void* p, size_t, std::align_val_t) noexcept { Observe(p); }
void operator delete[](void* p, size_t, std::align_val_t) noexcept {
  Observe(p);
}

namespace {
using namespace prepared_test;
void ResetWatches() {
  watching.store(false, std::memory_order_release);
  for (auto& w : watched) {
    w.address = nullptr;
    w.deletion_thread.store(0);
  }
}
void NotDeleted() {
  for (auto& w : watched)
    Check(w.deletion_thread.load() == 0,
          "exact old and staged buffers remain protected");
}
void BackendHandoff() {
  ResetWatches();
  Fixture f;
  constexpr int kPostingFrames = 1024;
  std::vector<Observation> payload{Obs(1, 44), Obs(555, 45), Obs(555, 46)};
  watched[0].address = payload.data();
  f.observations.PutFrame(Raw(10, std::move(payload), true, 3, 2));
  for (int i = 0; i < kPostingFrames - 1; ++i)
    f.observations.PutFrame(Raw(1000 + i, {Obs(555)}, false, 3, 1));
  Check(
      ObservationReadView(f.oroot, &f.observations).RawObservers(555).size() ==
          kPostingFrames,
      "old posting has 1024 distinct actual frame memberships");
  watched[1].address = MapWriteTestPeer::Posting(f.observations, 1);
  watched[2].address = MapWriteTestPeer::Posting(f.observations, 555);
  Check(watched[0].address && watched[1].address && watched[2].address,
        "track real original allocation addresses");
  watching.store(true, std::memory_order_release);
  std::optional<ObservationRange> oldraw =
      ObservationReadView(f.oroot, &f.observations).RawObservations(10);
  std::optional<CanonicalObservationRange> oldcanonical =
      CanonicalObservationReadView(
          ObservationReadView(f.oroot, &f.observations),
          MakeIdentityAliases(f.e), 3)
          .Observations(10);
  Observation value = oldraw->at(0);
  LocalMapWriteBatch b;
  b.sequence = 4;
  b.points = {Point(1, 4, 2)};
  b.observation_frames = {Raw(10, {Obs(2, 50)}, true, 4, 3),
                          Raw(20, {}, false, 4, 2)};
  for (int i = 0; i < kPostingFrames - 1; ++i)
    b.observation_frames.push_back(Raw(1000 + i, {}, false, 4, 2));
  auto token = std::make_unique<PreparedMapWrite>(f.geometry, f.observations,
                                                  std::move(b));
  const auto& staged = MapWriteTestPeer::StagedPosting(*token, 555);
  Check(staged.empty() && staged.capacity() >= kPostingFrames,
        "final empty staged posting retains its 1024-member copied capacity");
  watched[3].address = staged.data();
  Check(watched[3].address && watched[3].address != watched[2].address,
        "track actual staged allocation separately from original old posting");
  std::cout << "staged posting555 size=" << staged.size()
            << " capacity=" << staged.capacity() << " N=" << kPostingFrames
            << std::endl;
  NotDeleted();
  auto front = token->Commit();
  // This assertion must fail before creating a backend thread on the old bug.
  Check(watched[3].deletion_thread.load() == 0,
        "Commit freed the exact empty staged posting buffer");
  NotDeleted();
  Check(MapWriteTestPeer::Posting(f.observations, 1) != watched[1].address,
        "nonempty posting installs distinct buffer");
  Check(ObservationReadView(f.oroot, &f.observations).RawObservers(555).empty(),
        "empty posting removed after original buffer retained");
  auto independent_new =
      ObservationReadView(f.oroot, &f.observations).RawObservations(10);
  std::mutex mutex;
  std::condition_variable cv;
  bool ready = false, release = false;
  // A real backend owns its retained ticket BEFORE frontend protection drops.
  // This explicit ordering is the fixture's guarantee: journal/registry service
  // and safety of prematurely released leases are not implemented here.
  std::thread backend(
      [ticket = front, &mutex, &cv, &ready, &release]() mutable {
        backend_thread = true;
        {
          std::unique_lock<std::mutex> lock(mutex);
          ready = true;
          cv.notify_one();
          cv.wait(lock, [&] { return release; });
        }
        ticket.reset();
      });
  {
    std::unique_lock<std::mutex> lock(mutex);
    cv.wait(lock, [&] { return ready; });
  }
  token.reset();
  front.reset();
  NotDeleted();
  Payload(oldraw->at(0), Obs(1, 44));
  Check(oldcanonical->size() == 2,
        "old canonical range retains original duplicate policy");
  oldraw.reset();
  oldcanonical.reset();
  NotDeleted();
  {
    std::lock_guard<std::mutex> lock(mutex);
    release = true;
  }
  cv.notify_one();
  backend.join();
  watching.store(false, std::memory_order_release);
  for (auto& w : watched)
    Check(w.deletion_thread.load() == 2,
          "actual old payload/posting and staged buffer final deletion is "
          "backend");
  Payload(value, Obs(1, 44));
  Payload(independent_new.at(0), Obs(2, 50));
}
void CancelRetainsPublishedOwners() {
  ResetWatches();
  Fixture f;
  std::vector<Observation> payload{Obs(777, 70)};
  watched[0].address = payload.data();
  f.observations.PutFrame(Raw(10, std::move(payload), true, 3, 2));
  watched[1].address = MapWriteTestPeer::Posting(f.observations, 777);
  watching.store(true, std::memory_order_release);
  const auto state = MapWriteTestPeer::State(f.geometry, f.observations);
  {
    LocalMapWriteBatch b;
    b.sequence = 4;
    b.observation_frames = {Raw(10, {}, true, 4, 3)};
    PreparedMapWrite cancel(f.geometry, f.observations, std::move(b));
    cancel.Validate();
  }
  NotDeleted();
  Check(MapWriteTestPeer::State(f.geometry, f.observations) == state,
        "cancel keeps published exact owners and postings");
  Payload(
      ObservationReadView(f.oroot, &f.observations).RawObservations(10).at(0),
      Obs(777, 70));
  watching.store(false, std::memory_order_release);
}
}  // namespace
int main() {
  try {
    BackendHandoff();
    CancelRetainsPublishedOwners();
    std::cout << "controlled backend exact-buffer handoff passed\n";
  } catch (const std::exception& e) {
    watching.store(false);
    std::cerr << e.what() << '\n';
    return 1;
  }
}
