#include <chrono>
#include <cmath>
#include <condition_variable>
#include <future>
#include <iostream>
#include <mutex>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/bundle_worker.h"
#include "extras/vslam_keyframe_localization/stereo_factor_factory.h"
#include "keyframe_backend_load_fixture.h"

using namespace keyframe;
namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
void Check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

using backend_load_test::Fixture;
using backend_load_test::GatedCamera;
using backend_load_test::ReleaseGate;
void Stage(const BundleLoadSnapshot& s, size_t queued, size_t running,
           size_t ready, bool available) {
  Check(s.queued == queued && s.running == running && s.result_ready == ready &&
            s.submission_available == available,
        "load reports wrong job stage or submission availability");
  Check(s.queued + s.running + s.result_ready <= 1,
        "single job counted in multiple stages");
  if (queued + running + ready)
    Check(s.oldest_job_age_ms && std::isfinite(*s.oldest_job_age_ms) &&
              *s.oldest_job_age_ms >= 0,
          "live job age absent or invalid");
  else
    Check(!s.oldest_job_age_ms, "idle worker invented job age");
}
void Completion(const BundleLoadSnapshot& s, bool usable) {
  Check(s.last_completed && s.last_completed->usable == usable &&
            std::isfinite(s.last_completed->solve_ms) &&
            s.last_completed->solve_ms >= 0,
        "latest completion absent, unusable, or invalid duration");
  const auto& work = s.last_completed->selection;
  Check(
      work.active_frames == 2 && work.fixed_frames == 1 &&
          work.ordinary_frames == 0 && work.points == 40 &&
          work.observations == 120 && work.scanned_frames == 3 &&
          work.scanned_observations == 120 && work.iterations == 3 &&
          !work.skipped,
      "completion does not describe actual selected workload/iteration limit");
}
BundleLoadSnapshot ObserveBlocked(BundleWorker& worker, GatedCamera& gate) {
  auto observation =
      std::async(std::launch::async, [&] { return worker.Load(); });
  const bool returned = observation.wait_for(5s) == std::future_status::ready;
  if (!returned) gate.Release();
  auto snapshot = observation.get();
  Check(returned, "Load waited for solve completion");
  return snapshot;
}
void Lifecycle() {
  Fixture f;
  BundleWorker worker(f.camera, 2, 3, f.factory);
  ReleaseGate release{*f.gate};
  auto idle = worker.Load();
  Stage(idle, 0, 0, 0, true);
  Check(!idle.stopping && !idle.last_completed,
        "new worker fabricated completion/stopping state");
  auto small = f.frames;
  for (auto& frame : small) frame.observations.resize(20);
  const auto skipped = worker.Submit(small, f.points, f.keys);
  Check(!skipped.submitted && !skipped.load_at_submit,
        "skipped submit fabricated enqueue snapshot");
  f.gate->Arm();
  const auto before = Clock::now();
  auto submitted = worker.Submit(f.frames, f.points, f.keys);
  Check(submitted.submitted && submitted.load_at_submit,
        "successful Submit missing enqueue load");
  const auto queued = *submitted.load_at_submit;
  Stage(queued, 1, 0, 0, false);
  Check(queued.sampled_at >= before && queued.sampled_at <= Clock::now(),
        "enqueue sample timestamp outside submit");
  f.gate->WaitEntered();
  const auto position = f.points[0].position;
  const auto pose = f.frames[2].pose.translation;
  auto running = ObserveBlocked(worker, *f.gate);
  Stage(running, 0, 1, 0, false);
  auto again = ObserveBlocked(worker, *f.gate);
  Stage(again, 0, 1, 0, false);
  Check(again.sampled_at >= running.sampled_at &&
            *again.oldest_job_age_ms >= *running.oldest_job_age_ms &&
            *running.oldest_job_age_ms >= *queued.oldest_job_age_ms &&
            !again.last_completed && f.points[0].position == position &&
            f.frames[2].pose.translation == pose,
        "read changed map/history or job age went backwards");
  auto busy = worker.Submit(f.frames, f.points, f.keys);
  Check(busy.busy && !busy.submitted && !busy.load_at_submit,
        "busy submit changed work or fabricated enqueue sample");
  f.gate->Release();
  worker.WaitUntilIdle();
  auto ready = worker.Load();
  Stage(ready, 0, 0, 1, false);
  Completion(ready, true);
  Check(*ready.oldest_job_age_ms >= *again.oldest_job_age_ms &&
            f.points[0].position == position &&
            f.frames[2].pose.translation == pose,
        "completion lost age or wrote live map");
  Stage(worker.Load(), 0, 0, 1, false);
  Check(worker.Apply(f.frames, f.points).applied_previous,
        "observations consumed completed result");
  Stage(worker.Load(), 0, 0, 0, true);
  Completion(worker.Load(), true);

  // Same worker's later real dependency error must replace successful history.
  f.gate->Arm(true);
  auto second = worker.Submit(f.frames, f.points, f.keys);
  Check(second.submitted && second.load_at_submit, "second submit failed");
  f.gate->WaitEntered();
  Completion(ObserveBlocked(worker, *f.gate), true);
  f.gate->Release();
  worker.WaitUntilIdle();
  Stage(worker.Load(), 0, 0, 1, false);
  Completion(worker.Load(), false);
  bool threw = false;
  try {
    worker.Apply(f.frames, f.points);
  } catch (const std::runtime_error& e) {
    threw = std::string(e.what()) == "load test camera failure";
  }
  Check(threw, "error result was consumed or lost actual camera exception");
  Stage(worker.Load(), 0, 0, 0, true);
  Completion(worker.Load(), false);
  worker.Finish(f.frames, f.points);
  const auto stopped = worker.Load();
  Stage(stopped, 0, 0, 0, false);
  Check(stopped.stopping, "Finish did not expose stopping state");
  Check(!worker.Submit(f.frames, f.points, f.keys).load_at_submit,
        "stopped submit fabricated queued load");
}
void TaggedAndStop() {
  Fixture f;
  BundleWorker worker(f.camera, 2, 3, f.factory);
  ReleaseGate release{*f.gate};
  f.gate->Arm();
  const MapFeedbackTag tag{};
  auto submitted = worker.SubmitTagged(f.frames, f.points, f.keys, tag);
  Check(submitted.submitted && submitted.load_at_submit,
        "SubmitTagged missing enqueue load");
  Stage(*submitted.load_at_submit, 1, 0, 0, false);
  f.gate->WaitEntered();
  Stage(ObserveBlocked(worker, *f.gate), 0, 1, 0, false);
  f.gate->Release();
  worker.WaitUntilIdle();
  Stage(worker.Load(), 0, 0, 1, false);
  auto busy = worker.SubmitTagged(f.frames, f.points, f.keys, tag);
  Check(busy.busy && !busy.submitted && !busy.load_at_submit,
        "completed unapplied tagged result did not block submission");
  Check(!worker.Apply(f.frames, f.points).applied_previous,
        "legacy Apply bypassed tagged guard");
  auto legacy = worker.Submit(f.frames, f.points, f.keys);
  Check(legacy.busy && !legacy.load_at_submit,
        "legacy Submit bypassed tagged guard");
  worker.Finish(f.frames, f.points);
  Stage(worker.Load(), 0, 0, 1, false);
  Check(worker.Load().stopping, "legacy Finish did not retain stopped result");
  auto rejected = worker.ApplyTagged(
      f.frames, f.points,
      [](const MapFeedbackTag&, std::string*) { return false; });
  Check(rejected.stale_rejected == 1, "tagged rejection missing");
  Stage(worker.Load(), 0, 0, 0, false);
  Completion(worker.Load(), true);
}
void FinishRunning() {
  Fixture f;
  BundleWorker worker(f.camera, 2, 3, f.factory);
  ReleaseGate release{*f.gate};
  f.gate->Arm();
  Check(worker.Submit(f.frames, f.points, f.keys).submitted, "finish submit");
  f.gate->WaitEntered();
  auto finish = std::async(std::launch::async,
                           [&] { return worker.Finish(f.frames, f.points); });
  const auto deadline = Clock::now() + 5s;
  while (!worker.Load().stopping && Clock::now() < deadline)
    std::this_thread::yield();
  const auto stopping = worker.Load();
  f.gate->Release();
  const auto result = finish.get();
  Check(stopping.stopping, "Finish never entered stop while running");
  Stage(stopping, 0, 1, 0, false);
  Check(result.applied_previous, "Finish stranded running result");
  Stage(worker.Load(), 0, 0, 0, false);
  Completion(worker.Load(), true);
}
}  // namespace
int main() {
  try {
    Lifecycle();
    TaggedAndStop();
    FinishRunning();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
