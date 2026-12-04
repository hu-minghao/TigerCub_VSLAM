#include <cmath>
#include <fstream>
#include <future>
#include <iostream>
#include <sstream>
#include <thread>

#include "extras/vslam_keyframe_localization/local_ba_scheduler.h"
#include "extras/vslam_keyframe_localization/local_mapping_backend.h"
#include "keyframe_backend_load_fixture.h"

void LocalBaCancellationTests(const std::filesystem::path& output);

namespace {
using namespace keyframe;
using backend_load_test::Fixture;
using backend_load_test::ReleaseGate;
using keyframe_test::Check;
struct Scene {
  Fixture data;
  LocalMappingBackend backend{data.camera, StereoConfig{}, data.session,
                              data.factory};
  Scene() { backend.Import(data.frames, data.points, data.keys); }
};
void Append(Scene& s, bool keyframe) {
  auto frame = s.data.frames.back();
  frame.id = s.backend.CurrentToken().reference_frame + 1;
  frame.timestamp = 100 + frame.id;
  if (!keyframe) {
    s.backend.CommitOrdinary(frame, s.backend.CurrentToken());
    return;
  }
  KeyframeProposal proposal;
  proposal.frame = frame;
  proposal.source = s.backend.CurrentToken();
  proposal.demand.requested = true;
  const auto admission = s.backend.Admit(std::move(proposal));
  Check(admission.ticket.has_value(), "keyframe fixture admission failed");
  s.backend.Process(*admission.ticket);
}
void Conserved(const LocalBaScheduler& scheduler) {
  const auto n = scheduler.Statistics();
  Check(!scheduler.pending() &&
            n.requested == n.submitted + n.superseded + n.skipped + n.cancelled,
        "scheduler lost or duplicated a terminal event");
}
std::vector<std::vector<std::string>> Rows(const std::filesystem::path& dir) {
  std::ifstream input(dir / "local_ba_schedule.csv");
  Check(input.good(), "schedule log missing");
  std::vector<std::vector<std::string>> rows;
  std::string line;
  while (std::getline(input, line)) {
    std::vector<std::string> row;
    std::istringstream stream(line + ',');
    std::string cell;
    while (std::getline(stream, cell, ',')) row.push_back(cell);
    Check(row.size() == 11, "schedule CSV changed its column contract");
    rows.push_back(std::move(row));
  }
  Check(!rows.empty(), "schedule log header missing");
  Check(rows[0] == std::vector<std::string>(
                       {"request", "trigger_frame", "trigger_timestamp",
                        "service_frame", "event", "reason", "wait_ms",
                        "request_revision", "request_geometry_generation",
                        "submit_revision", "submit_geometry_generation"}),
        "schedule log header mismatch");
  for (size_t i = 1; i < rows.size(); ++i) {
    const double wait = std::stod(rows[i][6]);
    Check(std::isfinite(wait) && wait >= 0, "invalid request wait duration");
    Check(rows[i][4] == "submitted"
              ? !rows[i][9].empty() && !rows[i][10].empty()
              : rows[i][9].empty() && rows[i][10].empty(),
          "submission versions leaked into another event");
  }
  return rows;
}
void BusyCoalescing(const std::filesystem::path& output) {
  Scene s;
  BundleWorker worker(s.data.camera, 2, 3, s.data.factory);
  ReleaseGate release{*s.data.gate};
  LocalBaScheduler scheduler(output, true);
  s.data.gate->Arm(false, std::this_thread::get_id());
  scheduler.Request(s.backend);
  Check(scheduler.Service(s.backend, worker, 2).submission.submitted,
        "initial scheduler submission failed");
  s.data.gate->WaitEntered();
  scheduler.Request(s.backend);
  Check(scheduler.Statistics().requested == 1 && !scheduler.pending(),
        "same keyframe generated a second request after submission");
  Append(s, true);
  scheduler.Request(s.backend);
  auto busy = scheduler.Service(s.backend, worker, 3);
  Check(scheduler.pending() && !busy.attempted &&
            !busy.submission.selection.scanned_frames,
        "busy service built a window or lost pending intent");
  scheduler.Service(s.backend, worker, 3);
  Check(scheduler.Statistics().deferred == 1,
        "busy request emitted repeated deferred events");
  Append(s, true);
  scheduler.Request(s.backend);
  Check(scheduler.Statistics().superseded == 1 && scheduler.pending(),
        "single pending slot did not coalesce");
  Append(s, false);
  const auto frame_count = s.backend.Read().frames.size();
  const auto point_count = s.backend.Read().points.size();
  s.data.gate->Release();
  worker.WaitUntilIdle();
  Check(worker.Load().result_ready == 1, "fixture did not create ready result");
  auto service = scheduler.Service(s.backend, worker, 5);
  Check(service.feedback.applied_previous && service.attempted &&
            service.submission.submitted && !scheduler.pending(),
        "ready result starved pending request on ordinary frame");
  const auto submitted_token = s.backend.CurrentToken();
  scheduler.Request(s.backend);
  Check(scheduler.Statistics().requested == 3 && !scheduler.pending(),
        "geometry feedback relaxed duplicate keyframe identity guard");
  auto finished = scheduler.Finish(s.backend, worker);
  Check(finished.service.feedback.applied_previous &&
            !finished.finished.applied_previous &&
            !finished.service.attempted && !scheduler.pending() &&
            worker.Load().stopping,
        "finish stranded last submitted result");
  auto feedback = s.backend.TakeFeedbackEvents();
  Check(feedback.size() == 2 && feedback[1].applied &&
            feedback[1].tag.reference_frame == 5 &&
            feedback[1].tag.source.revision == submitted_token.revision &&
            feedback[1].tag.source.geometry_generation ==
                submitted_token.geometry_generation,
        "delayed submit reused request token or broke feedback guard");
  Check(s.backend.Read().frames.size() == frame_count &&
            s.backend.Read().points.size() == point_count &&
            s.backend.Read().keyframes.size() == 5,
        "scheduler altered formal map counts");
  Conserved(scheduler);
  const auto n = scheduler.Statistics();
  Check(n.requested == 3 && n.submitted == 2 && n.superseded == 1 &&
            std::isfinite(n.drain_ms) && n.drain_ms >= 0,
        "scheduler counters or drain duration wrong");
  scheduler.Flush();
  const auto rows = Rows(output);
  Check(rows.size() == 8 && rows.back()[3] == "5" &&
            rows.back()[9] == std::to_string(submitted_token.revision),
        "CSV lifecycle is incomplete or actual submit revision is wrong");
}
void FreshGeometry(const std::filesystem::path& output) {
  Scene s;
  BundleWorker worker(s.data.camera, 2, 3, s.data.factory);
  LocalBaScheduler scheduler(output, false);
  scheduler.Request(s.backend);
  const auto request = s.backend.CurrentToken();
  s.backend.ApplyLegacyUpdate("scheduler geometry fixture", [](auto map) {
    map.points[0].position.x() += .01;
    return true;
  });
  Append(s, false);
  auto current = s.backend.CurrentToken();
  Check(current.revision > request.revision &&
            current.geometry_generation > request.geometry_generation,
        "geometry fixture did not advance context");
  Check(scheduler.Service(s.backend, worker, 3).submission.submitted,
        "geometry advancement cancelled current-map intent");
  scheduler.Finish(s.backend, worker);
  const auto events = s.backend.TakeFeedbackEvents();
  Check(events.size() == 1 && events[0].applied &&
            events[0].tag.source.revision == current.revision &&
            events[0].tag.source.geometry_generation ==
                current.geometry_generation,
        "fresh window was tagged with stale request context");
  Conserved(scheduler);
  Check(!std::filesystem::exists(output / "local_ba_schedule.csv"),
        "profiling off created schedule log");
}
void ReadyWithoutPending(const std::filesystem::path& output) {
  Scene s;
  BundleWorker worker(s.data.camera, 2, 3, s.data.factory);
  LocalBaScheduler scheduler(output, false);
  scheduler.Request(s.backend);
  Check(scheduler.Service(s.backend, worker, 2).submission.submitted,
        "ready-only fixture submission failed");
  worker.WaitUntilIdle();
  const auto result = scheduler.Service(s.backend, worker, 2);
  Check(result.feedback.applied_previous && !result.attempted &&
            worker.Load().submission_available,
        "service with no pending intent stranded ready feedback");
  scheduler.Finish(s.backend, worker);
  Conserved(scheduler);
  Fixture data;
  LocalMappingBackend empty(data.camera, StereoConfig{}, data.session,
                            data.factory);
  BundleWorker empty_worker(data.camera, 2, 0, data.factory);
  LocalBaScheduler empty_scheduler(output, false);
  Check(!empty_scheduler.Finish(empty, empty_worker).service.attempted &&
            empty_worker.Load().stopping,
        "empty-map finish attempted a window or failed to stop");
  Conserved(empty_scheduler);
}
void InvalidAndUnusable(const std::filesystem::path& output) {
  for (bool foreign : {false, true}) {
    Scene s;
    Fixture other;
    LocalMappingBackend replacement(s.data.camera, StereoConfig{},
                                    foreign ? other.session : s.data.session,
                                    foreign ? other.factory : s.data.factory);
    const auto& imported = foreign ? other : s.data;
    replacement.Import({imported.frames[0]}, imported.points, {0});
    BundleWorker worker(s.data.camera, 2, 3, s.data.factory);
    LocalBaScheduler scheduler(output, false);
    scheduler.Request(s.backend);
    auto result = scheduler.Service(replacement, worker, 0);
    Check(!result.attempted && !result.submission.submitted &&
              scheduler.Statistics().cancelled == 1,
          "missing or foreign request built a window");
    Conserved(scheduler);
  }
  Fixture data;
  for (auto& frame : data.frames) frame.observations.resize(20);
  LocalMappingBackend backend(data.camera, StereoConfig{}, data.session,
                              data.factory);
  backend.Import(data.frames, data.points, data.keys);
  BundleWorker worker(data.camera, 2, 3, data.factory);
  LocalBaScheduler scheduler(output, false);
  scheduler.Request(backend);
  const auto result = scheduler.Service(backend, worker, 2);
  Check(result.attempted && !result.submission.submitted &&
            scheduler.Statistics().skipped == 1,
        "unusable window did not terminate intent");
  scheduler.Request(backend);
  Check(!scheduler.Service(backend, worker, 2).attempted &&
            scheduler.Statistics().requested == 1,
        "unusable duplicate retried without a new keyframe");
  Conserved(scheduler);
}
void FinishRunning(const std::filesystem::path& output) {
  Scene s;
  BundleWorker worker(s.data.camera, 2, 3, s.data.factory);
  ReleaseGate release{*s.data.gate};
  LocalBaScheduler scheduler(output, true);
  s.data.gate->Arm(false, std::this_thread::get_id());
  scheduler.Request(s.backend);
  scheduler.Service(s.backend, worker, 2);
  s.data.gate->WaitEntered();
  Append(s, true);
  scheduler.Request(s.backend);
  std::promise<void> entering_finish;
  auto signal = entering_finish.get_future();
  auto releaser = std::async(std::launch::async, [&] {
    signal.wait();
    s.data.gate->Release();
  });
  entering_finish.set_value();
  auto result = scheduler.Finish(s.backend, worker);
  releaser.get();
  Check(result.service.feedback.applied_previous &&
            result.service.submission.submitted &&
            result.finished.applied_previous && worker.Load().stopping,
        "finish stopped worker before rebuilding final current window");
  const auto events = s.backend.TakeFeedbackEvents();
  Check(events.size() == 2 && events[0].applied && events[1].applied &&
            events[1].tag.source.revision > events[0].tag.source.revision,
        "finish did not consume old result before final window tag");
  bool closed = false;
  try {
    Append(s, true);
    scheduler.Request(s.backend);
  } catch (const std::logic_error&) {
    closed = true;
  }
  Check(closed, "finished scheduler accepted new request");
  Conserved(scheduler);
}
void OwnerAndStop(const std::filesystem::path& output) {
  Scene s;
  BundleWorker worker(s.data.camera, 2, 0, s.data.factory);
  LocalBaScheduler scheduler(output, false);
  scheduler.Request(s.backend);
  auto cross_thread = std::async(std::launch::async, [&] {
    int rejected = 0;
    const auto attempt = [&](auto operation) {
      try {
        operation();
      } catch (const std::logic_error&) {
        ++rejected;
      }
    };
    attempt([&] { scheduler.Request(s.backend); });
    attempt([&] { scheduler.Service(s.backend, worker, 2); });
    attempt([&] { scheduler.Finish(s.backend, worker); });
    attempt([&] { scheduler.CancelPending("thread test"); });
    attempt([&] { scheduler.pending(); });
    attempt([&] { scheduler.Statistics(); });
    attempt([&] { scheduler.Flush(); });
    return rejected;
  });
  Check(cross_thread.get() == 7 && scheduler.pending(),
        "off-thread operation mutated scheduler");
  s.backend.ApplyBundleFeedback(worker, true);
  Check(!scheduler.Service(s.backend, worker, 2).attempted &&
            scheduler.Statistics().cancelled == 1,
        "stopped worker kept pending request alive");
  Conserved(scheduler);
  LocalBaScheduler wrong_frame(output, false);
  wrong_frame.Request(s.backend);
  bool rejected = false;
  try {
    wrong_frame.Service(s.backend, worker, 1);
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  Check(rejected && !wrong_frame.pending(),
        "service accepted noncurrent frame or leaked intent on exception");
  Conserved(wrong_frame);
}
void CleanupAndLogs(const std::filesystem::path& output) {
  Scene s;
  const auto lazy = output / "lazy";
  {
    LocalBaScheduler scheduler(lazy, true);
    scheduler.Flush();
    Check(!std::filesystem::exists(lazy), "log was not lazy");
  }
  const auto destruction = output / "destruction";
  {
    LocalBaScheduler scheduler(destruction, true);
    scheduler.Request(s.backend);
  }
  auto rows = Rows(destruction);
  Check(rows.size() == 3 && rows.back()[4] == "cancelled",
        "destructor did not cancel its remaining intent");
  const auto explicit_cancel = output / "explicit";
  {
    LocalBaScheduler scheduler(explicit_cancel, true);
    scheduler.Request(s.backend);
    scheduler.CancelPending("arbitrary,exception\ntext");
    scheduler.CancelPending("again");
    Check(scheduler.Statistics().cancelled == 1,
          "explicit cancel duplicated terminal event");
    Conserved(scheduler);
  }
  Rows(explicit_cancel);
  const auto broken = output / "broken";
  std::filesystem::create_directories(broken);
  std::filesystem::create_symlink("/dev/full",
                                  broken / "local_ba_schedule.csv");
  LocalBaScheduler scheduler(broken, true);
  BundleWorker worker(s.data.camera, 2, 0, s.data.factory);
  bool failed = false;
  try {
    scheduler.Request(s.backend);
    scheduler.Flush();
  } catch (const std::runtime_error&) {
    failed = true;
  }
  Check(failed && !scheduler.pending() && scheduler.Statistics().cancelled == 1,
        "checked log failure did not cancel intent");
  Check(!scheduler.Service(s.backend, worker, 2).submission.submitted,
        "log failure submitted extra work");
  Conserved(scheduler);
  // Cleanup preserves an active exception and emits cancellation.
  const auto unwind = output / "unwind";
  bool original = false;
  try {
    LocalBaScheduler cleanup(unwind, true);
    cleanup.Request(s.backend);
    throw std::runtime_error("original failure");
  } catch (const std::runtime_error& e) {
    original = std::string(e.what()) == "original failure";
  }
  Check(original && Rows(unwind).back()[4] == "cancelled",
        "destructor replaced original exception or missed cancellation");
  const auto failed_unwind = output / "failed_unwind";
  std::filesystem::create_directories(failed_unwind);
  std::filesystem::create_symlink("/dev/full",
                                  failed_unwind / "local_ba_schedule.csv");
  original = false;
  try {
    LocalBaScheduler cleanup(failed_unwind, true);
    cleanup.Request(s.backend);
    // The buffered request/cancellation encounters /dev/full on final flush.
    throw std::runtime_error("original failure with failed log");
  } catch (const std::runtime_error& e) {
    original = std::string(e.what()) == "original failure with failed log";
  }
  Check(original, "failed log cleanup replaced the original exception");
}
}  // namespace
int main(int argc, char** argv) {
  try {
    Check(argc == 2, "scheduler test output argument missing");
    const std::filesystem::path output(argv[1]);
    std::filesystem::remove_all(output);
    BusyCoalescing(output / "busy");
    FreshGeometry(output / "off");
    ReadyWithoutPending(output / "ready_only");
    InvalidAndUnusable(output / "invalid");
    FinishRunning(output / "finish");
    LocalBaCancellationTests(output / "cancel");
    OwnerAndStop(output / "owner");
    CleanupAndLogs(output / "logs");
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
