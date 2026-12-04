#include <atomic>
#include <future>

#include "extras/vslam_keyframe_localization/euroc_pipeline_finish.h"
#include "extras/vslam_keyframe_localization/local_ba_controller.h"
#include "extras/vslam_keyframe_localization/runtime_data.h"
#include "keyframe_backend_load_fixture.h"

namespace {
using namespace keyframe;
using backend_load_test::Fixture;
using backend_load_test::ReleaseGate;
using keyframe_test::Check;
struct Cancellation final : std::runtime_error {
  Cancellation() : std::runtime_error("distinct drain cancellation") {}
};
struct Scene {
  Fixture data;
  LocalMappingBackend backend{data.camera, StereoConfig{}, data.session,
                              data.factory};
  Scene() { backend.Import(data.frames, data.points, data.keys); }
  void AppendKeyframe() {
    KeyframeProposal proposal;
    proposal.frame = data.frames.back();
    proposal.frame.id = 3;
    proposal.frame.timestamp = 103;
    proposal.source = backend.CurrentToken();
    proposal.demand.requested = true;
    const auto admission = backend.Admit(std::move(proposal));
    Check(admission.ticket.has_value(), "cancel fixture admission failed");
    backend.Process(*admission.ticket);
  }
};
// Use the actual production adapter so omitting its hook forwarding fails the
// same regression as omitting the scheduler's post-wait checkpoint.
void FinishPipeline(Scene& scene, LocalBaController& local_ba,
                    const std::filesystem::path& output,
                    const std::function<void()>& checkpoint) {
  const auto input = output / "input";
  keyframe_test::Fixture(input);
  EurocReader reader(input);
  StereoConfig config;
  PipelineHooks hooks;
  hooks.cancel_checkpoint = checkpoint;
  StereoOptimizer optimizer(scene.data.camera, scene.data.factory);
  Relocalizer relocalizer;
  FrontendTelemetry telemetry(output, false);
  const TemporalCycleStatistics cycles;
  const AsyncLoopSession::EventHandler handler;
  FinishEurocPipeline({input,
                       output,
                       config,
                       hooks,
                       reader,
                       optimizer,
                       scene.backend,
                       relocalizer,
                       &local_ba,
                       KeyframeLifecycleStatistics{},
                       nullptr,
                       nullptr,
                       telemetry,
                       std::chrono::steady_clock::now(),
                       0,
                       4,
                       0,
                       cycles,
                       handler,
                       scene.data.factory->geometry(),
                       scene.data.session,
                       scene.data.factory->noise(),
                       nullptr});
}
void CancelDuringDrain(const std::filesystem::path& output, bool production) {
  Scene scene;
  BundleWorker worker(scene.data.camera, 2, 3, scene.data.factory);
  ReleaseGate release{*scene.data.gate};
  LocalBaScheduler scheduler(output, true);
  scene.data.gate->Arm(false, std::this_thread::get_id());
  scheduler.Request(scene.backend);
  Check(scheduler.Service(scene.backend, worker, 2).submission.submitted,
        "cancel fixture initial submit failed");
  scene.data.gate->WaitEntered();
  scene.AppendKeyframe();
  scheduler.Request(scene.backend);
  const auto token = scene.backend.CurrentToken();
  const auto pose = scene.backend.Read().frames[2].pose;
  const auto point = scene.backend.Read().points[0].position;
  const auto original = std::make_exception_ptr(Cancellation{});
  std::promise<void> initial_checkpoint;
  auto signal = initial_checkpoint.get_future();
  std::atomic<bool> cancelled{false};
  auto releaser = std::async(std::launch::async, [&] {
    const bool entered =
        signal.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
    cancelled = true;
    // Release even if the production adapter forgot to forward the hook.
    scene.data.gate->Release();
    return entered;
  });
  int checkpoints = 0;
  const auto checkpoint = [&] {
    if (++checkpoints == 1) {
      Check(worker.Load().running == 1,
            "entry checkpoint did not precede gated drain");
      initial_checkpoint.set_value();
      return;
    }
    Check(worker.Load().running == 0 && worker.Load().result_ready == 1,
          "post-wait checkpoint did not precede feedback and submission");
    Check(cancelled, "cancellation was not delivered during old solve");
    std::rethrow_exception(original);
  };
  std::exception_ptr caught;
  try {
    if (production) {
      LocalBaController local_ba(&worker, &scheduler);
      FinishPipeline(scene, local_ba, output, checkpoint);
    } else
      scheduler.Finish(scene.backend, worker, checkpoint);
  } catch (...) {
    caught = std::current_exception();
  }
  scene.data.gate->Release();
  const bool entered = releaser.get();
  Check(entered && checkpoints == 2 && caught == original,
        "drain cancellation hook missing or original exception replaced");
  const auto n = scheduler.Statistics();
  Check(!scheduler.pending() && n.requested == 2 && n.submitted == 1 &&
            n.cancelled == 1 && n.superseded == 0 && n.skipped == 0,
        "cancelled drain launched work or lost the unique pending terminal");
  Check(
      worker.Load().result_ready == 1 && !worker.Load().stopping &&
          scene.backend.TakeFeedbackEvents().empty() &&
          scene.backend.CurrentToken().revision == token.revision &&
          scene.backend.CurrentToken().geometry_generation ==
              token.geometry_generation &&
          scene.backend.Read().frames[2].pose.translation == pose.translation &&
          scene.backend.Read().frames[2].pose.rotation == pose.rotation &&
          scene.backend.Read().points[0].position == point,
      "aborted finish applied old feedback or launched a second solve");
  scheduler.Flush();
  std::ifstream log(output / "local_ba_schedule.csv");
  std::string line;
  int submitted = 0, cancelled_rows = 0;
  while (std::getline(log, line)) {
    submitted += line.find(",submitted,") != std::string::npos;
    cancelled_rows += line.find(",cancelled,") != std::string::npos;
  }
  Check(submitted == 1 && cancelled_rows == 1,
        "cancelled drain log duplicated or lost terminal events");
  // Destruction joins the private solve without applying it to the owner.
}
void CancelAtEntry(const std::filesystem::path& output) {
  Scene scene;
  BundleWorker worker(scene.data.camera, 2, 3, scene.data.factory);
  LocalBaScheduler scheduler(output, true);
  scheduler.Request(scene.backend);
  const auto original = std::make_exception_ptr(Cancellation{});
  std::exception_ptr caught;
  int checkpoints = 0;
  try {
    scheduler.Finish(scene.backend, worker, [&] {
      ++checkpoints;
      std::rethrow_exception(original);
    });
  } catch (...) {
    caught = std::current_exception();
  }
  const auto n = scheduler.Statistics();
  Check(caught == original && checkpoints == 1 && !scheduler.pending() &&
            n.requested == 1 && n.cancelled == 1 && n.submitted == 0 &&
            worker.Load().submission_available &&
            !worker.Load().last_completed &&
            scene.backend.TakeFeedbackEvents().empty(),
        "already-cancelled finish created work or replaced cancellation");
  scheduler.Flush();
  bool closed = false;
  try {
    scene.AppendKeyframe();
    scheduler.Request(scene.backend);
  } catch (const std::logic_error&) {
    closed = true;
  }
  Check(closed && !scheduler.pending() && scheduler.Statistics().cancelled == 1,
        "cancelled finish reopened scheduler or duplicated cancellation");
}
}  // namespace
void LocalBaCancellationTests(const std::filesystem::path& output) {
  CancelDuringDrain(output / "scheduler", false);
  CancelDuringDrain(output / "pipeline", true);
  CancelAtEntry(output / "entry");
}
