#include <cmath>
#include <future>
#include <iostream>
#include <map>
#include <sstream>

#include "extras/vslam_keyframe_localization/euroc_pipeline_updates.h"
#include "extras/vslam_keyframe_localization/local_ba_controller.h"
#include "keyframe_backend_load_fixture.h"

namespace {
using namespace keyframe;
using backend_load_test::Check;
using Clock = std::chrono::steady_clock;
void SameToken(const LocalMapToken& a, const LocalMapToken& b) {
  Check(a.session == b.session && a.revision == b.revision &&
            a.geometry_generation == b.geometry_generation &&
            a.reference_frame == b.reference_frame &&
            a.reference_timestamp == b.reference_timestamp &&
            a.calibration_version == b.calibration_version &&
            a.noise_version == b.noise_version,
        "load refresh/query changed map token");
}
template <typename F>
void Invalid(F&& f) {
  bool rejected = false;
  try {
    f();
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  Check(rejected, "invalid feedback accepted");
}
void Owner(const std::filesystem::path& root) {
  backend_load_test::Fixture f;
  keyframe_test::Fixture(root / "input");
  EurocReader reader(root / "input");
  StereoConfig config;
  config.image_mode = StereoImageMode::kRawModel;
  PipelineHooks hooks;
  LocalMappingBackend owner(f.camera, config, f.session, f.factory);
  owner.Import(f.frames, f.points, f.keys);
  FrameTracker tracker(f.camera, config, nullptr,
                       f.factory->geometry()->workingModel(), f.factory);
  JointStereoOptimizer joint(f.camera, f.factory);
  FrontendTelemetry telemetry(root / "output", true);
  OnlineOdometryBridge bridge;
  uint64_t epoch = 0;
  BundleWorker worker(f.camera, 2, 3, f.factory);
  LocalBaController local_ba(&worker, nullptr);
  backend_load_test::ReleaseGate release{*f.gate};
  EurocPipelineUpdates c{config, hooks,     reader, tracker,
                         owner,  telemetry, joint,  &local_ba};
  const auto token = owner.CurrentToken();
  Check(!owner.Resources().optimization, "owner invented unrefreshed sample");
  f.gate->Arm();
  auto submit = worker.SubmitTagged(f.frames, f.points, f.keys, {});
  Check(submit.submitted && submit.load_at_submit &&
            submit.load_at_submit->queued == 1,
        "real enqueue sample missing");
  // Enqueue-time snapshot is the deterministic queued observation; querying a
  // running scheduler cannot promise that it has not dequeued by query time.
  owner.UpdateOptimizationLoad({BackendOptimizationMode::kBackground, 2,
                                Clock::now(), submit.load_at_submit});
  Check(owner.Resources().optimization_busy &&
            owner.Resources().optimization->worker->queued == 1,
        "queued feedback lost");
  f.gate->WaitEntered();
  const auto before = Clock::now();
  RefreshBackendLoad(c, 3, "after_boundary");
  auto resources = owner.Resources();
  Check(resources.mapping_available && resources.pending == 0 &&
            resources.optimization_busy && resources.optimization &&
            resources.optimization->frame == 3 &&
            resources.optimization->refreshed_at >= before &&
            resources.optimization->worker->running == 1 &&
            resources.optimization->worker->queued == 0,
        "production refresh did not sample running worker");
  auto cached = owner.Resources();
  Check(cached.optimization->refreshed_at ==
                resources.optimization->refreshed_at &&
            cached.optimization->worker->sampled_at ==
                resources.optimization->worker->sampled_at,
        "Resources resampled instead of returning cached value");
  SameToken(token, owner.CurrentToken());
  KeyframeProposal proposal;
  proposal.source = token;
  proposal.frame.id = 3;
  proposal.frame.timestamp = 103;
  proposal.demand.requested = true;
  const auto admission = owner.Admit(proposal);
  Check(admission.ticket.has_value(), "busy BA changed keyframe admission");
  Check(owner.Resources().pending == 1 && !owner.Resources().mapping_available,
        "BA load replaced mapping slot state");
  owner.Cancel(*admission.ticket, "load test");
  const auto feedback = *resources.optimization;
  auto thread = std::async(std::launch::async, [&] {
    try {
      owner.UpdateOptimizationLoad(feedback);
    } catch (const std::logic_error&) {
      return true;
    }
    return false;
  });
  Check(thread.get(), "off-thread feedback update accepted");
  Invalid([&] {
    auto x = feedback;
    x.frame = -1;
    owner.UpdateOptimizationLoad(x);
  });
  Invalid([&] {
    auto x = feedback;
    x.worker.reset();
    owner.UpdateOptimizationLoad(x);
  });
  for (auto mode : {BackendOptimizationMode::kDisabled,
                    BackendOptimizationMode::kSynchronous})
    Invalid([&] {
      auto x = feedback;
      x.mode = mode;
      owner.UpdateOptimizationLoad(x);
    });
  Invalid([&] {
    auto x = feedback;
    x.mode = static_cast<BackendOptimizationMode>(99);
    owner.UpdateOptimizationLoad(x);
  });
  Check(owner.Resources().optimization->refreshed_at == feedback.refreshed_at,
        "invalid feedback replaced cached value");
  f.gate->Release();
  worker.WaitUntilIdle();
  RefreshBackendLoad(c, 3, "before_admission");
  Check(owner.Resources().optimization_busy &&
            owner.Resources().optimization->worker->result_ready == 1,
        "production refresh consumed or hid completed result");
  SameToken(token, owner.CurrentToken());
  worker.ApplyTagged(f.frames, f.points,
                     [](const auto&, auto*) { return false; });
  RefreshBackendLoad(c, 3, "after_update");
  Check(!owner.Resources().optimization_busy &&
            owner.Resources().optimization->worker->submission_available,
        "production refresh did not observe consumed result");
  SameToken(token, owner.CurrentToken());
  c.local_ba = nullptr;
  RefreshBackendLoad(c, 4, "after_update");
  Check(owner.Resources().optimization->mode ==
                BackendOptimizationMode::kSynchronous &&
            !owner.Resources().optimization_busy &&
            !owner.Resources().optimization->worker,
        "synchronous mode fabricated worker");
  config.bundle_adjustment = false;
  RefreshBackendLoad(c, 5, "after_update");
  Check(owner.Resources().optimization->mode ==
            BackendOptimizationMode::kDisabled,
        "disabled mode missing");
  SameToken(token, owner.CurrentToken());
  telemetry.FlushBackendLoad();
  Check(std::filesystem::file_size(root / "output/backend_load.csv") > 500,
        "explicit flush did not publish buffered load rows");
  telemetry.WriteFrame(3, 1);
}

}  // namespace
int main(int argc, char** argv) {
  try {
    Check(argc == 2, "root required");
    Owner(std::filesystem::path(argv[1]) / "owner");
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
