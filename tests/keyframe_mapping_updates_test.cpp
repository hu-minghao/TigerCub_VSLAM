#include <iostream>
#include <memory>

#include "extras/vslam_keyframe_localization/euroc_pipeline_finish.h"
#include "extras/vslam_keyframe_localization/euroc_pipeline_updates.h"
#include "extras/vslam_keyframe_localization/local_ba_controller.h"
#include "extras/vslam_keyframe_localization/local_mapping_worker.h"
#include "keyframe_frontend_fixture.h"

namespace {
using namespace keyframe;
using keyframe_test::Check;
struct Harness {
  std::filesystem::path input, output;
  StereoConfig config;
  PipelineHooks hooks;
  SessionId session = NewObservationSession();
  std::unique_ptr<EurocReader> reader;
  std::shared_ptr<const StereoObservationGeometry> geometry;
  std::shared_ptr<const StereoFactorFactory> factory;
  std::unique_ptr<LocalMappingWorker> owner;
  LocalMappingBackend* backend = nullptr;
  std::unique_ptr<FrameTracker> tracker;
  std::unique_ptr<JointStereoOptimizer> joint;
  std::unique_ptr<FrontendTelemetry> telemetry;
  LocalBaController local_ba{nullptr, nullptr};
  OnlineOdometryBridge bridge;
  uint64_t epoch = 0;
  explicit Harness(const std::filesystem::path& root, int frame_count = 2)
      : input(root / "input"), output(root / "output") {
    keyframe_test::Fixture(input);
    std::filesystem::create_directories(output);
    std::filesystem::remove_all(output / "optimization_stages");
    std::filesystem::create_directories(input / "imu0");
    std::ofstream calibration(input / "imu0/sensor.yaml");
    calibration
        << "T_BS:\n  data: [1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]\n"
           "gyroscope_noise_density: 0.00017\naccelerometer_noise_density: "
           "0.002\n"
           "gyroscope_random_walk: 0.00002\naccelerometer_random_walk: 0.003\n";
    std::ofstream measurements(input / "imu0/data.csv");
    for (int i = 0; i <= 100; ++i)
      measurements << 1000000000LL + i * 5000000LL << ",0,0,0,0,0,9.81\n";
    calibration.close();
    measurements.close();
    config.bundle_adjustment = config.anchor_tracking = false;
    reader = std::make_unique<EurocReader>(input);
    geometry = std::make_shared<StereoObservationGeometry>(
        reader->camera(), reader->physicalModel(), reader->model(),
        reader->leftGeometry(), reader->rightGeometry());
    factory = std::make_shared<StereoFactorFactory>(reader->camera(), geometry,
                                                    session);
    owner = std::make_unique<LocalMappingWorker>(reader->camera(), config,
                                                 session, factory, output);
    backend = &owner->backend();
    tracker = std::make_unique<FrameTracker>(reader->camera(), config, nullptr,
                                             nullptr, factory);
    joint = std::make_unique<JointStereoOptimizer>(reader->camera(), factory);
    telemetry = std::make_unique<FrontendTelemetry>(output, false);
    for (int id = 0; id < frame_count; ++id) {
      KeyframeProposal proposal;
      proposal.source = backend->CurrentToken();
      proposal.frame.id = id;
      proposal.frame.timestamp = 1000000000LL + id * 50000000LL;
      proposal.frame.pose.translation.x() = -.02 * id;
      proposal.demand.requested = true;
      proposal.exposure_seconds = {.01, .01};
      if (id == 0) {
        for (int point = 0; point < 60; ++point) {
          StereoSeed seed;
          seed.position = Vector3((point % 10 - 5) * .15,
                                  (point / 10 - 3) * .15, 4 + .2 * (point % 3));
          seed.measurement = Observe(-1, seed.position);
          proposal.seeds.push_back(seed);
        }
      } else {
        const auto map = backend->Read();
        for (size_t point = 0; point < map.points.size(); ++point)
          proposal.frame.observations.push_back(Observe(
              static_cast<int>(point),
              proposal.frame.pose.Transform(map.points[point].position)));
      }
      backend->Process(*backend->Admit(std::move(proposal)).ticket);
    }
  }
  Observation Observe(int id, const Vector3& local) {
    Eigen::Vector2d left, right;
    Check(reader->model()->rig().ProjectLeft(local, left) &&
              reader->model()->rig().ProjectRight(local, right),
          "fixture projection");
    return {id,
            {float(left.x()), float(left.y())},
            float(right.x()),
            float(right.y())};
  }
  void Update(LocalBaController* controller = nullptr) {
    owner->RunCommittedFrame(
        {config, hooks, *reader, *tracker, *backend, *telemetry, *joint,
         controller ? controller : &local_ba},
        reader->Read(backend->CurrentToken().reference_frame));
  }
  std::shared_ptr<const LocalMapSnapshot> Capture() {
    return CaptureTrackingSnapshot({config, hooks, *reader, *tracker, *backend,
                                    *telemetry, *joint, &local_ba});
  }
  void Finish(LocalBaController* controller = nullptr) {
    const TemporalCycleStatistics cycles;
    const AsyncLoopSession::EventHandler handler;
    std::unique_ptr<PipelineDiagnostics> diagnostics;
    if (config.record_optimization_stages)
      diagnostics = std::make_unique<PipelineDiagnostics>(
          output, reader->rectification(), std::chrono::steady_clock::now());
    FinishEurocPipeline({input,
                         output,
                         config,
                         hooks,
                         *reader,
                         tracker->optimizer(),
                         *backend,
                         tracker->relocalizer(),
                         controller ? controller : &local_ba,
                         KeyframeLifecycleStatistics{},
                         nullptr,
                         nullptr,
                         *telemetry,
                         std::chrono::steady_clock::now(),
                         0,
                         int(backend->Read().frames.size()),
                         0,
                         cycles,
                         handler,
                         geometry,
                         session,
                         factory->noise(),
                         diagnostics.get()});
  }
  void Perturb() {
    backend->ApplyLegacyUpdate("test geometry perturbation",
                               [](LocalMapWriteView map) {
                                 map.frames.back().pose.translation.y() += .01;
                                 return true;
                               });
  }
  void ClearObservations() {
    backend->ApplyLegacyUpdate("test empty residual cohort",
                               [](LocalMapWriteView map) {
                                 for (auto& frame : map.frames) {
                                   frame.observations.clear();
                                   frame.pose = {};
                                 }
                                 return true;
                               });
  }
};
void Unchanged(const LocalMapToken& before, const LocalMapToken& after) {
  Check(before.revision == after.revision &&
            before.geometry_generation == after.geometry_generation,
        "no-op production optimizer adapter invalidated the map token");
}
void SyncAdapters(const std::filesystem::path& root) {
  for (bool dense : {false, true}) {
    Harness h(root / (dense ? "joint" : "window"));
    const auto source = h.backend->CurrentToken();
    const auto snapshot = h.Capture();
    Check(snapshot->token().session == source.session &&
              snapshot->token().revision == source.revision &&
              snapshot->token().reference_frame == source.reference_frame &&
              snapshot->token().reference_timestamp ==
                  source.reference_timestamp &&
              snapshot->FindFrame(source.reference_frame) &&
              snapshot->FindPoint(0) &&
              snapshot->Point(0) == h.backend->Read().points.front().position,
          "production snapshot capture must consume the current owner context");
    h.config.bundle_adjustment = true;
    h.config.dense_local_adjustment = dense;
    for (int iterations : {0, -1}) {
      h.config.ba_iterations = iterations;
      const auto before = h.backend->CurrentToken();
      h.Update();
      Unchanged(before, h.backend->CurrentToken());
    }
    h.config.ba_iterations = 5;
    h.Perturb();
    const auto before = h.backend->CurrentToken();
    const auto pose = h.backend->Read().frames.back().pose;
    h.Update();
    Check(h.backend->CurrentToken().geometry_generation ==
                  before.geometry_generation + 1 &&
              h.backend->Read().frames.back().pose.translation !=
                  pose.translation,
          "actual synchronous solve must publish its geometry change");
    h.ClearObservations();
    const auto empty = h.backend->CurrentToken();
    h.Update();
    Unchanged(empty, h.backend->CurrentToken());
  }
}
void FinalAdapters(const std::filesystem::path& root) {
  Harness h(root, 2);
  h.config.record_optimization_stages = true;
  h.Perturb();
  const auto before = h.backend->CurrentToken();
  const auto pose = h.backend->Read().frames.back().pose;
  h.Finish();
  Unchanged(before, h.backend->CurrentToken());
  Check(h.backend->Read().frames.back().pose.translation == pose.translation &&
            std::filesystem::exists(
                h.output / "optimization_stages/post_local_mapping/stage.json"),
        "final export must preserve the drained map");
}
void BackgroundAdapter(const std::filesystem::path& root) {
  for (int iterations : {0, 5}) {
    Harness h(root / std::to_string(iterations));
    h.config.bundle_adjustment = true;
    h.config.ba_window = 10;
    h.config.ba_iterations = iterations;
    LocalBaController local_ba(h.reader->camera(), h.config, h.factory,
                               h.output);
    if (iterations > 0) h.Perturb();
    const auto before = h.backend->CurrentToken();
    const auto pose = h.backend->Read().frames.back().pose;
    h.Update(&local_ba);
    h.Finish(&local_ba);
    if (iterations == 0)
      Unchanged(before, h.backend->CurrentToken());
    else
      Check(h.backend->CurrentToken().geometry_generation ==
                    before.geometry_generation + 1 &&
                h.backend->Read().frames.back().pose.translation !=
                    pose.translation,
            "actual background result must publish its geometry change");
  }
}
void InertialAdapter(const std::filesystem::path& root) {
  Harness h(root, 3);
  h.config.record_optimization_stages = true;
  h.config.inertial_adjustment = true;
  h.config.inertial_rounds = 0;
  const auto before = h.backend->CurrentToken();
  h.Finish();
  Unchanged(before, h.backend->CurrentToken());
  Check(std::filesystem::exists(h.output /
                                "optimization_stages/post_inertial/stage.json"),
        "inertial diagnostic boundary missing");
  h.config.inertial_rounds = 1;
  h.config.global_iterations = 3;
  h.Perturb();
  const auto perturbed = h.backend->CurrentToken();
  const auto pose = h.backend->Read().frames.back().pose;
  h.Finish();
  Check(
      h.backend->CurrentToken().geometry_generation ==
              perturbed.geometry_generation + 1 &&
          h.backend->Read().frames.back().pose.translation != pose.translation,
      "actual inertial solve must publish its geometry change");
}
}  // namespace
int main(int argc, char** argv) {
  try {
    Check(argc == 3, "root and mode required");
    const std::filesystem::path root = argv[1];
    const std::string mode = argv[2];
    if (mode == "sync")
      SyncAdapters(root);
    else if (mode == "final")
      FinalAdapters(root);
    else if (mode == "inertial")
      InertialAdapter(root);
    else if (mode == "background")
      BackgroundAdapter(root);
    else
      throw std::runtime_error("unknown mode");
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
