#include <fstream>
#include <iostream>
#include <limits>
#include <opencv2/imgproc.hpp>

#include "extras/vslam_keyframe_localization/euroc_keyframe_mapping.h"
#include "keyframe_landmark_origins_fixture.h"
#include "keyframe_seed_fixture.h"

namespace {
using namespace keyframe;
using origins_test::Check;
struct Fixture {
  Camera camera{200, 200, 320, 240, .2};
  std::shared_ptr<const StereoModelContext> model;
  std::shared_ptr<const StereoFactorFactory> factory;
  StereoConfig config;
  std::unique_ptr<StereoFrontend> frontend;
  StereoImages images{cv::Mat(480, 640, CV_8U, cv::Scalar(100)),
                      cv::Mat(480, 640, CV_8U, cv::Scalar(100)), .01, .01};
  explicit Fixture(const std::string& route) {
    model = std::make_shared<const StereoModelContext>(camera, 640, 480);
    if (route == "kb") {
      CameraCalibration c{CameraProjection::kKannalaBrandt4,
                          640,
                          480,
                          {200, 200, 320, 240},
                          {.01, .001, 0, 0}};
      Eigen::Matrix4d left = Eigen::Matrix4d::Identity(), right = left;
      right(0, 3) = .2;
      model = std::make_shared<const StereoModelContext>(c, c, left, right);
    }
    const auto raw = route == "rectified" ? nullptr : model;
    factory = keyframe_test::SeedFactory(camera, raw);
    frontend = std::make_unique<StereoFrontend>(camera, false, nullptr, raw);
    config.image_mode =
        raw ? StereoImageMode::kRawModel : StereoImageMode::kRectified;
    config.bundle_adjustment = false;
    config.features = 800;
  }
  std::vector<StereoSeed> Seeds(int count) const {
    std::vector<StereoSeed> seeds;
    for (int i = 0; i < count; ++i) {
      const Vector3 p((i % 6 - 2.5) * .75, (i / 6 - 2) * .7,
                      4.0 + .3 * ((i * 7) % 5));
      Eigen::Vector2d left, right;
      Check(model->rig().ProjectLeft(p, left) &&
                model->rig().ProjectRight(p, right),
            "fixture projection");
      seeds.push_back({{-1,
                        {float(left.x()), float(left.y())},
                        float(right.x()),
                        float(right.y())},
                       p});
    }
    return seeds;
  }
  void Initialize(LocalMappingBackend& owner) const {
    StereoFrame frame;
    frame.timestamp = 1000000000;
    keyframe_test::PromoteSeeds(owner, frame, Seeds(30));
    owner.TakeEvents();
  }
  TrackingResult Track(LocalMappingBackend& owner, int count) const {
    StereoFrame frame = owner.Read().frames.front();
    frame.id = int(owner.Read().frames.size());
    frame.timestamp += frame.id * 50000000;
    frame.keyframe = false;
    frame.status = "tracking";
    frame.observations.resize(count);
    frame.pose.translation = Vector3(-.04 * frame.id, .01 * frame.id, 0);
    for (auto& observation : frame.observations) {
      const auto local = frame.pose.Transform(
          owner.Read().points.at(observation.point).position);
      Eigen::Vector2d left, right;
      Check(model->rig().ProjectLeft(local, left) &&
                model->rig().ProjectRight(local, right),
            "tracked pose fixture projection");
      observation.pixel = {float(left.x()), float(left.y())};
      observation.right = float(right.x());
      observation.right_y = float(right.y());
    }
    ObservationPublisher publisher(factory->session(), factory->geometry(),
                                   factory->noise());
    publisher.Stamp(frame, .01, .01);
    const auto cohort = CaptureTrackingCohort(frame);
    StereoOptimizer optimizer(camera, factory);
    const auto lookup = [&](int point) {
      return owner.Read().points.at(point).position;
    };
    const bool estimated = optimizer.TrackWithPointLookup(frame, lookup);
    auto tracked = DescribeTrackingWithPointLookup(frame, cohort, lookup,
                                                   *factory, estimated);
    tracked.source_token = owner.CurrentToken();
    Check(estimated && tracked.pose_valid &&
              tracked.frame.observations.size() == size_t(count) &&
              tracked.quality.normalized_rmse &&
              *tracked.quality.normalized_rmse < .001,
          "real pose estimation must retain genuine geometric support");
    return tracked;
  }
  void Texture() {
    cv::RNG rng(261109);
    rng.fill(images.left, cv::RNG::UNIFORM, 20, 220);
    cv::GaussianBlur(images.left, images.left, {3, 3}, .7);
    const cv::Mat warp = (cv::Mat_<double>(2, 3) << 1, 0, -10, 0, 1, 0);
    cv::warpAffine(images.left, images.right, warp, images.left.size());
  }
};
struct Caller {
  Fixture& fixture;
  LocalMappingBackend& owner;
  std::vector<KeyframeEvent> records;
  KeyframePolicy policy;
  KeyframeEventStream events;
  FrontendTelemetry telemetry;
  StereoSupportLog support;
  Caller(Fixture& f, LocalMappingBackend& o, const std::filesystem::path& root)
      : fixture(f),
        owner(o),
        policy(f.camera, f.factory->kind() == StereoFactorKind::kModelPixel
                             ? f.model
                             : nullptr),
        events(o, root, [&](const auto& event) { records.push_back(event); }),
        telemetry(root, false),
        support(f.camera, root / "support.csv") {}
  TrackingResult Commit(const TrackingResult& tracked,
                        const PipelineHooks& hooks = {}) {
    return CommitTrackedFrame(owner, events, policy, *fixture.frontend,
                              fixture.images, tracked, fixture.config, hooks,
                              telemetry, &support, *fixture.factory);
  }
};
std::string Read(const std::filesystem::path& path) {
  std::ifstream in(path);
  return {std::istreambuf_iterator<char>(in), {}};
}
void Recover(const std::filesystem::path& root, const std::string& route,
             bool with_seed, int retained = 29) {
  Fixture f(route);
  LocalMappingBackend owner(f.camera, f.config, f.factory->session(),
                            f.factory);
  f.Initialize(owner);
  const int count = with_seed ? 28 : retained;
  auto tracked = f.Track(owner, count);
  if (with_seed) {
    f.Texture();
    f.config.features = 29;
  }
  const auto seeds =
      f.frontend->PrepareSeeds(f.images, tracked.frame, *f.config.features);
  Check(seeds.size() == (with_seed ? 1u : 0u),
        "fixture must exercise exact prepared-seed boundary");
  const auto before = owner.CurrentToken();
  const auto origins = owner.LandmarkOrigins();
  Caller caller(f, owner, root);
  const auto demand = caller.policy.Evaluate(tracked, &owner.Read().frames[0],
                                             f.config.keyframe_gap, {}, false,
                                             owner.Resources());
  Check(demand.requested, "real policy must request a keyframe");
  const auto result = caller.Commit(tracked);
  const auto map = owner.Read();
  Check(
      map.frames.size() == 2 && map.keyframes == std::vector<int>{0} &&
          !map.frames.back().keyframe && map.frames.back().anchor == 0 &&
          map.frames.back().pose.rotation == tracked.frame.pose.rotation &&
          map.frames.back().pose.translation ==
              tracked.frame.pose.translation &&
          map.frames.back().observations.size() == size_t(count) &&
          result.pose_valid &&
          result.frame.observations.size() == size_t(count),
      "insufficient promotion must preserve original ordinary tracking frame");
  Check(map.frames.back().from_anchor.rotation.isApprox(
            tracked.frame.pose.rotation) &&
            map.frames.back().from_anchor.translation.isApprox(
                tracked.frame.pose.translation),
        "ordinary recovery must install its anchor-relative pose");
  for (int i = 0; i < count; ++i) {
    Check(origins_test::SameObservation(map.frames.back().observations[i],
                                        tracked.frame.observations[i]) &&
              owner.Observers(i) == std::vector<int>({0, 1}) &&
              owner.KeyframeSupport(i) == 1,
          "recovery must index original observations without keyframe support");
  }
  origins_test::SameOrigins(origins, owner.LandmarkOrigins());
  origins_test::Consistent(owner, 30, 2);
  const auto after = owner.CurrentToken();
  Check(after.revision == before.revision + 1 &&
            after.geometry_generation == before.geometry_generation &&
            after.reference_frame == 1 &&
            after.reference_timestamp == tracked.frame.timestamp &&
            after.session == before.session && !owner.Resources().pending,
        "cancelled promotion plus ordinary append must advance source once");
  Check(
      caller.records.size() == 3 &&
          caller.records.back().stage == KeyframeStage::kCancelled &&
          caller.records.back().source.revision == before.revision &&
          caller.records.back().reason.find("Too few stereo landmarks") == 0,
      "insufficient support must retain one cancelled proposal and its cause");
  Check(Read(root / "support.csv").find("1,1050000000,0,") != std::string::npos,
        "support diagnostics must label recovered frame ordinary");
  f.config.features = 30;
  const auto next = f.Track(owner, with_seed ? 29 : 30);
  caller.Commit(next);
  Check(owner.Read().keyframes == std::vector<int>({0, 2}) &&
            owner.Read().frames.back().keyframe &&
            owner.KeyframeSupport(0) == 2 &&
            caller.records.back().stage == KeyframeStage::kProcessed,
        "following sufficient frame must still promote normally");
  origins_test::Consistent(owner, with_seed ? 31 : 30, 3);
  if (with_seed)
    Check(owner.Read().frames.back().observations.back().point == 30 &&
              owner.LandmarkOrigins().origins.back().birth_keyframe == 2 &&
              owner.Observers(30) == std::vector<int>{2},
          "later seed promotion must allocate the next ID and a real birth "
          "record");
}
void Boundary30(const std::filesystem::path& root, const std::string& route) {
  Fixture f(route);
  LocalMappingBackend owner(f.camera, f.config, f.factory->session(),
                            f.factory);
  f.Initialize(owner);
  Caller caller(f, owner, root);
  caller.Commit(f.Track(owner, 30));
  Check(owner.Read().keyframes == std::vector<int>({0, 1}) &&
            caller.records.back().stage == KeyframeStage::kProcessed,
        "30 observations must retain ordinary keyframe promotion");
}
void Failures(const std::filesystem::path& root) {
  for (const std::string scenario :
       {"initial", "initializing", "small", "pose", "stale", "cancel",
        "binding", "typed_cancel"}) {
    Fixture f("raw");
    LocalMappingBackend owner(f.camera, f.config, f.factory->session(),
                              f.factory);
    const bool initial = scenario == "initial";
    if (!initial) f.Initialize(owner);
    TrackingResult tracked;
    if (initial) {
      tracked.state = TrackingState::kInitializing;
      tracked.frame.timestamp = 1000000000;
      f.Texture();
      // This fixed texture yields 29 validated seeds from 37 detected corners.
      f.config.features = 37;
      Check(f.frontend->PrepareSeeds(f.images, tracked.frame, 37).size() == 29,
            "initial caller fixture must provide exactly 29 real seeds");
    } else {
      tracked = f.Track(owner, scenario == "small" ? 15 : 29);
      if (scenario == "small") tracked.frame.observations.resize(14);
      if (scenario == "initializing")
        tracked.state = TrackingState::kInitializing;
      if (scenario == "pose")
        tracked.frame.pose.translation.x() =
            std::numeric_limits<double>::quiet_NaN();
      if (scenario == "stale") ++tracked.source_token->revision;
      if (scenario == "binding") tracked.frame.observations[0].point = 99;
    }
    const auto directory = root / scenario;
    std::filesystem::create_directories(directory);
    Caller caller(f, owner, directory);
    PipelineHooks hooks;
    if (scenario == "cancel")
      hooks.cancel_checkpoint = [] {
        throw std::runtime_error("test cancellation");
      };
    if (scenario == "typed_cancel")
      hooks.cancel_checkpoint = [] {
        throw InsufficientKeyframeSupport(29, 0);
      };
    bool rejected = false;
    try {
      caller.Commit(tracked, hooks);
    } catch (const InsufficientKeyframeSupport& error) {
      Check(
          scenario == "initial" || scenario == "initializing" ||
              scenario == "small" || scenario == "typed_cancel",
          "validation failure must never be relabeled as insufficient support");
      const size_t expected = initial ? 0 : scenario == "small" ? 14 : 29;
      Check(error.tracked_count == expected &&
                error.seed_count == (initial ? 29u : 0u),
            "support error must report original tracked and seed counts");
      rejected = true;
    } catch (const std::exception& error) {
      Check(scenario != "initial" && scenario != "initializing" &&
                scenario != "small" && scenario != "typed_cancel",
            "support failure must propagate its explicit type");
      const std::string message(error.what());
      Check(message.find(scenario == "stale"    ? "Stale map source token"
                         : scenario == "cancel" ? "test cancellation"
                         : scenario == "pose"
                             ? "Invalid frame pose"
                             : "Invalid map observation") != std::string::npos,
            "invalid work must retain its original error");
      rejected = true;
    }
    Check(rejected && owner.Read().frames.size() == (initial ? 0u : 1u) &&
              owner.Read().points.size() == (initial ? 0u : 30u) &&
              !owner.Resources().pending,
          "invalid/initial/undersupported/cancelled work must propagate "
          "atomically");
  }
}
void SeedFailures() {
  Fixture f("raw");
  LocalMappingBackend initial(f.camera, f.config, f.factory->session(),
                              f.factory);
  StereoFrame frame;
  frame.timestamp = 1000000000;
  bool insufficient = false;
  try {
    keyframe_test::PromoteSeeds(initial, frame, f.Seeds(29));
  } catch (const InsufficientKeyframeSupport& error) {
    insufficient = error.tracked_count == 0 && error.seed_count == 29;
  }
  Check(insufficient && initial.Read().frames.empty() &&
            initial.Read().points.empty() &&
            initial.LandmarkOrigins().origins.empty() &&
            initial.CurrentToken().revision == 0 &&
            !initial.Resources().pending,
        "29-seed initialization must fail without installing map artifacts");
  LocalMappingBackend owner(f.camera, f.config, f.factory->session(),
                            f.factory);
  f.Initialize(owner);
  const auto tracked = f.Track(owner, 28);
  const auto source = owner.CurrentToken();
  for (const std::string fault : {"id", "binding", "geometry"}) {
    auto seeds = f.Seeds(1);
    if (fault == "id") seeds[0].measurement.point = 0;
    if (fault == "binding")
      seeds[0].measurement.binding = tracked.frame.observations[0].binding;
    if (fault == "geometry") seeds[0].position.x() += 1;
    bool invalid = false;
    try {
      keyframe_test::PromoteSeeds(owner, tracked.frame, seeds);
    } catch (const std::invalid_argument&) {
      invalid = true;
    }
    Check(invalid && owner.CurrentToken().revision == source.revision &&
              !owner.Resources().pending,
          "bad seed must fail validation before insufficient-support recovery");
    origins_test::Consistent(owner, 30, 1);
  }
}
}  // namespace
int main(int argc, char** argv) {
  try {
    Check(argc == 2, "output root required");
    cv::setNumThreads(1);
    cv::setRNGSeed(7);
    const std::filesystem::path root = argv[1];
    for (const std::string route : {"raw", "kb", "rectified"}) {
      for (bool seed : {false, true}) {
        if (seed && route == "kb") continue;
        const auto directory = root / (route + (seed ? "_seed" : "_empty"));
        std::filesystem::create_directories(directory);
        Recover(directory, route, seed);
      }
      const auto directory = root / (route + "_30");
      std::filesystem::create_directories(directory);
      Boundary30(directory, route);
    }
    const auto minimum = root / "raw_15";
    std::filesystem::create_directories(minimum);
    Recover(minimum, "raw", false, 15);
    Failures(root / "failures");
    SeedFailures();
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
