#include <iostream>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/raw_stereo_frontend.h"
#include "extras/vslam_keyframe_localization/stereo_model_context.h"
#include "keyframe_seed_fixture.h"

namespace {
using namespace keyframe;
void Check(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}
StereoImages Texture(const std::shared_ptr<const StereoModelContext>& model) {
  StereoImages images{cv::Mat(480, 640, CV_8U), {}};
  cv::RNG rng(261109);
  rng.fill(images.left, cv::RNG::UNIFORM, 20, 220);
  cv::GaussianBlur(images.left, images.left, {3, 3}, .7);
  Eigen::Matrix3d h = Eigen::Matrix3d::Identity();
  if (model) {
    const auto& body_right = model->bodyFromRight();
    const Matrix3 rotation = body_right.topLeftCorner<3, 3>().transpose();
    const Vector3 translation = -rotation * body_right.topRightCorner<3, 1>();
    const Matrix3 k =
        (Matrix3() << 350, 0, 320, 0, 350, 240, 0, 0, 1).finished();
    h = k * (rotation + translation * Vector3::UnitZ().transpose() / 2.5) *
        k.inverse();
  } else {
    h(0, 2) = -14;
  }
  cv::Mat warp(3, 3, CV_64F);
  for (int y = 0; y < 3; ++y)
    for (int x = 0; x < 3; ++x) warp.at<double>(y, x) = h(y, x);
  cv::warpPerspective(images.left, images.right, warp, images.left.size());
  return images;
}
void SeedsAreLocalAndPromoteThroughOwner(bool raw) {
  const Camera camera{350, 350, 320, 240, .1};
  std::shared_ptr<const StereoModelContext> context;
  if (raw) {
    CameraCalibration c{
        CameraProjection::kPinhole, 640, 480, {350, 350, 320, 240}, {}};
    Eigen::Matrix4d left = Eigen::Matrix4d::Identity(), right = left;
    right.topLeftCorner<3, 3>() =
        Eigen::AngleAxisd(.008, Vector3::UnitY()).toRotationMatrix();
    right(0, 3) = .1;
    right(1, 3) = .05;
    context = std::make_shared<StereoModelContext>(c, c, left, right);
  }
  const auto images = Texture(context);
  StereoFrame frame;
  frame.id = 1;
  frame.timestamp = 123;
  frame.pose.rotation =
      Eigen::AngleAxisd(.4, Vector3::UnitY()).toRotationMatrix();
  frame.pose.translation = Vector3(2, -1, .5);
  frame.observations.push_back({0, {320, 240}, 306, 240, .7});
  std::vector<Landmark> points{{Vector3(10, 20, 30)}};
  const auto old_frame = frame;
  const auto old_points = points;
  const StereoFrontend frontend(camera, false, nullptr, context);
  const auto seeds = frontend.PrepareSeeds(images, frame, 110);
  Check(seeds.size() > 30,
        "textured stereo fixture must provide dozens of valid seeds");
  Check(frame.observations.size() == 1 && frame.observations[0].point == 0 &&
            frame.observations[0].pixel == old_frame.observations[0].pixel &&
            frame.pose.translation == old_frame.pose.translation &&
            points.size() == 1 && points[0].position == old_points[0].position,
        "preparation/rejection must not mutate the frame or map");
  StereoFrame identity = frame;
  identity.pose = CameraPose{};
  const auto identity_seeds = frontend.PrepareSeeds(images, identity, 110);
  Check(seeds.size() == identity_seeds.size(),
        "seed count must be independent of world pose");
  const auto factory = keyframe_test::SeedFactory(camera, context);
  LocalMappingBackend owner(camera, {}, factory->session(), factory);
  StereoFrame previous;
  previous.id = 0;
  previous.timestamp = 1;
  previous.keyframe = true;
  previous.anchor = 0;
  previous.observations = frame.observations;
  owner.Import({previous}, points, {0});
  auto invalid_seeds = seeds;
  invalid_seeds.back().measurement.point = 17;
  const auto before = owner.CurrentToken();
  bool rejected = false;
  try {
    keyframe_test::PromoteSeeds(owner, frame, invalid_seeds);
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  Check(rejected && owner.Read().frames.size() == 1 &&
            owner.Read().points.size() == points.size() &&
            owner.Read().points.front().position == points.front().position &&
            owner.Read().frames.front().observations.size() == 1 &&
            owner.CurrentToken().revision == before.revision &&
            !owner.Resources().pending,
        "invalid final seed must preserve all previously formal state");
  const auto promoted = keyframe_test::PromoteSeeds(owner, frame, seeds);
  const auto promoted_points = owner.Read().points;
  Check(promoted.observations.size() == seeds.size() + 1 &&
            promoted_points.size() == seeds.size() + 1,
        "owner must promote precisely the prepared suffix");
  for (size_t i = 0; i < seeds.size(); ++i) {
    const auto& seed = seeds[i];
    const auto& appended = promoted.observations[i + 1];
    Check(seed.measurement.point == -1 && !seed.measurement.binding,
          "temporary seeds must carry no global ID or observation binding");
    Check(seed.position == identity_seeds[i].position,
          "seed positions must remain in left camera coordinates");
    Check(appended.point == static_cast<int>(i + 1) && appended.binding &&
              appended.binding->frame == frame.id &&
              appended.binding->session == factory->session() &&
              appended.pixel == seed.measurement.pixel &&
              appended.right == seed.measurement.right &&
              appended.right_y == seed.measurement.right_y &&
              appended.weight == seed.measurement.weight &&
              (promoted_points[i + 1].position -
               frame.pose.rotation.transpose() *
                   (seed.position - frame.pose.translation))
                      .norm() == 0,
          "promotion must preserve exact detector/match order, measurement and "
          "geometry");
    if (raw) {
      Vector3 triangulated;
      Check(std::abs(seed.measurement.pixel.y - seed.measurement.right_y) > 1 &&
                context->rig().Triangulate(
                    {seed.measurement.pixel.x, seed.measurement.pixel.y},
                    {seed.measurement.right, seed.measurement.right_y}, .3, 65,
                    triangulated) &&
                (triangulated - seed.position).norm() == 0 &&
                std::abs(seed.position.z() - 2.5) < .2,
            "nonparallel raw seeds must retain true right v and metric depth");
    } else {
      Check(std::abs(seed.position.z() - 2.5) < .2,
            "rectified seeds must retain stereo metric depth");
    }
  }
  Check(frontend.PrepareSeeds({}, frame, 1).empty() &&
            frontend.PrepareSeeds({}, frame, 0).empty(),
        "a met/nonpositive target must reject without inspecting images");
  if (raw) {
    const auto direct = RawStereoFrontend(context, false, nullptr)
                            .PrepareSeeds(images, frame, 110);
    Check(direct.size() == seeds.size() &&
              direct.front().position == seeds.front().position,
          "raw and dispatch frontends must share seed preparation");
  }
}
}  // namespace
int main() {
  try {
    cv::setNumThreads(1);
    SeedsAreLocalAndPromoteThroughOwner(false);
    SeedsAreLocalAndPromoteThroughOwner(true);
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
