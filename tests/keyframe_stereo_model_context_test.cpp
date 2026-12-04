#include <Eigen/Geometry>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <locale>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/sha256.h"
#include "extras/vslam_keyframe_localization/stereo_model_context.h"
#include "keyframe_test_locale.h"

namespace {
void Check(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}
void ExpectInvalid(const std::function<void()>& action) {
  try {
    action();
  } catch (const std::runtime_error&) {
    return;
  }
  throw std::runtime_error("invalid calibration/record accepted");
}
}  // namespace
int main() {
  using keyframe::CameraCalibration;
  using keyframe::CameraProjection;
  using keyframe::StereoModelContext;
  const CameraCalibration pin{
      CameraProjection::kPinhole, 640, 480, {400, 420, 320, 240}, {}};
  auto fish = pin;
  fish.projection = CameraProjection::kKannalaBrandt4;
  fish.distortion = {.01, -.001, 0, 0};
  Eigen::Matrix4d bl = Eigen::Matrix4d::Identity(), relative = bl;
  bl.topLeftCorner<3, 3>() =
      Eigen::AngleAxisd(.2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  bl.topRightCorner<3, 1>() = Eigen::Vector3d(1, 2, 3);
  relative.topLeftCorner<3, 3>() =
      Eigen::AngleAxisd(.1, Eigen::Vector3d::UnitY()).toRotationMatrix();
  relative.topRightCorner<3, 1>() = Eigen::Vector3d(.2, .03, .01);
  const Eigen::Matrix4d br = bl * relative;
  const StereoModelContext context(pin, fish, bl, br);
  const Eigen::Matrix3d expected_rotation =
      Eigen::AngleAxisd(-.1, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const Eigen::Vector3d expected_translation =
      -expected_rotation * Eigen::Vector3d(.2, .03, .01);
  Check((context.rig().translation() - expected_translation).norm() < 1e-12,
        "transform direction");
  Check(context.rig().rotation().isApprox(expected_rotation, 1e-12),
        "relative rotation");
  Check(context.bodyFromLeft().isApprox(bl, 1e-12) &&
            context.bodyFromRight().isApprox(br, 1e-12),
        "physical body extrinsics");
  const auto restored =
      StereoModelContext::FromCanonicalRecord(context.canonicalRecord());
  Check(restored->canonicalRecord() == context.canonicalRecord() &&
            restored->fingerprint() == context.fingerprint(),
        "canonical identity round-trip");
  {
    keyframe_test::GroupedNumericLocale grouped;
    Check(
        keyframe::Sha256Bytes("abc") ==
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
        "SHA256 must ignore global numeric locale");
    Check(StereoModelContext(pin, fish, bl, br).fingerprint() ==
              context.fingerprint(),
          "context identity depends on locale");
  }
  auto changed = fish;
  changed.distortion[0] += .001;
  Check(StereoModelContext(pin, changed, bl, br).fingerprint() !=
            context.fingerprint(),
        "calibration identity collision");
  auto moved = br;
  moved(0, 3) += .01;
  Check(StereoModelContext(pin, fish, bl, moved).fingerprint() !=
            context.fingerprint(),
        "extrinsic identity collision");
  auto zero = pin;
  zero.projection = CameraProjection::kRadTan;
  zero.distortion = {0, 0, 0, 0};
  Check(StereoModelContext(zero, fish, bl, br).fingerprint() ==
            context.fingerprint(),
        "equivalent zero distortion normalization");
  const keyframe::Camera old{400, 420, 320, 240, .2};
  const StereoModelContext legacy(old, 640, 480);
  Check(legacy.legacyCompatible() && !context.legacyCompatible(),
        "legacy compatibility detection");
  Check(std::abs(legacy.rig().translation().x() + .2) < 1e-12,
        "synthetic baseline direction");
  for (int kind = 0; kind < 3; ++kind) {
    auto invalid = bl;
    if (kind == 0) invalid(0, 0) = std::numeric_limits<double>::quiet_NaN();
    if (kind == 1) invalid(0, 0) = 2;
    if (kind == 2) invalid(3, 0) = .1;
    ExpectInvalid([&] { StereoModelContext bad(pin, fish, invalid, br); });
  }
  for (const auto& record :
       {context.canonicalRecord().substr(0, 80),
        context.canonicalRecord() + "junk", context.canonicalRecord() + " "})
    ExpectInvalid([&] { StereoModelContext::FromCanonicalRecord(record); });
  Check(keyframe::Sha256Bytes("abc") ==
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
        "SHA256 abc");
  Check(keyframe::Sha256Bytes("") ==
            "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855",
        "SHA256 empty");
  Check(keyframe::Sha256Bytes(std::string(1000000, 'a')) ==
            "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0",
        "SHA256 million a");
}
