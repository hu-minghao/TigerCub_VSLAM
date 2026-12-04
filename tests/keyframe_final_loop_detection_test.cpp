#include <stdexcept>
#include <vector>

#include "extras/vslam_keyframe_localization/final_loop_detection.h"

namespace {
using namespace keyframe;

struct Scene {
  std::vector<int> ids;
  std::vector<CameraPose> poses;

  Scene() {
    for (int node = 0; node < 185; ++node) {
      ids.push_back(3 * node);
      CameraPose pose;
      pose.translation.x() = .02 * node;
      poses.push_back(pose);
    }
  }

  LoopGeometryResult Loop(int first, int second, int inliers = 30,
                          double error = 0) const {
    LoopGeometryResult loop;
    loop.reference = ids[first];
    loop.current = ids[second];
    loop.accepted = true;
    loop.inliers = inliers;
    loop.matches = inliers;
    loop.current_from_reference = Compose(poses[second], Inverse(poses[first]));
    loop.current_from_reference.translation.x() += error;
    return loop;
  }
};

void Check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

void TestRejectsRedundantAndUnsupportedConstraints() {
  const Scene scene;
  StereoPoseGraphEdge online;
  online.from = 8;
  online.to = 70;
  online.loop = true;
  const auto result = detail::SelectNovelFinalLoops(
      scene.ids, scene.poses, {online},
      {scene.Loop(8, 70), scene.Loop(9, 71), scene.Loop(40, 120),
       scene.Loop(41, 121, 30, 3), scene.Loop(60, 150), scene.Loop(60, 151),
       scene.Loop(85, 166)});
  Check(result.new_loops.empty(),
        "duplicate, inconsistent and single-endpoint support must not trigger "
        "refinement");
  Check(result.duplicate_pairs == 2,
        "online duplicates must be counted by graph ordinal");
}

void TestKeepsBestIndependentlyVerifiedRevisit() {
  const Scene scene;
  const auto result = detail::SelectNovelFinalLoops(
      scene.ids, scene.poses, {},
      {scene.Loop(11, 105), scene.Loop(12, 106, 55), scene.Loop(68, 170, 25),
       scene.Loop(69, 171, 40)});
  Check(result.new_loops.size() == 2,
        "independent revisits must produce two distinct new edges");
  Check(result.new_loops[0].reference == scene.ids[12] &&
            result.new_loops[1].reference == scene.ids[69],
        "each revisit must retain its strongest geometry evidence");
  Check(result.duplicate_pairs == 2,
        "remaining independently supported pairs are same-visit duplicates");
}

void TestDescriptorScanAgreesWithStereoVerification() {
  cv::Mat left(240, 320, CV_8UC1);
  cv::RNG random(7);
  random.fill(left, cv::RNG::UNIFORM, 0, 256);
  const StereoImages images{left, left.clone()};
  const Camera camera{270., 270., 160., 120., .10};
  StereoFrame frame;
  frame.id = 32;
  const auto descriptors = ExtractLoopDescriptors(images.left, frame, 9, 300);
  const auto stereo =
      ExtractLoopFeatures(camera, images, frame, 9, nullptr, 300);
  Check(!descriptors.empty() &&
            descriptors.size() == stereo.descriptors.size() &&
            cv::norm(descriptors, stereo.descriptors, cv::NORM_INF) == 0.,
        "the lightweight index scan must use the same descriptors as geometry");
}

void TestGroupVerificationFallsBackAndBoundsRepeatedCandidates() {
  const Scene scene;
  std::vector<detail::FinalLoopAppearancePair> shortlists;
  for (int offset = 0; offset < 15; ++offset)
    shortlists.push_back({10 + offset, 105 + offset, 1. - .01 * offset});
  shortlists.push_back({67, 171, .9});
  shortlists.push_back({68, 172, .8});
  const auto result = detail::VerifyFinalLoopGroups(
      scene.ids, scene.poses, {}, shortlists, [&](int reference, int current) {
        auto geometry = scene.Loop(reference, current);
        geometry.accepted = reference == 11 || reference == 12 ||
                            reference == 67 || reference == 68;
        if (geometry.accepted)
          geometry.pairs.push_back({0, 0, reference, current});
        return geometry;
      });
  Check(result.new_loops.size() == 2,
        "groups must retry after rejection and retain distinct revisits");
  Check(result.geometry_checks < shortlists.size(),
        "verification must stop checking an independently accepted group");

  const auto rejected = detail::VerifyFinalLoopGroups(
      scene.ids, scene.poses, {}, shortlists, [&](int reference, int current) {
        auto geometry = scene.Loop(reference, current);
        geometry.accepted = false;
        return geometry;
      });
  Check(rejected.new_loops.empty() && rejected.geometry_budget_groups == 1 &&
            rejected.geometry_checks < shortlists.size(),
        "uncorroborated groups must respect a finite geometry budget");
}

void TestGeometryBudgetAcrossRevisits() {
  std::vector<int> ids(1200);
  for (size_t i = 0; i < ids.size(); ++i) ids[i] = static_cast<int>(i);
  std::vector<CameraPose> poses(ids.size());
  std::vector<detail::FinalLoopAppearancePair> candidates;
  for (int group = 0; group < 35; ++group)
    for (int offset = 0; offset < 13; ++offset)
      candidates.push_back(
          {10 + offset, 50 + 30 * group + offset, 1. - .001 * offset});
  const auto result = detail::VerifyFinalLoopGroups(
      ids, poses, {}, std::move(candidates),
      [](int, int) { return LoopGeometryResult{}; });
  Check(result.new_loops.empty() && result.revisit_groups == 35 &&
            result.geometry_checks == 320,
        "many separate revisits must obey the full geometry budget");
}

}  // namespace

int main() {
  TestRejectsRedundantAndUnsupportedConstraints();
  TestKeepsBestIndependentlyVerifiedRevisit();
  TestDescriptorScanAgreesWithStereoVerification();
  TestGroupVerificationFallsBackAndBoundsRepeatedCandidates();
  TestGeometryBudgetAcrossRevisits();
}
