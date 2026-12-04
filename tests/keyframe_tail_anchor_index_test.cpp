#include <array>
#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "extras/vslam_keyframe_localization/tail_anchor_index.h"

namespace {
using keyframe::CameraPose;
using keyframe::GraphCoordinateBasis;
using keyframe::MapCoordinateEpoch;
using keyframe::TailAnchorIndex;
using keyframe::Vector3;

void Check(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

CameraPose Pose(const Vector3& center, const Vector3& axis, double angle) {
  CameraPose pose;
  pose.rotation = Eigen::AngleAxisd(angle, axis.normalized())
                      .toRotationMatrix()
                      .transpose();
  pose.translation = -pose.rotation * center;
  return pose;
}

GraphCoordinateBasis Basis(int id, uint64_t epoch, const CameraPose& pose,
                           uint64_t session = 9) {
  return {id, {session, epoch}, pose};
}

CameraPose IdentityPose() { return CameraPose{}; }

bool SamePose(const CameraPose& first, const CameraPose& second) {
  return (first.rotation.array() == second.rotation.array()).all() &&
         (first.translation.array() == second.translation.array()).all();
}

bool ClosePose(const CameraPose& first, const CameraPose& second) {
  return (first.rotation - second.rotation).norm() < 1e-12 &&
         (first.translation - second.translation).norm() < 1e-12;
}

void ExpectInvalid(const std::function<void()>& action,
                   const std::string& message) {
  bool caught = false;
  try {
    action();
  } catch (const std::invalid_argument&) {
    caught = true;
  }
  Check(caught, message);
}

void SequentialPoseAndInheritedCorrection() {
  TailAnchorIndex index;
  const auto root =
      Basis(0, 0, Pose(Vector3(.3, -.2, .6), Vector3(1, 2, 3), .2));
  index.AddRoot(root);
  CameraPose oracle = root.graph_pose;
  auto parent = root;
  const std::vector<CameraPose> edges = {
      Pose(Vector3(.5, .1, -.2), Vector3(1, -.3, 2), .31),
      Pose(Vector3(-.4, .2, .7), Vector3(.2, 1, -.5), -.43),
      Pose(Vector3(.1, -.6, .3), Vector3(-1, 2, .4), .27)};
  const int ids[] = {5, 12, 25};
  for (size_t i = 0; i < edges.size(); ++i) {
    oracle = keyframe::Compose(keyframe::Inverse(edges[i]), oracle);
    const auto basis = index.Append(ids[i], parent, edges[i]);
    Check(basis.anchor_id == ids[i] && basis.epoch.global_epoch == 0,
          "append assigns the child ID and current epoch");
    Check(SamePose(basis.graph_pose, oracle),
          "append preserves sequential graph-pose arithmetic");
    parent = basis;
  }

  const auto tail = index.LookupTail(25, 0, {9, 0});
  Check(tail && tail->prepared_ancestor_id == 0,
        "root is the nearest prepared ancestor");
  Check(SamePose(tail->tail_basis_at_birth.graph_pose, oracle),
        "lookup returns the cached tail pose exactly");
  const auto correction = Pose(Vector3(.2, -.4, .1), Vector3(2, -1, .7), .38);
  const auto corrected_root = keyframe::Compose(root.graph_pose, correction);
  auto corrected_oracle = corrected_root;
  for (const auto& edge : edges)
    corrected_oracle =
        keyframe::Compose(keyframe::Inverse(edge), corrected_oracle);
  const auto corrected_cached =
      keyframe::Compose(tail->tail_basis_at_birth.graph_pose, correction);
  Check(ClosePose(corrected_cached, corrected_oracle),
        "inherited right correction agrees with sequential propagation");
}

void BranchAndSparseNearestAncestor() {
  TailAnchorIndex index;
  const auto root = Basis(0, 0, IdentityPose());
  index.AddRoot(root);
  const auto edge = Pose(Vector3(.1, .2, .3), Vector3(1, 2, .5), .17);
  const auto five = index.Append(5, root, edge);
  const auto eight = index.Append(
      8, root, Pose(Vector3(.4, -.2, .1), Vector3(-1, .3, 2), -.2));
  index.Append(12, five, edge);
  index.Append(25, eight, edge);
  auto lookup = index.LookupTail(25, 12, {9, 0});
  Check(lookup && lookup->prepared_ancestor_id == 8,
        "branch lookup follows actual parent ancestry");
  lookup = index.LookupTail(12, 5, {9, 0});
  Check(lookup && lookup->prepared_ancestor_id == 5,
        "sparse IDs resolve the nearest covered parent");
  Check(!index.LookupTail(0, -1, {9, 0}),
        "valid root tail can have no covered ancestor");
}

void EpochCoverageAndQueryValidation() {
  TailAnchorIndex index;
  const auto root = Basis(0, 0, IdentityPose());
  index.AddRoot(root);
  const auto edge = Pose(Vector3(.2, -.1, .5), Vector3(1, 1, -.2), .1);
  const auto five = index.Append(5, root, edge);
  auto corrected_five = five;
  corrected_five.epoch.global_epoch = 1;
  corrected_five.graph_pose = keyframe::Compose(
      five.graph_pose, Pose(Vector3(.1, .3, -.2), Vector3(2, 1, .3), -.14));
  const auto twelve = index.Append(12, corrected_five, edge);
  const auto twenty_five = index.Append(25, twelve, edge);
  const auto valid = index.LookupTail(25, 5, {9, 1});
  Check(valid && valid->prepared_ancestor_id == 5 &&
            valid->tail_basis_at_birth.epoch.global_epoch == 1,
        "covered old endpoint is excluded from epoch validation");
  ExpectInvalid([&] { index.LookupTail(25, 0, {9, 1}); },
                "uncovered old-epoch child must be rejected");
  ExpectInvalid([&] { index.LookupTail(5, 5, {9, 0}); },
                "query inside prepared prefix must be rejected");
  ExpectInvalid([&] { index.LookupTail(999, 5, {9, 1}); },
                "unknown query ID must be rejected");
  ExpectInvalid([&] { index.LookupTail(25, -2, {9, 1}); },
                "prefix below -1 must be rejected");
  ExpectInvalid([&] { index.LookupTail(25, 5, {0, 1}); },
                "zero query session must be rejected");
  ExpectInvalid([&] { index.LookupTail(25, 5, {10, 1}); },
                "wrong query session must be rejected");
  Check(SamePose(twenty_five.graph_pose, valid->tail_basis_at_birth.graph_pose),
        "querying does not reconstruct or mutate cached poses");
}

void LongChainProbeBound() {
  constexpr int kNodes = 8193;
  TailAnchorIndex index;
  auto basis = Basis(0, 0, IdentityPose());
  index.AddRoot(basis);
  const auto edge = Pose(Vector3(.01, -.02, .03), Vector3(1, .4, -.2), .002);
  for (int i = 1; i < kNodes; ++i) {
    basis = index.Append(i * 3, basis, edge);
  }
  const size_t probe_limit =
      2 * static_cast<size_t>(std::ceil(std::log2(kNodes))) + 2;
  for (const auto [query, prefix, expected] : std::vector<std::array<int, 3>>{
           {kNodes * 3 - 3, 0, 0},
           {kNodes * 3 - 3, (kNodes / 2) * 3, (kNodes / 2) * 3},
           {kNodes * 3 - 3, (kNodes - 3) * 3, (kNodes - 3) * 3}}) {
    const auto result = index.LookupTail(query, prefix, {9, 0});
    Check(result && result->prepared_ancestor_id == expected,
          "long chain finds the nearest covered ancestor");
    Check(result->jump_table_probes <= probe_limit,
          "long chain lookup stays within logarithmic table probes");
  }
  const auto shallow_after_jump = index.LookupTail(4097 * 3, 0, {9, 0});
  Check(shallow_after_jump && shallow_after_jump->prepared_ancestor_id == 0,
        "jump from a deep node still reaches the covered root");
  Check(shallow_after_jump->jump_table_probes == 13,
        "probe count includes every level after a jump reaches a shallow node");
}

void RejectedOperationsPreserveState() {
  TailAnchorIndex empty;
  ExpectInvalid(
      [&] { empty.Append(5, Basis(0, 0, IdentityPose()), IdentityPose()); },
      "append to empty index rejected");
  Check(empty.size() == 0, "empty append rejection keeps index empty");

  TailAnchorIndex index;
  const auto root = Basis(0, 0, IdentityPose());
  index.AddRoot(root);
  const auto edge = IdentityPose();
  const auto child = index.Append(5, Basis(0, 1, root.graph_pose), edge);
  const auto before = index.LookupTail(5, 0, {9, 1});
  const auto preserve = [&](const std::function<void()>& action,
                            const std::string& message) {
    ExpectInvalid(action, message);
    Check(index.size() == 2, message + " leaves size unchanged");
    const auto after = index.LookupTail(5, 0, {9, 1});
    Check(before && after &&
              before->prepared_ancestor_id == after->prepared_ancestor_id &&
              SamePose(before->tail_basis_at_birth.graph_pose,
                       after->tail_basis_at_birth.graph_pose),
          message + " preserves known lookup and cached pose");
  };
  preserve([&] { index.AddRoot(root); }, "repeated root rejected");
  preserve([&] { index.Append(6, Basis(99, 1, IdentityPose()), edge); },
           "unknown parent rejected");
  preserve([&] { index.Append(5, child, edge); }, "duplicate ID rejected");
  preserve([&] { index.Append(4, child, edge); }, "backward ID rejected");
  preserve([&] { index.Append(6, Basis(5, 1, IdentityPose(), 10), edge); },
           "wrong parent session rejected");
  preserve([&] { index.Append(6, Basis(5, 0, IdentityPose()), edge); },
           "current parent basis predating birth is rejected");
  preserve([&] { index.Append(6, root, edge); },
           "decreasing global epoch rejected");
  auto nonfinite = IdentityPose();
  nonfinite.translation.x() = std::numeric_limits<double>::infinity();
  preserve([&] { index.Append(6, child, nonfinite); },
           "nonfinite edge rejected");
  auto reflection = IdentityPose();
  reflection.rotation(0, 0) = -1;
  preserve([&] { index.Append(6, child, reflection); },
           "reflection edge rejected");
  auto bad_basis = child;
  bad_basis.graph_pose.rotation(0, 0) =
      std::numeric_limits<double>::quiet_NaN();
  preserve([&] { index.Append(6, bad_basis, edge); },
           "nonfinite current parent basis rejected");
  auto wrong_id = child;
  wrong_id.anchor_id = 7;
  preserve([&] { index.Append(6, wrong_id, edge); },
           "missing actual parent ID rejected");
  preserve([&] { index.Append(-1, child, edge); },
           "negative child ID rejected");
  TailAnchorIndex bad_root;
  ExpectInvalid([&] { bad_root.AddRoot(Basis(-1, 0, IdentityPose())); },
                "negative root ID rejected");
  Check(bad_root.size() == 0, "negative root ID leaves index empty");
  ExpectInvalid([&] { bad_root.AddRoot(Basis(0, 0, IdentityPose(), 0)); },
                "zero root session rejected");
  Check(bad_root.size() == 0, "invalid root leaves index empty");
  auto invalid_root = IdentityPose();
  invalid_root.rotation(0, 0) = std::numeric_limits<double>::infinity();
  ExpectInvalid([&] { bad_root.AddRoot(Basis(0, 0, invalid_root)); },
                "invalid root pose rejected");
  Check(bad_root.size() == 0, "invalid root pose leaves index empty");
}

}  // namespace

int main() {
  try {
    SequentialPoseAndInheritedCorrection();
    BranchAndSparseNearestAncestor();
    EpochCoverageAndQueryValidation();
    LongChainProbeBound();
    RejectedOperationsPreserveState();
    std::cout << "tail anchor index tests passed\n";
  } catch (const std::exception& error) {
    std::cerr << "tail anchor index test failed: " << error.what() << '\n';
    return 1;
  }
  return 0;
}
