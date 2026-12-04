#include <algorithm>
#include <iostream>

#include "extras/vslam_keyframe_localization/local_landmark_fusion.h"
#include "extras/vslam_keyframe_localization/local_map_snapshot.h"
#include "keyframe_landmark_origins_fixture.h"

namespace {
using namespace keyframe;
using origins_test::Check;
using origins_test::Reject;

void Append(origins_test::Fixture& fixture, LocalMappingBackend& owner,
            int extra = -1, bool inconsistent = false) {
  auto p = fixture.Proposal(owner);
  if (extra >= 0) {
    const auto& prior = owner.Read().frames[extra / 30].observations;
    const auto it =
        std::find_if(prior.begin(), prior.end(),
                     [&](const auto& o) { return o.point == extra; });
    Check(it != prior.end(), "fixture lost source point");
    auto observation = *it;
    observation.binding.reset();
    if (inconsistent) observation.pixel.y += 35;
    p.frame.observations.push_back(observation);
  }
  owner.Process(*owner.Admit(std::move(p)).ticket);
}

void CheckFusion(bool raw, bool conflict, bool inconsistent,
                 bool loop = false) {
  origins_test::Fixture f(raw);
  LocalMappingBackend owner(f.camera, f.config, f.session, f.factory, loop);
  Append(f, owner);
  Append(f, owner, 0);
  Append(f, owner, conflict ? 0 : -1);
  Append(f, owner, 60, inconsistent);
  const auto before = owner.CurrentToken();
  const auto old_observations = owner.Observations(3);
  const auto old_origins = owner.LandmarkOrigins();
  SnapshotRequirements request;
  request.point_ids = {0, 60};
  const auto before_snapshot =
      owner.CaptureSnapshot(request, f.config.tracking_budget);
  if (!conflict && !inconsistent && !loop) {
    const auto proposals =
        ProposeLocalLandmarkFusion(owner.Read(), owner.LocalLandmarkAliases());
    Check(std::find(proposals.pairs.begin(), proposals.pairs.end(),
                    std::make_pair(0, 60)) != proposals.pairs.end(),
          "bounded proposal missed nearby independently observed pair");
  }
  const auto stage = owner.CommitLocalLandmarkFusion(before, {{0, 60}});
  if (conflict || inconsistent || loop) {
    Check(stage == 0 && !owner.LocalLandmarkAliases() &&
              owner.CurrentToken().revision == before.revision,
          "invalid merge changed the owner");
    return;
  }
  Check(stage == 1 && owner.LocalLandmarkAliases()->Canonical(60) == 0 &&
            owner.Observers(60).empty() &&
            owner.Observers(0) == std::vector<int>({0, 1, 2, 3}) &&
            owner.KeyframeSupport(0) == 4 && owner.Read().points.size() == 120,
        "accepted merge failed to update aliases and exact reverse postings");
  auto expected = old_observations.at(0);
  expected.point = 0;
  Check(
      old_observations.at(0).point == 60 &&
          origins_test::SameObservation(owner.Observations(3).at(0), expected),
      "fusion changed source measurements or invalidated old snapshot");
  Check(owner.CurrentToken().geometry_generation ==
            before.geometry_generation + 1,
        "fusion did not invalidate old geometry");
  Reject([&] { owner.CommitLocalLandmarkFusion(before, {{0, 60}}); });
  const auto after = owner.CurrentToken();
  Check(owner.CommitLocalLandmarkFusion(after, {{60, 0}}) == 0 &&
            owner.CurrentToken().revision == after.revision,
        "repeat canonical pair was not a no-op");
  const auto after_snapshot =
      owner.CaptureSnapshot(request, f.config.tracking_budget);
  Check(before_snapshot->CanonicalPoint(60) == 60 &&
            after_snapshot->CanonicalPoint(60) == 0,
        "new snapshot did not resolve old cache ID or mutated old snapshot");
  origins_test::SameOrigins(old_origins, owner.LandmarkOrigins());
  origins_test::Consistent(owner, 120, 4);
  const auto proposal =
      ProposeLocalLandmarkFusion(owner.Read(), owner.LocalLandmarkAliases());
  Check(proposal.candidate_frames <= 8 && proposal.neighborhood_scans <= 2048 &&
            proposal.pair_checks <= 4096 && proposal.pairs.size() <= 16,
        "fusion proposal exceeded work cap");
}
}  // namespace

int main() {
  try {
    CheckFusion(false, false, false);
    CheckFusion(true, false, false);
    CheckFusion(false, true, false);
    CheckFusion(true, false, true);
    CheckFusion(false, false, false, true);
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
