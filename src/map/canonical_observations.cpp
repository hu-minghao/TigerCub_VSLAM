#include "extras/vslam_keyframe_localization/canonical_observations.h"

#include <algorithm>
#include <iterator>
#include <set>
#include <stdexcept>
#include <utility>

#include "extras/vslam_keyframe_localization/indexed_fusion_internal.h"

namespace keyframe {
CanonicalObservationRange::CanonicalObservationRange(
    ObservationRange raw, std::shared_ptr<const AliasRevision> aliases,
    std::vector<size_t> ordinals)
    : raw_(std::move(raw)),
      aliases_(std::move(aliases)),
      ordinals_(std::move(ordinals)) {}

ObservationFrameInfo CanonicalObservationRange::info() const noexcept {
  return raw_.info();
}

size_t CanonicalObservationRange::size() const noexcept {
  return ordinals_.size();
}

Observation CanonicalObservationRange::at(size_t ordinal) const {
  Observation observation = raw_.at(ordinals_.at(ordinal));
  observation.point = aliases_->Canonical(observation.point);
  return observation;
}

CanonicalObservationReadView::CanonicalObservationReadView(
    ObservationReadView raw, std::shared_ptr<const AliasRevision> aliases,
    uint64_t barrier_seq)
    : raw_(std::move(raw)),
      aliases_(std::move(aliases)),
      barrier_seq_(barrier_seq) {
  if (aliases_ == nullptr) {
    throw std::invalid_argument("canonical observation aliases are null");
  }
  const uint64_t session = raw_.session();
  if (session == 0 || aliases_->epoch().session != session) {
    throw std::invalid_argument(
        "canonical observations and aliases belong to different sessions");
  }
}

CanonicalObservationReadView CanonicalObservationReadView::ForAcceptedFusion(
    ObservationReadView raw, const IndexedFusionResult& accepted) {
  return CanonicalObservationReadView(std::move(raw), accepted.impl_->aliases,
                                      accepted.commit_seq());
}

MapCoordinateEpoch CanonicalObservationReadView::epoch() const noexcept {
  return aliases_->epoch();
}

uint64_t CanonicalObservationReadView::barrier_seq() const noexcept {
  return barrier_seq_;
}

CanonicalObservationRange CanonicalObservationReadView::Observations(
    int frame_id) const {
  ObservationRange raw = raw_.RawObservations(frame_id);
  std::vector<size_t> ordinals;
  ordinals.reserve(raw.size());
  if (raw.info().last_seq > barrier_seq_) {
    for (size_t i = 0; i < raw.size(); ++i) ordinals.push_back(i);
  } else {
    std::set<int> seen;
    for (size_t i = 0; i < raw.size(); ++i) {
      if (seen.insert(aliases_->Canonical(raw.at(i).point)).second)
        ordinals.push_back(i);
    }
  }
  return CanonicalObservationRange(std::move(raw), aliases_,
                                   std::move(ordinals));
}

std::vector<int> CanonicalObservationReadView::Observers(int point_id) const {
  if (point_id < 0) {
    throw std::invalid_argument("canonical observation point is negative");
  }
  std::vector<int> members = aliases_->Members(point_id);
  std::vector<int> observers;
  for (const int member : members) {
    const std::vector<int> raw_observers = raw_.RawObservers(member);
    std::vector<int> combined;
    combined.reserve(observers.size() + raw_observers.size());
    std::set_union(observers.begin(), observers.end(), raw_observers.begin(),
                   raw_observers.end(), std::back_inserter(combined));
    observers = std::move(combined);
  }
  return observers;
}

std::optional<int> CanonicalObservationReadView::FirstKeyframeObserver(
    int point_id) const {
  const std::vector<int> observers = Observers(point_id);
  for (const int frame_id : observers) {
    if (raw_.RawObservations(frame_id).info().keyframe) return frame_id;
  }
  return std::nullopt;
}

FusionObservationLookup MakeIndexedFusionObservationLookup(
    ObservationReadView raw) {
  raw.session();
  return {[raw](int point_id) { return raw.RawObservers(point_id); },
          [raw](int frame_id) { return raw.RawObservations(frame_id).info(); }};
}
}  // namespace keyframe
