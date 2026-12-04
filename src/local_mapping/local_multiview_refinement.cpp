#include "extras/vslam_keyframe_localization/local_multiview_refinement.h"

#include <Eigen/Cholesky>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "extras/vslam_keyframe_localization/bundle_solver_internal.h"
#include "extras/vslam_keyframe_localization/keyframe_neighborhood.h"
#include "extras/vslam_keyframe_localization/local_mapping_backend.h"

namespace keyframe {
namespace {
constexpr size_t kHistoricalCandidates = 8, kSelectedHistory = 4;
constexpr size_t kNeighborhoodScans = 4096, kObservationScans = 24000;
constexpr size_t kPointVisits = 128, kPointFits = 32, kObserverLimit = 24;

struct View {
  const StereoFrame* frame;
  const Observation* observation;
  std::unique_ptr<ceres::CostFunction> cost;
  Variables pose;
  bool initially_inlier, fit;
};

bool Evaluate(const std::vector<View>& views,
              const StereoFactorFactory& factory, const Vector3& point,
              double& objective, Matrix3* hessian = nullptr,
              Vector3* gradient = nullptr) {
  objective = 0;
  if (hessian) {
    hessian->setZero();
    gradient->setZero();
  }
  for (const auto& view : views) {
    const Landmark landmark{point};
    const bool valid =
        view.initially_inlier
            ? factory.Inlier(view.frame->pose, *view.observation, landmark, 3.5)
            : factory.Valid(view.frame->pose, *view.observation, landmark);
    if (!valid) return false;
    std::array<double, 4> residual{};
    std::array<double, 12> derivative{};
    const double* parameters[] = {view.pose.data.data(), point.data()};
    double* jacobians[] = {nullptr, derivative.data()};
    const bool linearize = hessian && view.fit;
    if (!view.cost->Evaluate(parameters, residual.data(),
                             linearize ? jacobians : nullptr))
      return false;
    const int count = view.cost->num_residuals();
    const Eigen::Map<const Eigen::VectorXd> r(residual.data(), count);
    const double squared = r.squaredNorm();
    if (!std::isfinite(squared)) return false;
    // The same unit Huber transition used by local BA, on whitened pixels.
    const double norm = std::sqrt(squared);
    objective += norm <= 1 ? squared : 2 * norm - 1;
    if (!linearize) continue;
    using Rows = Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>;
    const Eigen::Map<const Rows> j(derivative.data(), count, 3);
    if (!j.allFinite()) return false;
    const double weight = norm <= 1 ? 1 : 1 / norm;
    hessian->noalias() += weight * j.transpose() * j;
    gradient->noalias() += weight * j.transpose() * r;
  }
  return std::isfinite(objective);
}

std::optional<Vector3> Refit(const std::vector<View>& views,
                             const StereoFactorFactory& factory,
                             const Vector3& initial, double move_limit) {
  Vector3 position = initial;
  bool moved = false;
  for (int iteration = 0; iteration < 5; ++iteration) {
    Matrix3 hessian;
    Vector3 gradient;
    double objective;
    if (!Evaluate(views, factory, position, objective, &hessian, &gradient))
      break;
    const Eigen::LDLT<Matrix3> factor(hessian);
    const auto diagonal = factor.vectorD();
    if (factor.info() != Eigen::Success || !factor.isPositive() ||
        !diagonal.allFinite() || !(diagonal.maxCoeff() > 0) ||
        diagonal.minCoeff() <= 1e-7 * diagonal.maxCoeff())
      break;
    const Vector3 step = factor.solve(-gradient);
    if (!step.allFinite() || step.squaredNorm() <= 1e-14) break;
    bool accepted = false;
    for (double scale = 1; scale >= .125; scale *= .5) {
      const Vector3 proposed = position + scale * step;
      double cost;
      if ((proposed - initial).norm() > move_limit ||
          !Evaluate(views, factory, proposed, cost) ||
          !(cost + 1e-9 < objective))
        continue;
      position = proposed;
      moved = accepted = true;
      break;
    }
    if (!accepted) break;
  }
  if (!moved) return {};
  return position;
}
}  // namespace

LocalMultiviewStatistics LocalMappingBackend::RefineLocalLandmarks(
    const LocalMapToken& source, size_t cursor) {
  CheckAvailable();
  LocalMultiviewStatistics stats;
  stats.next_cursor = cursor;
  if (pending_ || source.reference_frame != token_.reference_frame ||
      source.reference_timestamp != token_.reference_timestamp ||
      source.revision != token_.revision ||
      !AcceptMapFeedback(
          {source, source.reference_frame, source.reference_timestamp}, token_,
          {frames_, points_, keyframes_}, nullptr))
    throw std::invalid_argument("Stale multiview refinement source");
  if (keyframes_.size() < 2 || keyframes_.back() != token_.reference_frame)
    return stats;
  const auto& current = frames_.back();
  if (current.observations.empty()) return stats;

  const auto start =
      keyframes_.end() - std::min(keyframes_.size(), kHistoricalCandidates + 1);
  std::vector<const StereoFrame*> candidates;
  for (auto it = start; it != keyframes_.end() - 1; ++it)
    candidates.push_back(&frames_[*it]);
  stats.candidate_frames = candidates.size();
  std::unordered_set<int> observed;
  const size_t count = current.observations.size(), offset = cursor % count;
  const size_t point_visits = std::min(count, kPointVisits);
  for (size_t i = 0; i < point_visits; ++i)
    observed.insert(current.observations[(offset + i) % count].point);
  const auto center = current.pose.Center();
  auto neighborhood = RankKeyframeNeighborhood(
      candidates, kNeighborhoodScans, LocalBaNeighborhood::kCovisibility,
      [&](int id) -> std::optional<NeighborhoodReference> {
        if (!observed.count(id)) return {};
        return NeighborhoodReference{id, points_[id].position, center};
      },
      true);
  stats.neighborhood_scans = neighborhood.scanned_observations;
  stats.budget_exhausted = neighborhood.scan_truncated;
  auto& selected = neighborhood.ranked_ids;
  if (selected.empty()) {
    stats.next_cursor = cursor + point_visits;
    stats.budget_exhausted |= point_visits < count;
    return stats;
  }
  if (selected.size() > kSelectedHistory) selected.resize(kSelectedHistory);
  const int earliest = *std::min_element(selected.begin(), selected.end());
  selected.push_back(current.id);

  ObservationReadView read(observation_root_, &observations_);
  // Neighboring points often have the same observer frames. Scan each of
  // those frames once and only retain lookups for the current shortlist.
  std::unordered_map<int, std::unordered_map<int, const Observation*>>
      frame_observations;
  std::vector<std::pair<int, Vector3>> patch;
  std::unordered_set<int> visited;
  size_t visits = 0;
  for (; visits < point_visits && stats.candidates < kPointFits; ++visits) {
    const int id = current.observations[(offset + visits) % count].point;
    if (landmarks_.retired_[id] || !visited.insert(id).second) continue;
    const auto observers = read.BoundedRawObservers(id, kObserverLimit);
    if (!observers || observers->size() < 3) continue;

    const auto original = points_[id];
    std::vector<View> views;
    size_t fit_count = 0, fit_keyframes = 0;
    for (int observer : *observers) {
      const auto& frame = frames_[observer];
      auto cached = frame_observations.find(observer);
      if (cached == frame_observations.end()) {
        if (frame.observations.size() >
            kObservationScans - stats.observation_scans) {
          stats.budget_exhausted = true;
          break;
        }
        auto& lookup = frame_observations[observer];
        stats.observation_scans += frame.observations.size();
        for (const auto& observation : frame.observations) {
          if (!observed.count(observation.point)) continue;
          const auto link = lookup.try_emplace(observation.point, &observation);
          if (!link.second) link.first->second = nullptr;
        }
        cached = frame_observations.find(observer);
      }
      const auto entry = cached->second.find(id);
      if (entry == cached->second.end() || !entry->second ||
          !factory_->Valid(frame.pose, *entry->second, original))
        break;
      const auto* match = entry->second;
      const bool inlier = factory_->Inlier(frame.pose, *match, original, 3.5);
      const bool recent = frame.keyframe
                              ? std::find(selected.begin(), selected.end(),
                                          observer) != selected.end()
                              : observer >= earliest;
      const bool fit = recent && inlier;
      fit_count += fit;
      fit_keyframes += fit && frame.keyframe;
      views.push_back({&frame, match, factory_->MakeCost(*match),
                       Variables(frame.pose), inlier, fit});
    }
    if (views.size() != observers->size() || fit_count < 3 || fit_keyframes < 2)
      continue;
    ++stats.candidates;
    const double move_limit =
        std::min(.15, .05 * (original.position - center).norm());
    const auto refined = Refit(views, *factory_, original.position, move_limit);
    if (refined) patch.emplace_back(id, *refined);
  }
  stats.next_cursor = cursor + visits;
  stats.budget_exhausted |= visits < count;
  if (patch.empty()) return stats;
  for (const auto& [point, position] : patch)
    points_[point].position = position;
  stats.refined = patch.size();
  Advance(true);
  return stats;
}
}  // namespace keyframe
