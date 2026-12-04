#include "extras/vslam_keyframe_localization/final_loop_refinement.h"

#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <locale>
#include <optional>
#include <set>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/euroc_pipeline_finish.h"
#include "extras/vslam_keyframe_localization/final_loop_detection.h"
#include "extras/vslam_keyframe_localization/final_loop_optimization.h"
#include "extras/vslam_keyframe_localization/runtime_data.h"
#include "extras/vslam_keyframe_localization/stereo_graph_correction.h"

namespace keyframe {
namespace {
using Clock = std::chrono::steady_clock;
constexpr double kFinalSolveBudgetMs = 12000.0;

double ElapsedMs(Clock::time_point start) {
  return std::chrono::duration<double, std::milli>(Clock::now() - start)
      .count();
}

void CaptureGraphCandidate(const EurocPipelineFinishContext& c,
                           const std::vector<CameraPose>& keyframe_poses) {
  if (!c.diagnostics || keyframe_poses.empty()) return;
  const auto map = c.backend.Read();
  auto frames = map.frames;
  auto points = map.points;
  const auto graph =
      PrepareStereoGraphGeometry(map.keyframes, keyframe_poses, frames, points,
                                 c.backend.ArchivedLandmarkHosts());
  InstallStereoGraphGeometry(graph, frames, points);
  c.diagnostics->CaptureStage("final_loop_graph_candidate", true, frames,
                              points, c.session, *c.geometry, *c.noise);
}

std::optional<std::vector<StereoFrame>> ReadArchivedEndpoints(
    LocalMappingBackend& backend,
    const std::vector<LoopGeometryResult>& loops) {
  const auto map = backend.Read();
  std::set<int> ids;
  for (const auto& loop : loops) {
    ids.insert(loop.reference);
    ids.insert(loop.current);
  }
  std::vector<StereoFrame> recovered;
  for (int id : ids) {
    try {
      if (auto observations = backend.LoadLoopArchiveEvidence(id)) {
        auto frame = map.frames.at(id);
        frame.observations = std::move(*observations);
        recovered.push_back(std::move(frame));
      }
    } catch (const std::runtime_error&) {
      return std::nullopt;
    }
  }
  return recovered;
}

void PublishFinalLoopEvents(const EurocPipelineFinishContext& c,
                            const FinalLoopDetectionResult& detection,
                            const std::vector<StereoFrame>& before) {
  if (!c.async_event_handler) return;
  const auto map = c.backend.Read();
  for (const auto& loop : detection.new_loops) {
    LoopEvent event;
    event.reference = loop.reference;
    event.current = loop.current;
    event.stage = "final_loop_committed";
    event.reason = "accepted";
    event.matches = loop.matches;
    event.inliers = loop.inliers;
    event.constraint = loop.constraint;
    event.accepted = true;
    event.match_pixels = loop.match_pixels;
    const auto& old_pose = before.at(loop.current).pose;
    const auto& new_pose = map.frames.at(loop.current).pose;
    event.correction_m = (old_pose.Center() - new_pose.Center()).norm();
    event.correction_rad = std::abs(
        Eigen::AngleAxisd(old_pose.rotation.transpose() * new_pose.rotation)
            .angle());
    c.async_event_handler(event);
  }
}

void WriteReport(const EurocPipelineFinishContext& c,
                 const FinalLoopDetectionResult& detection,
                 const FinalLoopOptimizationResult& solution,
                 const LocalMapToken& source, bool committed,
                 double detection_ms, double solve_ms) {
  std::ofstream report(c.output / "final_loop_refinement.json");
  if (!report) throw std::runtime_error("Cannot write final loop report");
  report.imbue(std::locale::classic());
  report << std::setprecision(16)
         << "{\"source_map_revision\":" << source.revision
         << ",\"map_revision\":" << c.backend.CurrentToken().revision
         << ",\"keyframes_queried\":" << detection.keyframes_queried
         << ",\"candidate_pairs\":" << detection.candidate_pairs
         << ",\"duplicate_pairs\":" << detection.duplicate_pairs
         << ",\"geometry_checks\":" << detection.geometry_checks
         << ",\"revisit_groups\":" << detection.revisit_groups
         << ",\"geometry_budget_groups\":" << detection.geometry_budget_groups
         << ",\"unsupported_pairs\":" << detection.unsupported_pairs
         << ",\"unavailable_keyframes\":" << detection.unavailable_keyframes
         << ",\"new_loops\":" << detection.new_loops.size()
         << ",\"solve_attempted\":"
         << (detection.new_loops.empty() ? "false" : "true")
         << ",\"committed\":" << (committed ? "true" : "false")
         << ",\"reason\":" << std::quoted(solution.reason)
         << ",\"optimized_points\":" << solution.optimized_points
         << ",\"updated_points\":" << solution.updated_points
         << ",\"merged_points\":" << solution.merged_points
         << ",\"cross_loop_points\":" << solution.cross_loop_points
         << ",\"pixel_observations\":" << solution.pixel_observations
         << ",\"validation_observations\":" << solution.validation_observations
         << ",\"detection_ms\":" << detection_ms << ",\"solve_ms\":" << solve_ms
         << ",\"solve_budget_ms\":" << kFinalSolveBudgetMs
         << ",\"initial_whitened_rmse\":";
  if (std::isfinite(solution.initial_pixel_rmse))
    report << solution.initial_pixel_rmse;
  else
    report << "null";
  report << ",\"final_whitened_rmse\":";
  if (std::isfinite(solution.final_pixel_rmse))
    report << solution.final_pixel_rmse;
  else
    report << "null";
  report << ",\"loop_pairs\":[";
  const auto* separator = "";
  for (const auto& loop : detection.new_loops) {
    report << separator << "{\"reference\":" << loop.reference
           << ",\"current\":" << loop.current << ",\"inliers\":" << loop.inliers
           << ",\"reference_timestamp\":" << loop.constraint.reference_timestamp
           << ",\"current_timestamp\":" << loop.constraint.current_timestamp
           << ",\"committed\":" << (committed ? "true" : "false")
           << ",\"translation\":[";
    const auto& pose = loop.current_from_reference;
    for (int i = 0; i < 3; ++i) report << (i ? "," : "") << pose.translation[i];
    report << "],\"rotation_row_major\":[";
    for (int i = 0; i < 9; ++i)
      report << (i ? "," : "") << pose.rotation(i / 3, i % 3);
    report << "],\"information_diagonal\":[";
    for (int i = 0; i < 6; ++i)
      report << (i ? "," : "") << loop.constraint.information_diagonal[i];
    report << "]}";
    separator = ",";
  }
  report << "]}\n";
  report.close();
  if (!report) throw std::runtime_error("Cannot finish final loop report");
}
}  // namespace

bool RefineFinalLoopMap(const EurocPipelineFinishContext& c) {
  if (!c.async_session || !c.async_session->HasDetectionBackend() ||
      c.config.photometric_bundle || c.config.inertial_adjustment) {
    if (c.hooks.final_loop_comparison)
      c.hooks.final_loop_comparison(FinalLoopStatus::kUnavailable, {}, {});
    return false;
  }
  const auto& checkpoint = c.hooks.optimization_checkpoint
                               ? c.hooks.optimization_checkpoint
                               : c.hooks.cancel_checkpoint;
  const auto source = c.backend.CurrentToken();
  std::cout << "Final loop scan: " << c.backend.Read().keyframes.size()
            << " keyframes" << std::endl;
  if (c.hooks.stage)
    c.hooks.stage("final_loop_detection", 0,
                  2 * static_cast<int>(c.backend.Read().keyframes.size()));
  const auto started = Clock::now();
  const auto detection = DetectFinalLoops(
      c.reader, c.backend, *c.async_session, c.config, checkpoint,
      [&](int completed, int total) {
        if (c.hooks.stage && (completed % 32 == 0 || completed == total))
          c.hooks.stage("final_loop_detection", completed, total);
        if (!c.hooks.stage && completed == total / 2)
          std::cout << "Final loop scan: vocabulary pass complete" << std::endl;
      });
  const double detection_ms = ElapsedMs(started);
  FinalLoopOptimizationResult solution;
  solution.reason = "no_new_loop";
  double solve_ms = 0;
  bool committed = false;
  if (!detection.new_loops.empty()) {
    if (c.hooks.stage) c.hooks.stage("final_loop_optimization", 0, 1);
    const auto solve_started = Clock::now();
    if (const auto archived =
            ReadArchivedEndpoints(c.backend, detection.new_loops)) {
      solution = OptimizeFinalLoops(
          c.backend.Read(), c.backend.FactorFactory(),
          c.async_session->fusion(), c.async_session->FinalGraphEdges(),
          detection.new_loops, checkpoint, kFinalSolveBudgetMs,
          c.backend.ArchivedLandmarkHosts(),
          c.backend.ArchivedObservationPoints(), *archived);
    } else {
      solution.reason = "archived_loop_evidence_unavailable";
    }
    solve_ms = ElapsedMs(solve_started);
    CaptureGraphCandidate(c, solution.graph_only_poses);
    if (solution.usable) {
      auto relocalizer_poses = c.relocalizer.PreparePoses(solution.frames);
      solution.fusion.Synchronize(solution.points);
      if (checkpoint) checkpoint();
      committed = c.backend.CommitGlobalCorrection(source, solution.frames,
                                                   solution.points);
      if (committed) {
        c.async_session->CommitFinalLoopFusion(solution.fusion);
        c.relocalizer.CommitPoses(relocalizer_poses);
        if (c.hooks.final_loop_comparison)
          c.hooks.final_loop_comparison(FinalLoopStatus::kCommitted,
                                        solution.frames,
                                        c.backend.Read().frames);
        PublishFinalLoopEvents(c, detection, solution.frames);
        if (c.diagnostics) {
          const auto map = c.backend.Read();
          c.diagnostics->CaptureStage("post_final_loop", true, map.frames,
                                      map.points, c.session, *c.geometry,
                                      *c.noise);
        }
      } else {
        solution.reason = "map_commit_rejected";
      }
    }
  }
  if (!committed && c.hooks.final_loop_comparison)
    c.hooks.final_loop_comparison(detection.new_loops.empty()
                                      ? FinalLoopStatus::kNoNewLoop
                                      : FinalLoopStatus::kRejected,
                                  {}, {});
  WriteReport(c, detection, solution, source, committed, detection_ms,
              solve_ms);
  return committed;
}
}  // namespace keyframe
