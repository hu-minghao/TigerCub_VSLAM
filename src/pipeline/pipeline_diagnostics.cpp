#include "extras/vslam_keyframe_localization/pipeline_diagnostics.h"

#include <iomanip>
#include <locale>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/trajectory_output.h"
namespace keyframe {
namespace {
double Milliseconds(PipelineDiagnostics::Clock::time_point a,
                    PipelineDiagnostics::Clock::time_point b) {
  return std::chrono::duration<double, std::milli>(a - b).count();
}
}  // namespace
PipelineDiagnostics::PipelineDiagnostics(const std::filesystem::path& output,
                                         const Matrix3& rectification,
                                         Clock::time_point origin)
    : output_(output), rectification_(rectification), origin_(origin) {}
void PipelineDiagnostics::BeginFrame(Clock::time_point started,
                                     double before_frame_wait_ms) {
  frame_started_ = started;
  before_frame_wait_ms_ = before_frame_wait_ms;
  if (publication_.is_open()) return;
  std::filesystem::create_directories(output_);
  csv_.open(output_ / "early_tracking.csv");
  tum_.open(output_ / "early_tracking.tum");
  publication_.open(output_ / "publication.csv");
  if (!csv_ || !tum_ || !publication_)
    throw std::runtime_error("Cannot write pipeline diagnostics");
  for (auto* stream : {&csv_, &tum_, &publication_}) {
    stream->imbue(std::locale::classic());
    *stream << std::setprecision(16);
  }
  csv_ << "timestamp_ns,tx,ty,tz,qx,qy,qz,qw,valid,keyframe,status,"
          "observations\n";
  publication_ << "frame,timestamp_ns,pose_valid,publish_elapsed_ms,"
                  "compute_to_publish_ms,publish_interval_ms,"
                  "before_frame_wait_ms\n";
}
void PipelineDiagnostics::Record(const TrackingResult& result) {
  const auto now = Clock::now();
  auto row = CaptureTrajectoryPoseRow(result.frame);
  row.valid = result.pose_valid;
  WriteTrajectoryRow(csv_, tum_, row, rectification_);
  publication_ << result.frame.id << ',' << result.frame.timestamp << ','
               << result.pose_valid << ',' << Milliseconds(now, origin_) << ','
               << Milliseconds(now, frame_started_) << ',';
  if (previous_publication_)
    publication_ << Milliseconds(now, *previous_publication_);
  publication_ << ',' << before_frame_wait_ms_ << '\n';
  csv_.flush();
  tum_.flush();
  publication_.flush();
  if (!csv_ || !tum_ || !publication_)
    throw std::runtime_error("Cannot finish pipeline diagnostics");
  previous_publication_ = now;
}
void PipelineDiagnostics::CaptureStage(
    const std::string& stage, bool operation_enabled,
    const std::vector<StereoFrame>& frames, const std::vector<Landmark>& points,
    SessionId session, const StereoObservationGeometry& geometry,
    const ObservationNoise& noise) const {
  const auto directory = output_ / "optimization_stages" / stage;
  WriteTrajectoryFiles(directory, "trajectory.csv", "trajectory.tum", frames,
                       rectification_);
  std::ofstream metadata(directory / "stage.json");
  metadata.imbue(std::locale::classic());
  metadata << "{\"stage\":\"" << stage
           << "\",\"completed\":false,\"diagnostic_snapshot\":true,"
              "\"operation_enabled\":"
           << (operation_enabled ? "true" : "false")
           << ",\"session_id\":" << session
           << ",\"source_calibration_fingerprint\":\""
           << geometry.physicalModel()->fingerprint()
           << "\",\"working_calibration_fingerprint\":\""
           << geometry.workingModel()->fingerprint()
           << "\",\"noise_version\":\"" << noise.version()
           << "\",\"frames\":" << frames.size()
           << ",\"landmarks\":" << points.size() << "}\n";
  metadata.flush();
  if (!metadata) throw std::runtime_error("Cannot write diagnostic stage");
}
}  // namespace keyframe
