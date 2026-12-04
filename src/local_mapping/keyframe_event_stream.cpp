#include "extras/vslam_keyframe_localization/keyframe_event_stream.h"

#include <stdexcept>
#include <utility>

namespace keyframe {
namespace {
std::string Csv(const std::string& value) {
  std::string result = "\"";
  for (char c : value) {
    if (c == '"') result += '"';
    result += c;
  }
  return result + '"';
}
const char* Stage(KeyframeStage stage) {
  switch (stage) {
    case KeyframeStage::kProposed:
      return "proposed";
    case KeyframeStage::kAccepted:
      return "accepted";
    case KeyframeStage::kProcessed:
      return "processed";
    case KeyframeStage::kCancelled:
      return "cancelled";
    case KeyframeStage::kRejected:
      return "rejected";
    case KeyframeStage::kDeferred:
      return "deferred";
    case KeyframeStage::kRetryRequired:
      return "retry_required";
  }
  throw std::logic_error("Unknown keyframe stage");
}
}  // namespace
KeyframeEventStream::KeyframeEventStream(
    LocalMappingBackend& backend, const std::filesystem::path& output,
    std::function<void(const KeyframeEvent&)> consumer)
    : backend_(backend),
      csv_(output / "keyframe_events.csv"),
      feedback_csv_(output / "map_feedback_events.csv"),
      consumer_(std::move(consumer)) {
  if (!csv_ || !feedback_csv_)
    throw std::runtime_error("Cannot write keyframe lifecycle events");
  csv_ << "owner,serial,frame,timestamp_ns,source_session,source_revision,"
          "source_geometry_generation,"
          "source_reference_frame,source_reference_timestamp_ns,calibration_"
          "version,noise_version,reasons,stage,reason\n";
  feedback_csv_ << "source_session,source_revision,source_geometry_generation,"
                   "source_reference_frame,source_reference_timestamp_ns,"
                   "calibration_version,"
                   "noise_version,reference_frame,reference_timestamp_ns,"
                   "status,geometry_changed,reason\n";
}
KeyframeEventStream::~KeyframeEventStream() noexcept {
  try {
    CancelPending("Pipeline scope exited");
  } catch (...) {
  }
}
void KeyframeEventStream::CancelPending(const std::string& reason) {
  backend_.CancelPending(reason);
  Flush();
}
void KeyframeEventStream::Flush() {
  const auto events = backend_.TakeEvents();
  for (const auto& event : backend_.TakeFeedbackEvents()) {
    const auto& source = event.tag.source;
    feedback_csv_ << source.session << ',' << source.revision << ','
                  << source.geometry_generation << ',' << source.reference_frame
                  << ',' << source.reference_timestamp << ','
                  << Csv(source.calibration_version) << ','
                  << Csv(source.noise_version) << ','
                  << event.tag.reference_frame << ','
                  << event.tag.reference_timestamp << ','
                  << (event.applied ? "applied" : "stale_rejected") << ','
                  << event.geometry_changed << ',' << Csv(event.reason) << '\n';
  }
  feedback_csv_.flush();
  if (!feedback_csv_)
    throw std::runtime_error("Cannot finish map feedback events");
  for (const auto& event : events) {
    const auto& source = event.source;
    csv_ << event.ticket.owner << ',' << event.ticket.serial << ','
         << event.frame << ',' << event.timestamp << ',' << source.session
         << ',' << source.revision << ',' << source.geometry_generation << ','
         << source.reference_frame << ',' << source.reference_timestamp << ','
         << Csv(source.calibration_version) << ',' << Csv(source.noise_version)
         << ',' << event.reasons << ',' << Stage(event.stage) << ','
         << Csv(event.reason) << '\n';
  }
  csv_.flush();
  if (!csv_)
    throw std::runtime_error("Cannot finish keyframe lifecycle events");
  try {
    if (consumer_)
      for (const auto& event : events) consumer_(event);
  } catch (...) {
    consumer_ = {};
    throw;
  }
}
}  // namespace keyframe
