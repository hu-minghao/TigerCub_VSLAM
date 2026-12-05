#include "tiger_vslam/runtime_controller.h"

#include <fstream>
#include <iomanip>
#include <stdexcept>

#include "tiger_vslam/map_export.h"
#include "tiger_vslam/runtime_cancellation.h"
#include "tiger_vslam/runtime_metrics.h"
#include "tiger_vslam/stereo_pipeline_config.h"

namespace keyframe {
namespace {
void WriteMetrics(const std::filesystem::path& output,
                  const RuntimeSnapshot& s) {
  std::ofstream stream(output / "runtime_evaluation.json");
  if (!stream) throw std::runtime_error("Cannot write runtime evaluation");
  stream << std::setprecision(16)
         << "{\"final\":true,\"frames\":" << s.trajectory.size()
         << ",\"expected_frames\":" << s.input_total
         << ",\"complete\":" << (s.total == s.input_total ? "true" : "false")
         << ",\"truth_covered_frames\":" << s.metrics.covered
         << ",\"rpe_interval_s\":" << kRuntimeRpeIntervalSeconds
         << ",\"pairs\":" << s.metrics.pairs << ",\"translation_rpe_cm\":";
  if (s.metrics.pairs)
    stream << s.metrics.translation_cm;
  else
    stream << "null";
  stream << ",\"rotation_rpe_deg\":";
  if (s.metrics.pairs)
    stream << s.metrics.rotation_deg;
  else
    stream << "null";
  stream << ",\"ate_cm\":";
  if (s.metrics.ate_valid)
    stream << s.metrics.ate_cm;
  else
    stream << "null";
  stream << "}\n";
}
}  // namespace
RuntimeController::RuntimeController(
    std::filesystem::path dataset, std::filesystem::path output,
    StereoConfig config, std::shared_ptr<const StereoSequence> sequence,
    LogLevel log_level, int pose_every)
    : dataset_(std::move(dataset)),
      output_(std::move(output)),
      config_(ValidateStereoPipelineConfig(config)),
      sequence_(std::move(sequence)),
      log_level_(log_level),
      pose_every_(pose_every),
      worker_(&RuntimeController::Worker, this) {}
RuntimeController::~RuntimeController() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_ = true;
  }
  wake_.notify_all();
  map_capture_done_cv_.notify_all();
  worker_.join();
}
void RuntimeController::Run() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    state_.paused = false;
    steps_ = 0;
    last_start_ = {};
  }
  wake_.notify_all();
}
void RuntimeController::Pause() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    state_.paused = true;
    steps_ = 0;
  }
  wake_.notify_all();
}
void RuntimeController::Step() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    state_.paused = true;
    ++steps_;
  }
  wake_.notify_all();
}
void RuntimeController::Restart() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    state_ = {true, false, state_.generation + 1, {}};
    steps_ = 0;
    restart_ = true;
    latest_.reset();
    map_bundle_.reset();
    frame_pause_ = false;
    map_capture_request_ = false;
    map_capture_done_ = false;
    map_capture_failure_ = nullptr;
    last_start_ = {};
  }
  wake_.notify_all();
  map_capture_done_cv_.notify_all();
}
bool RuntimeController::CanCaptureCurrentMap() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return !stop_ && !restart_ && !state_.finished && frame_pause_ &&
         state_.paused && latest_ != nullptr;
}
std::shared_ptr<const MapBundle> RuntimeController::RequestCurrentMap() {
  std::unique_lock<std::mutex> lock(mutex_);
  if (stop_ || restart_ || state_.finished || !frame_pause_ || !state_.paused ||
      !latest_)
    return nullptr;
  const int generation = state_.generation;
  map_capture_request_ = true;
  map_capture_failure_ = nullptr;
  map_capture_done_ = false;
  wake_.notify_all();
  map_capture_done_cv_.wait(lock, [&] {
    return map_capture_done_ || stop_ || state_.generation != generation ||
           state_.finished;
  });
  if (stop_ || state_.generation != generation || !map_capture_done_)
    return nullptr;
  map_capture_done_ = false;
  if (map_capture_failure_) {
    auto failure = map_capture_failure_;
    map_capture_failure_ = nullptr;
    std::rethrow_exception(failure);
  }
  return map_bundle_;
}
std::shared_ptr<const MapBundle> RuntimeController::CurrentMap() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return map_bundle_;
}
void RuntimeController::SetSpeed(double multiplier) {
  if (multiplier < 0) throw std::invalid_argument("Negative playback speed");
  {
    std::lock_guard<std::mutex> lock(mutex_);
    speed_ = multiplier;
    last_start_ = {};
  }
  wake_.notify_all();
}
std::shared_ptr<const RuntimeSnapshot> RuntimeController::Latest() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return latest_;
}
RuntimeControlState RuntimeController::State() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}
void RuntimeController::WaitFrame(const std::function<void()>& capture) {
  std::unique_lock<std::mutex> lock(mutex_);
  frame_pause_ = true;
  while (true) {
    if (map_capture_request_) {
      map_capture_request_ = false;
      lock.unlock();
      std::exception_ptr failure;
      try {
        if (capture) capture();
      } catch (...) {
        failure = std::current_exception();
      }
      lock.lock();
      map_capture_failure_ = failure;
      map_capture_done_ = true;
      map_capture_done_cv_.notify_all();
      continue;
    }
    if (stop_ || restart_) {
      frame_pause_ = false;
      throw Cancelled{};
    }
    if (state_.paused && steps_ == 0) {
      wake_.wait(lock);
      continue;
    }
    if (!state_.paused && speed_ > 0 &&
        last_start_.time_since_epoch().count()) {
      const auto deadline =
          last_start_ +
          std::chrono::duration_cast<std::chrono::steady_clock::duration>(
              std::chrono::duration<double>(period_ / speed_));
      if (std::chrono::steady_clock::now() < deadline) {
        wake_.wait_until(lock, deadline);
        continue;
      }
    }
    if (steps_ > 0) --steps_;
    last_start_ = std::chrono::steady_clock::now();
    frame_pause_ = false;
    return;
  }
}
void RuntimeController::Checkpoint(bool allow_pause) {
  std::unique_lock<std::mutex> lock(mutex_);
  if (allow_pause)
    wake_.wait(lock, [&] {
      return stop_ || restart_ || !state_.paused || steps_ > 0;
    });
  if (stop_ || restart_) throw Cancelled{};
  if (allow_pause && steps_ > 0) --steps_;
}
void RuntimeController::Publish(std::shared_ptr<RuntimeSnapshot> snapshot) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (stop_ || restart_) throw Cancelled{};
  snapshot->generation = state_.generation;
  latest_ = std::move(snapshot);
}
void RuntimeController::Stage(const std::string& phase, int progress,
                              int total) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (stop_ || restart_) throw Cancelled{};
  if (!latest_) return;
  if (phase == "refining" && latest_->phase == phase &&
      progress - latest_->stage_progress < 20)
    return;
  auto snapshot = std::make_shared<RuntimeSnapshot>(*latest_);
  snapshot->phase = phase;
  snapshot->stage_progress = progress;
  snapshot->stage_total = total;
  latest_ = snapshot;
}
void RuntimeController::Worker() {
  for (;;) {
    try {
      RuntimeRecorder recorder(dataset_);
      PipelineHooks hooks;
      hooks.started = [&](const EurocReader& reader, int count) {
        recorder.Start(reader, count);
        std::lock_guard<std::mutex> lock(mutex_);
        if (reader.timestamps().size() > 1)
          period_ = (reader.timestamps()[1] - reader.timestamps()[0]) * 1e-9;
      };
      hooks.before_frame_capture = [this](const auto& capture) {
        WaitFrame(capture);
      };
      hooks.cancel_checkpoint = [this] { Checkpoint(false); };
      hooks.optimization_checkpoint = [this] { Checkpoint(true); };
      hooks.map_ready = [this](std::shared_ptr<const MapBundle> bundle) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stop_ || restart_) return;
        map_bundle_ = std::move(bundle);
      };
      std::vector<LandmarkDisplaySample> landmark_display;
      hooks.landmark_display = [&](std::vector<LandmarkDisplaySample> sample) {
        landmark_display = std::move(sample);
      };
      hooks.final_loop_comparison = [&](FinalLoopStatus status,
                                        const auto& before, const auto& after) {
        recorder.RecordFinalLoopComparison(status, before, after);
      };
      hooks.frame = [&](const StereoImages& images,
                        const std::vector<StereoFrame>& frames,
                        const std::vector<Landmark>& points,
                        const std::vector<int>& keys,
                        const FrameDiagnostics& diagnostics) {
        Publish(recorder.Frame(images, frames, points, keys, diagnostics,
                               landmark_display));
      };
      hooks.stage = [this](const std::string& phase, int progress, int total) {
        Stage(phase, progress, total);
      };
      hooks.loop = [&](const LoopEvent& event) {
        Publish(recorder.Loop(event));
      };
      hooks.finished = [&](const std::vector<StereoFrame>& frames,
                           const std::vector<Landmark>& points,
                           const std::vector<int>& keys) {
        auto snapshot = recorder.Finish(frames, points, keys, landmark_display);
        Checkpoint(false);
        WriteMetrics(output_, *snapshot);
        Publish(snapshot);
      };
      RunLoggedStereo(sequence_.get(), dataset_, output_, config_, log_level_,
                      pose_every_, std::move(hooks));
      std::lock_guard<std::mutex> lock(mutex_);
      if (!restart_) {
        state_.finished = true;
        state_.paused = true;
      }
    } catch (const Cancelled&) {
      // Cancelled runs retain completed:false; restarting resets RNG and all
      // state.
    } catch (const std::exception& error) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!restart_ && !stop_) {
        state_.error = error.what();
        state_.finished = true;
        state_.paused = true;
      }
    }
    map_capture_done_cv_.notify_all();
    std::unique_lock<std::mutex> lock(mutex_);
    wake_.wait(lock, [&] { return stop_ || restart_; });
    if (stop_) return;
    restart_ = false;
  }
}
}  // namespace keyframe
