#include <atomic>
#include <chrono>
#include <condition_variable>
#include <future>
#include <iostream>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "extras/vslam_keyframe_localization/stereo_image_prefetch.h"

namespace {
using namespace std::chrono_literals;
using keyframe::StereoImagePrefetcher;
using keyframe::StereoImages;

void Check(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}
template <typename Exception, typename Function>
void Throws(Function action, const std::string& message) {
  try {
    action();
  } catch (const Exception&) {
    return;
  }
  throw std::runtime_error(message);
}
template <typename Predicate>
void Until(Predicate predicate) {
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (!predicate()) {
    Check(std::chrono::steady_clock::now() < deadline,
          "Timed out awaiting controlled worker state");
    std::this_thread::yield();
  }
}
class Gate {
 public:
  void Wait() {
    std::unique_lock<std::mutex> lock(mutex_);
    condition_.wait(lock, [&] { return open_; });
  }
  void Release() {
    std::lock_guard<std::mutex> lock(mutex_);
    open_ = true;
    condition_.notify_all();
  }

 private:
  std::mutex mutex_;
  std::condition_variable condition_;
  bool open_ = false;
};
struct ReleaseOnExit {
  Gate& gate;
  ~ReleaseOnExit() { gate.Release(); }
};
StereoImages Images(int id) {
  return {cv::Mat(2, 3, CV_8U, cv::Scalar(id)),
          cv::Mat(2, 3, CV_8U, cv::Scalar(id + 20)), .001 * id, .002 * id};
}
void CheckImages(const StereoImages& images, int id) {
  Check(images.left.size() == cv::Size(3, 2) &&
            images.right.size() == cv::Size(3, 2) &&
            cv::countNonZero(images.left != id) == 0 &&
            cv::countNonZero(images.right != id + 20) == 0 &&
            images.left_exposure_seconds == .001 * id &&
            images.right_exposure_seconds == .002 * id,
        "Pixels and exposures must match the original loader values");
}

// Catches overflow, zero dimensions, and exceeding the byte/frame cap.
void TestCapacityAndValidation() {
  Check(StereoImagePrefetcher::CapacityForDimensions(752, 480) == 16,
        "EuRoC input should fit sixteen frame pairs");
  Check(StereoImagePrefetcher::CapacityForDimensions(2048, 2048) == 4,
        "Stereo bytes must limit the capacity");
  Check(StereoImagePrefetcher::CapacityForDimensions(4096, 4096) == 1 &&
            StereoImagePrefetcher::CapacityForDimensions(
                std::numeric_limits<int>::max(),
                std::numeric_limits<int>::max()) == 1,
        "Oversized frames must retain one slot without overflowing");
  Throws<std::invalid_argument>(
      [] { StereoImagePrefetcher::CapacityForDimensions(0, 10); },
      "Zero dimensions must be rejected");
  Throws<std::invalid_argument>(
      [] { StereoImagePrefetcher::CapacityForDimensions(10, -1); },
      "Negative dimensions must be rejected");
  Throws<std::invalid_argument>(
      [] { StereoImagePrefetcher input(-1, 2, 1, Images); }, "Negative range");
  Throws<std::invalid_argument>(
      [] { StereoImagePrefetcher input(3, 2, 1, Images); }, "Reversed range");
  Throws<std::invalid_argument>(
      [] { StereoImagePrefetcher input(0, 2, 0, Images); }, "Zero capacity");
  Throws<std::invalid_argument>(
      [] { StereoImagePrefetcher input(0, 2, 1, {}); }, "Empty loader");
}

// Catches skipping, over-reading, exposure loss, and mutable buffer reuse.
void TestOrderedOwnershipAndRange() {
  std::vector<int> loaded;
  keyframe::PreparedStereoImages retained;
  {
    StereoImagePrefetcher input(3, 7, 2, [&](int id) {
      loaded.push_back(id);
      return Images(id);
    });
    Throws<std::invalid_argument>([&] { input.Next(4); }, "Wrong ID accepted");
    retained = input.Next(3);
    for (int id = 4; id < 7; ++id) {
      auto frame = input.Next(id);
      Check(frame.frame == id, "Frame order changed");
      CheckImages(frame.images, id);
    }
    Throws<std::out_of_range>([&] { input.Next(7); }, "Range over-read");
    input.Stop();
    const auto stats = input.Statistics();
    Check(stats.capacity == 2 && stats.read_count == 4 &&
              stats.consumed_count == 4 && stats.peak_cached <= 2,
          "Input counts or capacity accounting are wrong");
    Check(stats.source_read_total_ms >= stats.source_read_max_ms &&
              stats.acquire_wait_total_ms >= stats.acquire_wait_max_ms &&
              stats.stop_join_ms >= 0,
          "Timing aggregates must include their maximum");
  }
  Check(loaded == std::vector<int>({3, 4, 5, 6}), "Loader left its range");
  Check(retained.frame == 3, "Retained frame ID changed");
  CheckImages(retained.images, 3);
}

// Catches holding the queue mutex during Read, and hiding physical read time.
void TestReadyFramesSurviveBlockedFutureRead() {
  Gate gate;
  std::promise<void> entered;
  const auto entered_future = entered.get_future();
  std::chrono::steady_clock::time_point blocked_at, released_at;
  StereoImagePrefetcher input(0, 3, 3, [&](int id) {
    if (id == 2) {
      blocked_at = std::chrono::steady_clock::now();
      entered.set_value();
      gate.Wait();
      released_at = std::chrono::steady_clock::now();
    }
    return Images(id);
  });
  ReleaseOnExit release{gate};
  Check(entered_future.wait_for(3s) == std::future_status::ready,
        "Future loader did not enter controlled stall");
  auto consume = std::async(std::launch::async, [&] {
    auto first = input.Next(0);
    auto second = input.Next(1);
    return std::vector<keyframe::PreparedStereoImages>{first, second};
  });
  const bool consumed_before_release =
      consume.wait_for(3s) == std::future_status::ready;
  gate.Release();
  const auto frames = consume.get();
  Check(consumed_before_release, "Prepared frames awaited a future disk read");
  Check(frames[0].queue_depth == 1 && frames[1].queue_depth == 0,
        "Queue depth must exclude the blocked in-flight frame");
  CheckImages(frames[0].images, 0);
  CheckImages(frames[1].images, 1);
  const auto delayed = input.Next(2);
  const double controlled_delay =
      std::chrono::duration<double, std::milli>(released_at - blocked_at)
          .count();
  Check(delayed.source_read_ms >= controlled_delay,
        "Physical source read must include the controlled stall");
  input.Stop();
  const auto stats = input.Statistics();
  Check(stats.peak_cached == 3 && stats.source_read_max_ms >= controlled_delay,
        "In-flight slot and physical read timing must remain observable");
}

// Catches eager future errors, incorrect frame attribution, and read-ahead
// beyond the first failed frame.
void TestDeferredSourceFailure() {
  std::vector<int> loaded;
  StereoImagePrefetcher input(4, 9, 4, [&](int id) {
    loaded.push_back(id);
    if (id == 6) throw std::logic_error("controlled source failure");
    return Images(id);
  });
  Until([&] { return input.Statistics().read_count == 3; });
  CheckImages(input.Next(4).images, 4);
  Throws<std::invalid_argument>([&] { input.Next(6); }, "Wrong ID consumed");
  CheckImages(input.Next(5).images, 5);
  bool caught_cause = false;
  try {
    input.Next(6);
  } catch (const std::runtime_error& error) {
    Check(std::string(error.what()).find("6") != std::string::npos,
          "Source failure must identify its frame");
    try {
      std::rethrow_if_nested(error);
    } catch (const std::logic_error& cause) {
      caught_cause = std::string(cause.what()) == "controlled source failure";
    }
  }
  input.Stop();
  Check(caught_cause, "Original source exception was lost");
  Check(loaded == std::vector<int>({4, 5, 6}) &&
            input.Statistics().consumed_count == 2,
        "Failure must stop read-ahead and preserve valid-frame accounting");
}

// Catches a capacity check that excludes the in-flight frame, failure to wake
// a full producer on Stop, and non-idempotent Stop.
void TestFullQueueStop() {
  std::vector<int> loaded;
  StereoImagePrefetcher input(0, 100, 2, [&](int id) {
    loaded.push_back(id);
    return Images(id);
  });
  Until([&] { return input.Statistics().read_count >= 2; });
  input.Stop();
  const auto stats = input.Statistics();
  input.Stop();
  Check(loaded == std::vector<int>({0, 1}) && stats.peak_cached == 2 &&
            input.Statistics().stop_join_ms == stats.stop_join_ms,
        "Full producer must stop within capacity and repeated Stop is a no-op");
  Throws<std::runtime_error>([&] { input.Next(0); }, "Stopped input consumed");
}

// Catches worker callbacks, callbacks under queue lock, and consuming an entry
// when cancellation throws. Gate proves the wait outlives callback entry.
void TestCancellationWhileLoading() {
  Gate gate;
  std::promise<void> entered;
  auto entered_future = entered.get_future();
  StereoImagePrefetcher input(0, 1, 1, [&](int id) {
    entered.set_value();
    gate.Wait();
    return Images(id);
  });
  ReleaseOnExit release{gate};
  Check(entered_future.wait_for(3s) == std::future_status::ready,
        "Loader failed to enter");
  const auto consuming_thread = std::this_thread::get_id();
  int checkpoints = 0;
  Throws<std::logic_error>(
      [&] {
        input.Next(0, [&] {
          Check(std::this_thread::get_id() == consuming_thread,
                "Checkpoint ran on worker");
          Check(input.Statistics().read_count == 0,
                "Read cannot finish before its gate is released");
          if (++checkpoints == 2) throw std::logic_error("cancelled");
        });
      },
      "Waiting acquisition did not honor cancellation");
  Check(input.Statistics().consumed_count == 0,
        "Cancelled Next must not consume a frame");
  gate.Release();
  CheckImages(input.Next(0).images, 0);
  input.Stop();
}

// Catches Stop failing to wake Next, or returning before in-flight Read exits.
void TestStopWakesConsumerAndJoinsRead() {
  Gate gate;
  std::promise<void> entered, waiting;
  auto entered_future = entered.get_future();
  auto waiting_future = waiting.get_future();
  StereoImagePrefetcher input(0, 1, 1, [&](int id) {
    entered.set_value();
    gate.Wait();
    return Images(id);
  });
  ReleaseOnExit release{gate};
  Check(entered_future.wait_for(3s) == std::future_status::ready,
        "Read did not enter its gate");
  auto consumer = std::async(std::launch::async, [&] {
    bool signalled = false;
    try {
      input.Next(0, [&] {
        if (!signalled) {
          waiting.set_value();
          signalled = true;
        }
      });
    } catch (const std::runtime_error&) {
      return true;
    }
    return false;
  });
  const bool consumer_entered =
      waiting_future.wait_for(3s) == std::future_status::ready;
  auto stopper = std::async(std::launch::async, [&] { input.Stop(); });
  const bool consumer_woke = consumer.wait_for(3s) == std::future_status::ready;
  const bool stop_waited_for_read =
      stopper.wait_for(0ms) != std::future_status::ready;
  gate.Release();
  const bool stopped_error = consumer.get();
  stopper.get();
  Check(consumer_entered && consumer_woke && stopped_error,
        "Stop must wake the waiting consumer before Read is released");
  Check(stop_waited_for_read && input.Statistics().read_count == 1 &&
            input.Statistics().consumed_count == 0,
        "Stop must join the in-flight loader and retain its timing/counts");
}

void TestEmptyRangeAndDestructor() {
  std::atomic<int> calls{0};
  {
    StereoImagePrefetcher empty(5, 5, 2, [&](int id) {
      ++calls;
      return Images(id);
    });
    Throws<std::out_of_range>([&] { empty.Next(5); }, "Empty range read");
    empty.Stop();
    empty.Stop();
    Check(empty.Statistics().peak_cached == 0, "Empty range started reading");
  }
  Check(calls == 0, "Empty input invoked loader");
  {
    StereoImagePrefetcher input(0, 2, 1, Images);
    Until([&] { return input.Statistics().read_count == 1; });
    // Destruction must release the worker waiting for queue space.
  }
}
}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc == 2 && std::string(argv[1]) == "slow-future") {
      TestReadyFramesSurviveBlockedFutureRead();
      return 0;
    }
    TestCapacityAndValidation();
    TestOrderedOwnershipAndRange();
    TestReadyFramesSurviveBlockedFutureRead();
    TestDeferredSourceFailure();
    TestFullQueueStop();
    TestCancellationWhileLoading();
    TestStopWakesConsumerAndJoinsRead();
    TestEmptyRangeAndDestructor();
    std::cout << "Stereo image prefetch contracts passed\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
