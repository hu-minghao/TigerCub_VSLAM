#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <variant>

#include "extras/vslam_keyframe_localization/local_mapping_messages.h"

namespace {
using namespace keyframe;
void Check(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}
void BoundsAndOrder() {
  LocalMappingMessageQueue queue(2);
  Check(queue.TryPush(InitializeMessage{}) == LocalMappingSubmit::kAccepted,
        "initialize rejected");
  Check(queue.TryPush(OrdinaryMessage{}) == LocalMappingSubmit::kAccepted,
        "ordinary rejected");
  Check(queue.TryPush(KeyframeMessage{}) == LocalMappingSubmit::kRetryRequired,
        "full queue did not request retry");
  Check(queue.size() == 2, "full queue changed size");
  LocalMappingMessage message;
  Check(queue.TryPop(message) &&
            std::holds_alternative<InitializeMessage>(message),
        "FIFO initialize missing");
  Check(queue.TryPush(KeyframeMessage{}) == LocalMappingSubmit::kAccepted,
        "retry after pop rejected");
  Check(
      queue.TryPop(message) && std::holds_alternative<OrdinaryMessage>(message),
      "FIFO ordinary missing");
  Check(
      queue.TryPop(message) && std::holds_alternative<KeyframeMessage>(message),
      "FIFO keyframe missing");
  Check(!queue.TryPop(message), "empty queue returned a message");
}
void CloseAndWake() {
  LocalMappingMessageQueue queue(1);
  Check(queue.TryPush(DrainMessage{}) == LocalMappingSubmit::kAccepted,
        "drain rejected");
  queue.Close();
  Check(queue.TryPush(ShutdownMessage{}) == LocalMappingSubmit::kClosed,
        "closed queue accepted a message");
  LocalMappingMessage message;
  Check(queue.WaitPop(message) && std::holds_alternative<DrainMessage>(message),
        "closed queue dropped a queued message");
  Check(!queue.WaitPop(message), "closed empty queue returned a message");
}
void BlockingPop() {
  LocalMappingMessageQueue queue(1);
  bool received = false;
  std::thread consumer([&] {
    LocalMappingMessage message;
    if (queue.WaitPop(message))
      received = std::holds_alternative<OrdinaryMessage>(message);
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  Check(queue.TryPush(OrdinaryMessage{}) == LocalMappingSubmit::kAccepted,
        "blocked push rejected");
  consumer.join();
  Check(received, "blocking pop did not receive the pushed message");
}
}  // namespace

int main() {
  try {
    BoundsAndOrder();
    CloseAndWake();
    BlockingPop();
    std::cout << "Local mapping message queue passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
