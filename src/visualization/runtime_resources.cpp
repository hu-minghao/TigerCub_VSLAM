#include "extras/vslam_keyframe_localization/runtime_resources.h"

#include <fstream>
#include <sstream>
#include <string>
#ifdef __linux__
#include <unistd.h>
#endif

namespace keyframe {
ProcessResources ProcessResourceSampler::Sample() {
  const auto now = std::chrono::steady_clock::now();
  const bool first = sampled_at_.time_since_epoch().count() == 0;
  const double elapsed =
      std::chrono::duration<double>(now - sampled_at_).count();
  if (!first && elapsed < 1) return usage_;
  ProcessResources next;
#ifdef __linux__
  std::ifstream stat("/proc/self/stat");
  std::string line;
  if (std::getline(stat, line)) {
    // comm may contain spaces and parentheses. CPU fields are after its last
    // ')'.
    const auto close = line.rfind(") ");
    if (close != std::string::npos) {
      std::istringstream fields(line.substr(close + 2));
      std::string ignored;
      for (int field = 3; field < 14; ++field) fields >> ignored;
      uint64_t user = 0, system = 0;
      const long frequency = sysconf(_SC_CLK_TCK);
      if ((fields >> user >> system) && frequency > 0) {
        const auto ticks = user + system;
        next.cpu_valid = cpu_baseline_ && !first && ticks >= cpu_ticks_;
        if (next.cpu_valid)
          next.cpu_percent = 100.0 * (ticks - cpu_ticks_) / frequency / elapsed;
        cpu_ticks_ = ticks;
        cpu_baseline_ = true;
      } else
        cpu_baseline_ = false;
    } else
      cpu_baseline_ = false;
  } else
    cpu_baseline_ = false;
  std::ifstream status("/proc/self/status");
  while (std::getline(status, line)) {
    std::istringstream fields(line);
    std::string key;
    double kib = 0;
    if (!(fields >> key >> kib)) continue;
    if (key == "VmRSS:") {
      next.rss_mib = kib / 1024;
      next.memory_valid = true;
    }
    if (key == "VmHWM:") next.peak_mib = kib / 1024;
  }
#endif
  sampled_at_ = now;
  usage_ = next;
  return usage_;
}
}  // namespace keyframe
