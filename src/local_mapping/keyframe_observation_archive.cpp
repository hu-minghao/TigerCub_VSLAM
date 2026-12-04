#include "extras/vslam_keyframe_localization/keyframe_observation_archive.h"

#include <chrono>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>

#include "extras/vslam_keyframe_localization/sha256.h"

namespace keyframe {
namespace {
std::filesystem::path RecordPath(const std::filesystem::path& directory,
                                 SessionId session, int frame) {
  return directory / ("session-" + std::to_string(session)) /
         ("frame-" + std::to_string(frame) + ".obs");
}

std::string ReadRecord(const std::filesystem::path& path, size_t max_bytes) {
  std::ifstream input(path, std::ios::binary | std::ios::ate);
  const auto size = input.tellg();
  if (!input || size < 0 || static_cast<uintmax_t>(size) > max_bytes)
    throw std::runtime_error("Invalid keyframe observation archive size");
  std::string bytes(static_cast<size_t>(size), '\0');
  input.seekg(0);
  if (!input.read(bytes.data(), size))
    throw std::runtime_error("Truncated keyframe observation archive");
  return bytes;
}

std::string Encode(SessionId session, const StereoFrame& frame,
                   const StereoFactorFactory& factory) {
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << "VSLAM_KF_OBSERVATIONS 1 " << session << ' ' << frame.id << ' '
      << frame.timestamp << ' ' << factory.geometry()->left().id() << ' '
      << factory.geometry()->right().id() << ' ' << factory.noise()->version()
      << ' ' << frame.observations.size() << '\n'
      << std::setprecision(std::numeric_limits<double>::max_digits10);
  for (const auto& observation : frame.observations) {
    const auto& binding = *observation.binding;
    out << observation.point << ' ' << observation.pixel.x << ' '
        << observation.pixel.y << ' ' << observation.right << ' '
        << observation.right_y << ' ' << observation.weight << ' '
        << binding.group << ' ' << binding.track << ' '
        << binding.measurements[0] << ' ' << binding.measurements[1] << ' '
        << binding.exposure_seconds[0] << ' ' << binding.exposure_seconds[1]
        << '\n';
  }
  const auto payload = out.str();
  return Sha256Bytes(payload) + '\n' + payload;
}
}  // namespace

std::filesystem::path CreateKeyframeObservationArchive(
    const std::filesystem::path& root) {
  std::error_code error;
  std::filesystem::create_directories(root, error);
  if (error) return {};
  const auto ticks =
      std::chrono::system_clock::now().time_since_epoch().count();
  for (int attempt = 0; attempt < 16; ++attempt) {
    auto directory =
        root / ("run-" + std::to_string(ticks) + "-" + std::to_string(attempt));
    if (std::filesystem::create_directory(directory, error)) return directory;
    if (error) return {};
  }
  return {};
}

bool ArchiveKeyframeObservations(const std::filesystem::path& directory,
                                 SessionId session, const StereoFrame& frame,
                                 const StereoFactorFactory& factory) {
  const auto path = RecordPath(directory, session, frame.id);
  const auto bytes = Encode(session, frame, factory);
  const auto verified = [&] {
    try {
      return ReadRecord(path, bytes.size()) == bytes;
    } catch (const std::runtime_error&) {
      return false;
    }
  };
  std::error_code error;
  std::filesystem::create_directories(path.parent_path(), error);
  if (error) return false;
  if (std::filesystem::exists(path, error) || error) return verified();

  // Publish without replacing any record, including one from a prior run.
  const auto pending =
      path.parent_path() / (".pending-" + std::to_string(frame.id) + "-" +
                            std::to_string(NewObservationSession()));
  if (!std::filesystem::create_directory(pending, error) || error) return false;
  const auto staged = pending / "record";
  std::ofstream output(staged, std::ios::binary);
  output.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
  output.close();
  if (output) std::filesystem::create_hard_link(staged, path, error);
  const bool archived = output && verified();
  std::filesystem::remove(staged, error);
  std::filesystem::remove(pending, error);
  return archived;
}

std::vector<Observation> LoadKeyframeObservations(
    const std::filesystem::path& directory, SessionId session, int frame,
    int64_t timestamp, size_t max_observations,
    const StereoFactorFactory& factory) {
  const auto bytes = ReadRecord(RecordPath(directory, session, frame),
                                1024 + max_observations * 512);
  const auto separator = bytes.find('\n');
  if (separator != 64 || Sha256Bytes(bytes.substr(65)) != bytes.substr(0, 64))
    throw std::runtime_error("Bad keyframe observation archive digest");
  std::istringstream input(bytes.substr(65));
  input.imbue(std::locale::classic());
  std::string magic, left, right, noise;
  int version = 0, frame_id = -1;
  SessionId map = 0;
  int64_t time = 0;
  size_t count = 0;
  if (!(input >> magic >> version >> map >> frame_id >> time >> left >> right >>
        noise >> count) ||
      magic != "VSLAM_KF_OBSERVATIONS" || version != 1 || map != session ||
      frame_id != frame || time != timestamp || count > max_observations ||
      left != factory.geometry()->left().id() ||
      right != factory.geometry()->right().id() ||
      noise != factory.noise()->version())
    throw std::runtime_error("Invalid keyframe observation archive identity");

  std::vector<Observation> observations;
  observations.reserve(count);
  for (size_t i = 0; i < count; ++i) {
    Observation observation;
    ObservationBinding binding{
        session,        frame, timestamp, 0, 0, {}, {}, factory.geometry(),
        factory.noise()};
    if (!(input >> observation.point >> observation.pixel.x >>
          observation.pixel.y >> observation.right >> observation.right_y >>
          observation.weight >> binding.group >> binding.track >>
          binding.measurements[0] >> binding.measurements[1] >>
          binding.exposure_seconds[0] >> binding.exposure_seconds[1]))
      throw std::runtime_error("Invalid archived keyframe observation");
    observation.binding =
        std::make_shared<const ObservationBinding>(std::move(binding));
    observations.push_back(std::move(observation));
  }
  if (input >> std::ws && !input.eof())
    throw std::runtime_error("Unexpected keyframe observation archive data");
  return observations;
}
}  // namespace keyframe
