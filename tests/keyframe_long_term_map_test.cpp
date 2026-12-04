#include <fstream>
#include <iostream>
#include <limits>

#include "extras/vslam_keyframe_localization/long_term_map.h"
#include "extras/vslam_keyframe_localization/map_export.h"

namespace {
using namespace keyframe;
void Check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}
MapBundle Fixture() {
  MapBundle bundle;
  bundle.camera = {200, 200, 160, 120, .11};
  bundle.rectification.setIdentity();
  bundle.points = {{1, 2, 3}, {-1, .5, 4}};
  for (int i = 0; i < 2; ++i) {
    MapKeyframe keyframe;
    keyframe.frame_id = 10 + i * 5;
    keyframe.timestamp = 100 + i * 10;
    keyframe.pose.translation.x() = .2 * i;
    keyframe.descriptors = cv::Mat(2, 4, CV_8U, cv::Scalar(10 + i));
    keyframe.point_ids = {0, 1};
    bundle.keyframes.push_back(std::move(keyframe));
  }
  return bundle;
}
void RoundTrip(const std::filesystem::path& directory) {
  const auto path = directory / "long_term_map.bin";
  const auto bundle = Fixture();
  LongTermMapWriter::Save(path, 42, bundle, "noise-v1");
  LongTermMapReader reader(path);
  Check(reader.header().namespace_id == 42 &&
            reader.header().keyframe_count == 2 &&
            reader.header().point_count == 2 &&
            reader.header().noise_version == "noise-v1",
        "long-term header mismatch");
  Check(reader.HasKeyframe(10) && reader.HasKeyframe(15) &&
            !reader.HasKeyframe(11),
        "stable keyframe ID lookup failed");
  Check(reader.NearestKeyframeIds(109, 1) == std::vector<int>{15} &&
            reader.NearestKeyframeIds(104, 2) == std::vector<int>({10, 15}) &&
            reader.NearestKeyframeIds(100, 0).empty(),
        "long-term candidate query did not honor time and count");
  const auto keyframe = reader.ReadKeyframe(15);
  Check(keyframe.id == 15 && keyframe.timestamp == 110 &&
            keyframe.point_ids == std::vector<int>({0, 1}) &&
            keyframe.descriptors.rows == 2 && keyframe.descriptors.cols == 4,
        "long-term keyframe payload mismatch");
  const auto point = reader.ReadPoint(1);
  Check(point.id == 1 && point.position.isApprox(bundle.points[1]),
        "long-term point payload mismatch");
  bool bounded = false;
  try {
    reader.ReadKeyframe(15, 1);
  } catch (const std::runtime_error&) {
    bounded = true;
  }
  Check(bounded, "bounded descriptor read was not enforced");
  bool unknown = false;
  try {
    reader.ReadKeyframe(99);
  } catch (const std::runtime_error&) {
    unknown = true;
  }
  Check(unknown, "unknown keyframe ID was accepted");

  std::filesystem::copy_file(path, directory / "truncated.bin",
                             std::filesystem::copy_options::overwrite_existing);
  std::filesystem::resize_file(directory / "truncated.bin",
                               std::filesystem::file_size(path) - 4);
  bool truncated = false;
  try {
    LongTermMapReader invalid(directory / "truncated.bin");
  } catch (const std::runtime_error&) {
    truncated = true;
  }
  Check(truncated, "truncated long-term map was accepted");

  std::filesystem::copy_file(path, directory / "bad_version.bin",
                             std::filesystem::copy_options::overwrite_existing);
  {
    std::fstream file(directory / "bad_version.bin",
                      std::ios::binary | std::ios::in | std::ios::out);
    file.seekp(8);
    const uint32_t version = 99;
    file.write(reinterpret_cast<const char*>(&version), sizeof(version));
  }
  bool bad_version = false;
  try {
    LongTermMapReader invalid(directory / "bad_version.bin");
  } catch (const std::runtime_error&) {
    bad_version = true;
  }
  Check(bad_version, "unknown long-term map version was accepted");

  const auto malformed = directory / "bad_payload.bin";
  std::filesystem::copy_file(path, malformed,
                             std::filesystem::copy_options::overwrite_existing);
  {
    std::fstream file(malformed,
                      std::ios::binary | std::ios::in | std::ios::out);
    constexpr std::streamoff index_record_size = 4 + 8 + 8 + 8;
    file.seekg(-2 * index_record_size + 4 + 8, std::ios::end);
    uint64_t offset = 0;
    file.read(reinterpret_cast<char*>(&offset), sizeof(offset));
    constexpr std::streamoff descriptor_cols = 4 + 8 + 12 * 8 + 4 + 2 * 4 + 4;
    file.seekp(static_cast<std::streamoff>(offset) + descriptor_cols);
    const int32_t invalid_cols = std::numeric_limits<int32_t>::max();
    file.write(reinterpret_cast<const char*>(&invalid_cols),
               sizeof(invalid_cols));
    Check(bool(file), "could not create malformed descriptor fixture");
  }
  bool bad_payload = false;
  try {
    LongTermMapReader invalid(malformed);
    invalid.ReadKeyframe(10);
  } catch (const std::runtime_error&) {
    bad_payload = true;
  }
  Check(bad_payload, "malformed descriptor dimensions were accepted");

  Relocalizer relocalizer;
  LongTermMapCache loader_cache(reader, 1 << 20);
  LongTermMapView load_view(path, 1 << 20);
  Check(
      RefreshLongTermRelocalizer(load_view, relocalizer, 10) == 2 &&
          LoadLongTermRelocalizer(reader, loader_cache, relocalizer, 0) == 0 &&
          relocalizer.ExportEntries().size() == 2,
      "long-term archive did not populate relocalizer");
  LongTermMapView view(path, 300);
  Check(view.namespace_id() == 42 && view.HasKeyframe(10) &&
            view.ReadPoints({0, 1}, 2).size() == 2,
        "long-term runtime query view failed");
  bool metadata_rejected = false;
  try {
    LongTermMapView wrong(path, 300, "other-calibration");
  } catch (const std::runtime_error&) {
    metadata_rejected = true;
  }
  Check(metadata_rejected, "long-term calibration mismatch was accepted");
  LongTermMapCache pinned_cache(reader, 200);
  auto pin = pinned_cache.Pin(10);
  auto other_pin = pinned_cache.Pin(15);
  Check(pin && other_pin && pinned_cache.cached_entries() == 1,
        "pinned keyframe was evicted or unpinned payload became resident");
  pin.Reset();
  other_pin.Reset();
  auto evicted = pinned_cache.Pin(15);
  Check(evicted && pinned_cache.cached_entries() == 1,
        "unpinned cache did not resume eviction");
  evicted.Reset();
  LongTermMapCache cache(reader, 300);
  auto first = cache.Load(10);
  auto second = cache.Load(15);
  Check(first && second && cache.cached_entries() == 2,
        "on-demand keyframe read/cache failed");
  auto reloaded = cache.Load(10);
  Check(reloaded && cache.cached_entries() == 2,
        "cached keyframe could not be reloaded");
  for (bool limit_points : {false, true}) {
    bool rejected = false;
    try {
      auto limited = cache.Pin(10, limit_points ? 8 : 7, limit_points ? 1 : 2);
    } catch (const std::runtime_error&) {
      rejected = true;
    }
    Check(rejected, "cache hit bypassed the request budget");
  }
  LongTermMapCache tiny_cache(reader, 1);
  auto external = tiny_cache.Load(15);
  auto other = tiny_cache.Load(10);
  Check(external && other && external->id == 15 &&
            tiny_cache.cached_entries() == 0,
        "bounded cache retained payload or invalidated external reference");
}
}  // namespace

int main(int argc, char** argv) {
  try {
    Check(argc == 2, "output directory required");
    std::filesystem::create_directories(argv[1]);
    RoundTrip(argv[1]);
    std::cout << "Long-term map round-trip passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
