#ifndef VSLAM_KEYFRAME_LONG_TERM_MAP_H_
#define VSLAM_KEYFRAME_LONG_TERM_MAP_H_

#include <cstdint>
#include <filesystem>
#include <list>
#include <memory>
#include <opencv2/core.hpp>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "extras/vslam_keyframe_localization/euroc.h"
#include "extras/vslam_keyframe_localization/observation_contract.h"

namespace keyframe {
struct MapBundle;
struct LongTermMapHeader {
  uint32_t version = 1;
  SessionId namespace_id = 0;
  Camera camera;
  Matrix3 rectification = Matrix3::Identity();
  std::string left_calibration, right_calibration, noise_version;
  size_t frame_count = 0, point_count = 0, keyframe_count = 0;
};
struct LongTermPoint {
  int id = -1;
  Vector3 position = Vector3::Zero();
};
struct LongTermKeyframe {
  int id = -1;
  int64_t timestamp = 0;
  CameraPose pose;
  cv::Mat descriptors;
  std::vector<int> point_ids;
};
class LongTermReadLimit : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};
// Atomic, versioned long-term archive. The keyframe index is written after all
// payloads succeed; temporary files are renamed into place.
MapBundle BuildLongTermMapBundle(
    const Camera& camera, const Matrix3& rectification,
    const std::vector<StereoFrame>& frames, const std::vector<Landmark>& points,
    const Relocalizer& relocalizer,
    std::shared_ptr<const StereoObservationGeometry> geometry,
    SessionId namespace_id);
class LongTermMapWriter {
 public:
  static void Save(const std::filesystem::path& path, SessionId namespace_id,
                   const MapBundle& bundle,
                   const std::string& noise_version = {});
};
class LongTermMapReader;
class LongTermMapView;
class LongTermMapCache;
class LongTermKeyframePin {
 public:
  LongTermKeyframePin() = default;
  ~LongTermKeyframePin();
  LongTermKeyframePin(const LongTermKeyframePin&) = delete;
  LongTermKeyframePin& operator=(const LongTermKeyframePin&) = delete;
  LongTermKeyframePin(LongTermKeyframePin&& other) noexcept;
  LongTermKeyframePin& operator=(LongTermKeyframePin&& other) noexcept;
  explicit operator bool() const { return value_ != nullptr; }
  const LongTermKeyframe* operator->() const { return value_.get(); }
  const LongTermKeyframe& operator*() const { return *value_; }
  const std::shared_ptr<const LongTermKeyframe>& value() const {
    return value_;
  }
  void Reset() noexcept;

 private:
  friend class LongTermMapCache;
  LongTermKeyframePin(LongTermMapCache* cache, int id,
                      std::shared_ptr<const LongTermKeyframe> value);
  LongTermMapCache* cache_ = nullptr;
  int id_ = -1;
  std::shared_ptr<const LongTermKeyframe> value_;
};
size_t LoadLongTermRelocalizer(const LongTermMapReader& reader,
                               LongTermMapCache& cache,
                               Relocalizer& relocalizer, size_t max_entries,
                               size_t max_descriptor_bytes = 64 * 1024 * 1024);
size_t RefreshLongTermRelocalizer(LongTermMapView& view,
                                  Relocalizer& relocalizer, size_t max_entries,
                                  size_t max_descriptor_bytes = 64 * 1024 *
                                                                1024);
class LongTermMapCache {
 public:
  LongTermMapCache(const LongTermMapReader& reader, size_t max_bytes);
  std::shared_ptr<const LongTermKeyframe> Load(
      int id, size_t max_descriptor_bytes = 64 * 1024 * 1024,
      size_t max_points = 1000000);
  LongTermKeyframePin Pin(int id,
                          size_t max_descriptor_bytes = 64 * 1024 * 1024,
                          size_t max_points = 1000000);
  size_t cached_bytes() const { return cached_bytes_; }
  size_t cached_entries() const { return entries_.size(); }

 private:
  struct Entry {
    std::shared_ptr<const LongTermKeyframe> value;
    size_t bytes = 0;
    std::list<int>::iterator lru;
  };
  const LongTermMapReader& reader_;
  size_t max_bytes_;
  size_t cached_bytes_ = 0;
  std::list<int> lru_;
  std::unordered_map<int, Entry> entries_;
  std::unordered_map<int, size_t> pins_;
  friend class LongTermKeyframePin;
  void Unpin(int id) noexcept;
};

class LongTermMapReader {
 public:
  explicit LongTermMapReader(std::filesystem::path path);
  const LongTermMapHeader& header() const { return header_; }
  bool HasKeyframe(int id) const;
  LongTermKeyframe ReadKeyframe(int id,
                                size_t max_descriptor_bytes = 64 * 1024 * 1024,
                                size_t max_points = 1000000) const;
  LongTermPoint ReadPoint(int id) const;
  size_t KeyframeCount() const { return header_.keyframe_count; }
  std::vector<int> KeyframeIds() const;
  std::vector<int> NearestKeyframeIds(int64_t timestamp, size_t limit) const;
  int64_t KeyframeTimestamp(int id) const;

 private:
  struct IndexEntry {
    int id = -1;
    int64_t timestamp = 0;
    uint64_t payload_offset = 0;
    uint64_t payload_size = 0;
  };
  std::filesystem::path path_;
  LongTermMapHeader header_;
  std::vector<IndexEntry> index_;
  std::vector<size_t> timestamp_index_;
  uint64_t point_table_offset_ = 0;
  uint64_t payload_offset_ = 0;
};

struct LongTermRelocalizationOptions {
  int64_t timestamp = 0;
  size_t max_keyframes = 20;
  size_t max_points = 1000000;
  size_t max_descriptor_bytes = 64 * 1024 * 1024;
};
class LongTermTrackingAdapter {
 public:
  explicit LongTermTrackingAdapter(LongTermMapView& view) : view_(view) {}
  bool Recover(const cv::Mat& image, StereoFrame& frame,
               const StereoOptimizer& optimizer,
               const std::function<void(StereoFrame&)>& prepare = {},
               const LongTermRelocalizationOptions& options = {});

 private:
  LongTermMapView& view_;
};
class LongTermMapView {
 public:
  LongTermMapView(std::filesystem::path path, size_t cache_bytes,
                  const std::string& expected_left_calibration = {},
                  const std::string& expected_right_calibration = {},
                  const std::string& expected_noise_version = {});
  const LongTermMapHeader& header() const { return reader_.header(); }
  SessionId namespace_id() const { return reader_.header().namespace_id; }
  std::vector<int> KeyframeIds() const { return reader_.KeyframeIds(); }
  std::vector<int> NearestKeyframeIds(int64_t timestamp, size_t limit) const {
    return reader_.NearestKeyframeIds(timestamp, limit);
  }
  int64_t KeyframeTimestamp(int id) const {
    return reader_.KeyframeTimestamp(id);
  }
  bool HasKeyframe(int id) const { return reader_.HasKeyframe(id); }
  LongTermKeyframePin PinKeyframe(int id,
                                  size_t max_descriptor_bytes = 64 * 1024 *
                                                                1024,
                                  size_t max_points = 1000000);
  LongTermPoint ReadPoint(int id) const { return reader_.ReadPoint(id); }
  std::vector<LongTermPoint> ReadPoints(const std::vector<int>& ids,
                                        size_t max_points) const;
  size_t cached_bytes() const { return cache_.cached_bytes(); }
  size_t cached_entries() const { return cache_.cached_entries(); }

 private:
  LongTermMapReader reader_;
  LongTermMapCache cache_;
};

}  // namespace keyframe
#endif  // VSLAM_KEYFRAME_LONG_TERM_MAP_H_
