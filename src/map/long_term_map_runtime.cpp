#include <algorithm>
#include <iterator>
#include <utility>

#include "extras/vslam_keyframe_localization/long_term_map.h"

namespace keyframe {
size_t LoadLongTermRelocalizer(const LongTermMapReader& reader,
                               LongTermMapCache& cache,
                               Relocalizer& relocalizer, size_t max_entries,
                               size_t max_descriptor_bytes) {
  size_t loaded = 0;
  for (int id : reader.KeyframeIds()) {
    if (loaded >= max_entries) break;
    const auto keyframe = cache.Load(id, max_descriptor_bytes);
    if (!keyframe || keyframe->descriptors.empty()) continue;
    relocalizer.ImportEntry(keyframe->id, keyframe->pose, keyframe->descriptors,
                            keyframe->point_ids);
    ++loaded;
  }
  return loaded;
}
LongTermKeyframePin::LongTermKeyframePin(
    LongTermMapCache* cache, int id,
    std::shared_ptr<const LongTermKeyframe> value)
    : cache_(cache), id_(id), value_(std::move(value)) {}
LongTermKeyframePin::~LongTermKeyframePin() { Reset(); }
LongTermKeyframePin::LongTermKeyframePin(LongTermKeyframePin&& other) noexcept
    : cache_(other.cache_), id_(other.id_), value_(std::move(other.value_)) {
  other.cache_ = nullptr;
  other.id_ = -1;
}
LongTermKeyframePin& LongTermKeyframePin::operator=(
    LongTermKeyframePin&& other) noexcept {
  if (this == &other) return *this;
  Reset();
  cache_ = other.cache_;
  id_ = other.id_;
  value_ = std::move(other.value_);
  other.cache_ = nullptr;
  other.id_ = -1;
  return *this;
}
void LongTermKeyframePin::Reset() noexcept {
  if (cache_ && id_ >= 0) cache_->Unpin(id_);
  cache_ = nullptr;
  id_ = -1;
  value_.reset();
}
size_t RefreshLongTermRelocalizer(LongTermMapView& view,
                                  Relocalizer& relocalizer, size_t max_entries,
                                  size_t max_descriptor_bytes) {
  size_t loaded = 0;
  for (int id : view.KeyframeIds()) {
    if (loaded >= max_entries) break;
    auto pin = view.PinKeyframe(id, max_descriptor_bytes);
    if (!pin || pin->descriptors.empty()) continue;
    relocalizer.ImportEntry(pin->id, pin->pose, pin->descriptors,
                            pin->point_ids);
    ++loaded;
  }
  return loaded;
}
bool LongTermTrackingAdapter::Recover(
    const cv::Mat& image, StereoFrame& frame, const StereoOptimizer& optimizer,
    const std::function<void(StereoFrame&)>& prepare,
    const LongTermRelocalizationOptions& options) {
  if (options.max_keyframes == 0 || options.max_points == 0 ||
      options.max_descriptor_bytes == 0)
    return false;
  std::vector<LongTermKeyframePin> pins;
  size_t remaining_bytes = options.max_descriptor_bytes;
  size_t remaining_points = options.max_points;
  for (int id :
       view_.NearestKeyframeIds(options.timestamp, options.max_keyframes)) {
    if (remaining_bytes == 0 || remaining_points == 0) break;
    LongTermKeyframePin pin;
    try {
      pin = view_.PinKeyframe(id, remaining_bytes, remaining_points);
    } catch (const LongTermReadLimit&) {
      continue;
    }
    if (!pin || pin->descriptors.empty()) continue;
    remaining_bytes -= pin->descriptors.total();
    remaining_points -= pin->point_ids.size();
    pins.push_back(std::move(pin));
  }
  if (pins.empty()) return false;
  Relocalizer relocalizer;
  for (const auto& pin : pins) {
    relocalizer.ImportEntry(pin->id, pin->pose, pin->descriptors,
                            pin->point_ids);
  }
  std::unordered_map<int, Vector3> points;
  return relocalizer.RecoverWithPointLookup(
      image, frame,
      [&](int id) {
        auto [it, inserted] = points.try_emplace(id);
        if (inserted) it->second = view_.ReadPoint(id).position;
        return it->second;
      },
      optimizer, prepare);
}
LongTermMapCache::LongTermMapCache(const LongTermMapReader& reader,
                                   size_t max_bytes)
    : reader_(reader), max_bytes_(max_bytes) {}
LongTermKeyframePin LongTermMapCache::Pin(int id, size_t max_descriptor_bytes,
                                          size_t max_points) {
  auto value = Load(id, max_descriptor_bytes, max_points);
  ++pins_[id];
  return LongTermKeyframePin(this, id, std::move(value));
}
void LongTermMapCache::Unpin(int id) noexcept {
  const auto it = pins_.find(id);
  if (it == pins_.end()) return;
  if (--it->second == 0) pins_.erase(it);
}
std::shared_ptr<const LongTermKeyframe> LongTermMapCache::Load(
    int id, size_t max_descriptor_bytes, size_t max_points) {
  if (const auto it = entries_.find(id); it != entries_.end()) {
    const auto& value = *it->second.value;
    if (value.descriptors.total() * value.descriptors.elemSize() >
            max_descriptor_bytes ||
        value.point_ids.size() > max_points)
      throw LongTermReadLimit("Cached long-term keyframe exceeds read limit");
    lru_.splice(lru_.begin(), lru_, it->second.lru);
    return it->second.value;
  }
  auto value = std::make_shared<const LongTermKeyframe>(
      reader_.ReadKeyframe(id, max_descriptor_bytes, max_points));
  const size_t bytes =
      value->descriptors.total() * value->descriptors.elemSize() +
      value->point_ids.size() * sizeof(int) + 128;
  if (max_bytes_ == 0 || bytes > max_bytes_) return value;
  while (!lru_.empty() && cached_bytes_ + bytes > max_bytes_) {
    const auto victim = std::find_if(lru_.rbegin(), lru_.rend(), [&](int id) {
      return pins_.find(id) == pins_.end();
    });
    if (victim == lru_.rend()) return value;
    const int id = *victim;
    const auto victim_entry = entries_.find(id);
    cached_bytes_ -= victim_entry->second.bytes;
    entries_.erase(victim_entry);
    lru_.erase(std::next(victim).base());
  }
  lru_.push_front(id);
  cached_bytes_ += bytes;
  entries_.emplace(id, Entry{value, bytes, lru_.begin()});
  return value;
}
LongTermMapView::LongTermMapView(std::filesystem::path path, size_t cache_bytes,
                                 const std::string& expected_left_calibration,
                                 const std::string& expected_right_calibration,
                                 const std::string& expected_noise_version)
    : reader_(path), cache_(reader_, cache_bytes) {
  const auto& header = reader_.header();
  if ((!expected_left_calibration.empty() &&
       header.left_calibration != expected_left_calibration) ||
      (!expected_right_calibration.empty() &&
       header.right_calibration != expected_right_calibration) ||
      (!expected_noise_version.empty() &&
       header.noise_version != expected_noise_version))
    throw std::runtime_error("Long-term map calibration/noise mismatch");
}
LongTermKeyframePin LongTermMapView::PinKeyframe(int id,
                                                 size_t max_descriptor_bytes,
                                                 size_t max_points) {
  return cache_.Pin(id, max_descriptor_bytes, max_points);
}
std::vector<LongTermPoint> LongTermMapView::ReadPoints(
    const std::vector<int>& ids, size_t max_points) const {
  if (ids.size() > max_points)
    throw std::runtime_error("Long-term point read exceeds limit");
  std::vector<LongTermPoint> points;
  points.reserve(ids.size());
  for (int id : ids) points.push_back(reader_.ReadPoint(id));
  return points;
}
}  // namespace keyframe
