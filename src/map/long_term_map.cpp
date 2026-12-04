#include "extras/vslam_keyframe_localization/long_term_map.h"

#include <algorithm>
#include <fstream>
#include <iterator>
#include <numeric>
#include <set>
#include <stdexcept>
#include <tuple>
#include <type_traits>

#include "extras/vslam_keyframe_localization/map_export.h"

namespace keyframe {
namespace {
constexpr char kMagic[8] = {'L', 'T', 'M', 'A', 'P', '0', '0', '1'};
constexpr uint32_t kVersion = 1;
constexpr uint64_t kMaxKeyframes = 1000000;
constexpr uint64_t kMaxPoints = 10000000;
constexpr uint64_t kMaxString = 4096;
constexpr uint64_t kMaxPointsPerKeyframe = 10000;
constexpr uint64_t kKeyframeHeaderSize = 4 + 8 + 12 * 8 + 4 + 3 * 4 + 8;

template <class T>
void Write(std::ostream& out, const T& value) {
  static_assert(std::is_arithmetic<T>::value, "Write arithmetic fields");
  out.write(reinterpret_cast<const char*>(&value), sizeof(T));
}
template <class T>
T Read(std::istream& in) {
  static_assert(std::is_arithmetic<T>::value, "Read arithmetic fields");
  T value{};
  in.read(reinterpret_cast<char*>(&value), sizeof(T));
  if (!in) throw std::runtime_error("Truncated long-term map");
  return value;
}
void WritePose(std::ostream& out, const CameraPose& pose) {
  for (int row = 0; row < 3; ++row)
    for (int col = 0; col < 3; ++col) Write(out, pose.rotation(row, col));
  for (int row = 0; row < 3; ++row) Write(out, pose.translation[row]);
}
CameraPose ReadPose(std::istream& in) {
  CameraPose pose;
  for (int row = 0; row < 3; ++row)
    for (int col = 0; col < 3; ++col)
      pose.rotation(row, col) = Read<double>(in);
  for (int row = 0; row < 3; ++row) pose.translation[row] = Read<double>(in);
  if (!pose.rotation.allFinite() || !pose.translation.allFinite())
    throw std::runtime_error("Nonfinite long-term map pose");
  return pose;
}
void WriteString(std::ostream& out, const std::string& value) {
  if (value.size() > kMaxString)
    throw std::runtime_error("Long-term map string too large");
  Write(out, static_cast<uint32_t>(value.size()));
  out.write(value.data(), static_cast<std::streamsize>(value.size()));
}
std::string ReadString(std::istream& in) {
  const uint32_t size = Read<uint32_t>(in);
  if (size > kMaxString) throw std::runtime_error("Invalid long-term string");
  std::string value(size, '\0');
  in.read(value.data(), size);
  if (!in) throw std::runtime_error("Truncated long-term string");
  return value;
}
void WriteHeader(std::ostream& out, const LongTermMapHeader& header,
                 uint64_t point_offset, uint64_t payload_offset,
                 uint64_t index_offset, uint64_t index_size) {
  out.write(kMagic, sizeof(kMagic));
  Write(out, header.version);
  Write(out, header.namespace_id);
  Write(out, header.camera.fx);
  Write(out, header.camera.fy);
  Write(out, header.camera.cx);
  Write(out, header.camera.cy);
  Write(out, header.camera.baseline);
  for (int row = 0; row < 3; ++row)
    for (int col = 0; col < 3; ++col)
      Write(out, header.rectification(row, col));
  WriteString(out, header.left_calibration);
  WriteString(out, header.right_calibration);
  WriteString(out, header.noise_version);
  Write(out, static_cast<uint64_t>(header.frame_count));
  Write(out, static_cast<uint64_t>(header.point_count));
  Write(out, static_cast<uint64_t>(header.keyframe_count));
  Write(out, point_offset);
  Write(out, payload_offset);
  Write(out, index_offset);
  Write(out, index_size);
}
LongTermMapHeader ReadHeader(std::istream& in) {
  char magic[sizeof(kMagic)]{};
  in.read(magic, sizeof(magic));
  if (!in || !std::equal(std::begin(magic), std::end(magic), kMagic))
    throw std::runtime_error("Invalid long-term map magic");
  LongTermMapHeader header;
  header.version = Read<uint32_t>(in);
  if (header.version != kVersion)
    throw std::runtime_error("Unsupported long-term map version");
  header.namespace_id = Read<uint64_t>(in);
  header.camera.fx = Read<double>(in);
  header.camera.fy = Read<double>(in);
  header.camera.cx = Read<double>(in);
  header.camera.cy = Read<double>(in);
  header.camera.baseline = Read<double>(in);
  for (int row = 0; row < 3; ++row)
    for (int col = 0; col < 3; ++col)
      header.rectification(row, col) = Read<double>(in);
  header.left_calibration = ReadString(in);
  header.right_calibration = ReadString(in);
  header.noise_version = ReadString(in);
  header.frame_count = static_cast<size_t>(Read<uint64_t>(in));
  header.point_count = static_cast<size_t>(Read<uint64_t>(in));
  header.keyframe_count = static_cast<size_t>(Read<uint64_t>(in));
  if (header.point_count > kMaxPoints || header.keyframe_count > kMaxKeyframes)
    throw std::runtime_error("Long-term map count exceeds limit");
  return header;
}
}  // namespace

MapBundle BuildLongTermMapBundle(
    const Camera& camera, const Matrix3& rectification,
    const std::vector<StereoFrame>& frames, const std::vector<Landmark>& points,
    const Relocalizer& relocalizer,
    std::shared_ptr<const StereoObservationGeometry> geometry,
    SessionId namespace_id) {
  MapBundle bundle;
  bundle.namespace_id = namespace_id;
  bundle.camera = camera;
  bundle.rectification = rectification;
  bundle.geometry = std::move(geometry);
  bundle.poses = CaptureTrajectoryPoseRows(frames);
  bundle.points.reserve(points.size());
  for (const auto& point : points) bundle.points.push_back(point.position);
  for (const auto& entry : relocalizer.ExportEntries()) {
    if (entry.frame_id < 0 ||
        static_cast<size_t>(entry.frame_id) >= frames.size() ||
        entry.descriptors.empty())
      continue;
    const auto& frame = frames[entry.frame_id];
    MapKeyframe keyframe;
    keyframe.frame_id = entry.frame_id;
    keyframe.timestamp = frame.timestamp;
    keyframe.pose = frame.pose;
    keyframe.descriptors = entry.descriptors;
    for (int point : entry.point_ids)
      if (point >= 0 && static_cast<size_t>(point) < points.size())
        keyframe.point_ids.push_back(point);
    if (keyframe.point_ids.empty()) continue;
    bundle.keyframe_ids.push_back(entry.frame_id);
    bundle.keyframes.push_back(std::move(keyframe));
  }
  if (bundle.keyframes.empty())
    throw std::runtime_error("Long-term map has no relocalizer keyframes");
  return bundle;
}
void LongTermMapWriter::Save(const std::filesystem::path& path,
                             SessionId namespace_id, const MapBundle& bundle,
                             const std::string& noise_version) {
  if (bundle.points.size() > kMaxPoints ||
      bundle.keyframes.size() > kMaxKeyframes)
    throw std::runtime_error("Long-term map exceeds count limit");
  std::set<int> keyframe_ids;
  std::set<int> point_ids;
  for (const auto& keyframe : bundle.keyframes) {
    if (keyframe.frame_id < 0 || !keyframe_ids.insert(keyframe.frame_id).second)
      throw std::runtime_error("Duplicate or invalid long-term keyframe ID");
    if (keyframe.point_ids.size() > kMaxPointsPerKeyframe)
      throw std::runtime_error("Long-term keyframe has too many points");
    for (int point : keyframe.point_ids)
      if (point < 0 || static_cast<size_t>(point) >= bundle.points.size() ||
          !bundle.points[point].allFinite())
        throw std::runtime_error("Invalid long-term keyframe point ID");
  }
  for (size_t i = 0; i < bundle.points.size(); ++i)
    if (!bundle.points[i].allFinite())
      throw std::runtime_error("Nonfinite long-term point");
  LongTermMapHeader header;
  header.namespace_id = namespace_id;
  header.camera = bundle.camera;
  header.rectification = bundle.rectification;
  if (bundle.geometry) {
    header.left_calibration =
        bundle.geometry->left().workingCalibrationVersion();
    header.right_calibration =
        bundle.geometry->right().workingCalibrationVersion();
  }
  header.noise_version = noise_version;
  header.frame_count = bundle.poses.size();
  header.point_count = bundle.points.size();
  header.keyframe_count = bundle.keyframes.size();

  const auto temporary = std::filesystem::path(path.string() + ".tmp");
  try {
    std::ofstream out(temporary, std::ios::binary | std::ios::trunc);
    if (!out) throw std::runtime_error("Cannot write long-term map");
    WriteHeader(out, header, 0, 0, 0, 0);
    const uint64_t point_offset = static_cast<uint64_t>(out.tellp());
    for (size_t i = 0; i < bundle.points.size(); ++i) {
      Write(out, static_cast<int32_t>(i));
      for (int j = 0; j < 3; ++j) Write(out, bundle.points[i][j]);
    }
    const uint64_t payload_offset = static_cast<uint64_t>(out.tellp());
    struct Entry {
      int32_t id;
      int64_t timestamp;
      uint64_t offset, size;
    };
    std::vector<Entry> index;
    index.reserve(bundle.keyframes.size());
    for (const auto& keyframe : bundle.keyframes) {
      const uint64_t offset = static_cast<uint64_t>(out.tellp());
      Write(out, static_cast<int32_t>(keyframe.frame_id));
      Write(out, static_cast<int64_t>(keyframe.timestamp));
      WritePose(out, keyframe.pose);
      Write(out, static_cast<uint32_t>(keyframe.point_ids.size()));
      for (int point : keyframe.point_ids)
        Write(out, static_cast<int32_t>(point));
      const cv::Mat descriptors = keyframe.descriptors.isContinuous()
                                      ? keyframe.descriptors
                                      : keyframe.descriptors.clone();
      const uint64_t bytes =
          static_cast<uint64_t>(descriptors.total() * descriptors.elemSize());
      Write(out, static_cast<int32_t>(descriptors.rows));
      Write(out, static_cast<int32_t>(descriptors.cols));
      Write(out, static_cast<int32_t>(descriptors.type()));
      Write(out, bytes);
      if (bytes) {
        out.write(reinterpret_cast<const char*>(descriptors.data),
                  static_cast<std::streamsize>(bytes));
      }
      const uint64_t end = static_cast<uint64_t>(out.tellp());
      index.push_back(
          {keyframe.frame_id, keyframe.timestamp, offset, end - offset});
      if (!out) throw std::runtime_error("Cannot write long-term keyframe");
    }
    const uint64_t index_offset = static_cast<uint64_t>(out.tellp());
    std::sort(index.begin(), index.end(),
              [](const Entry& a, const Entry& b) { return a.id < b.id; });
    for (const auto& entry : index) {
      Write(out, entry.id);
      Write(out, entry.timestamp);
      Write(out, entry.offset);
      Write(out, entry.size);
    }
    const uint64_t index_end = static_cast<uint64_t>(out.tellp());
    out.seekp(0);
    WriteHeader(out, header, point_offset, payload_offset, index_offset,
                index_end - index_offset);
    out.flush();
    if (!out) throw std::runtime_error("Cannot finish long-term map");
    out.close();
    std::filesystem::rename(temporary, path);
  } catch (...) {
    std::error_code error;
    std::filesystem::remove(temporary, error);
    throw;
  }
}

LongTermMapReader::LongTermMapReader(std::filesystem::path path)
    : path_(std::move(path)) {
  std::ifstream in(path_, std::ios::binary);
  if (!in) throw std::runtime_error("Cannot open long-term map");
  header_ = ReadHeader(in);
  const auto point_offset = Read<uint64_t>(in);
  payload_offset_ = Read<uint64_t>(in);
  const auto index_offset = Read<uint64_t>(in);
  const auto index_size = Read<uint64_t>(in);
  const auto header_size = static_cast<uint64_t>(in.tellg());
  in.seekg(0, std::ios::end);
  if (!in) throw std::runtime_error("Cannot read long-term map size");
  const uint64_t file_size = static_cast<uint64_t>(in.tellg());
  const uint64_t point_size = header_.point_count * (4 + 3 * 8);
  if (point_offset != header_size || point_offset > file_size ||
      point_size > file_size - point_offset ||
      payload_offset_ != point_offset + point_size ||
      index_offset < payload_offset_ || index_offset > file_size ||
      index_size != header_.keyframe_count * (4 + 8 + 8 + 8) ||
      index_size != file_size - index_offset)
    throw std::runtime_error("Invalid long-term map layout");
  point_table_offset_ = point_offset;
  in.seekg(static_cast<std::streamoff>(index_offset));
  index_.reserve(header_.keyframe_count);
  for (size_t i = 0; i < header_.keyframe_count; ++i) {
    IndexEntry entry;
    entry.id = Read<int32_t>(in);
    entry.timestamp = Read<int64_t>(in);
    entry.payload_offset = Read<uint64_t>(in);
    entry.payload_size = Read<uint64_t>(in);
    if (entry.id < 0 || (i && entry.id <= index_.back().id) ||
        entry.payload_offset < payload_offset_ ||
        entry.payload_offset > index_offset ||
        entry.payload_size < kKeyframeHeaderSize ||
        entry.payload_size > index_offset - entry.payload_offset)
      throw std::runtime_error("Invalid long-term map index");
    index_.push_back(entry);
  }
  timestamp_index_.resize(index_.size());
  std::iota(timestamp_index_.begin(), timestamp_index_.end(), 0);
  std::sort(timestamp_index_.begin(), timestamp_index_.end(),
            [&](size_t left, size_t right) {
              return index_[left].payload_offset < index_[right].payload_offset;
            });
  uint64_t next_payload = payload_offset_;
  for (auto i : timestamp_index_) {
    const auto& entry = index_[i];
    if (entry.payload_offset != next_payload)
      throw std::runtime_error("Overlapping or missing long-term payload");
    next_payload += entry.payload_size;
  }
  if (next_payload != index_offset)
    throw std::runtime_error("Long-term payload does not fill its section");
  std::stable_sort(timestamp_index_.begin(), timestamp_index_.end(),
                   [&](size_t left, size_t right) {
                     return std::tie(index_[left].timestamp, index_[left].id) <
                            std::tie(index_[right].timestamp, index_[right].id);
                   });
}
bool LongTermMapReader::HasKeyframe(int id) const {
  return std::any_of(index_.begin(), index_.end(),
                     [&](const IndexEntry& entry) { return entry.id == id; });
}
int64_t LongTermMapReader::KeyframeTimestamp(int id) const {
  const auto it = std::lower_bound(
      index_.begin(), index_.end(), id,
      [](const IndexEntry& entry, int value) { return entry.id < value; });
  if (it == index_.end() || it->id != id)
    throw std::runtime_error("Unknown long-term keyframe ID");
  return it->timestamp;
}
std::vector<int> LongTermMapReader::KeyframeIds() const {
  std::vector<int> ids;
  ids.reserve(index_.size());
  for (const auto& entry : index_) ids.push_back(entry.id);
  return ids;
}
std::vector<int> LongTermMapReader::NearestKeyframeIds(int64_t timestamp,
                                                       size_t limit) const {
  const auto begin = timestamp_index_.begin();
  const auto end = timestamp_index_.end();
  auto after =
      std::lower_bound(begin, end, timestamp, [&](size_t key, int64_t target) {
        return index_[key].timestamp < target;
      });
  auto before = after;
  std::vector<int> ids;
  ids.reserve(std::min(limit, index_.size()));
  while (ids.size() < limit && (before != begin || after != end)) {
    // Unsigned distances avoid overflow even at opposite int64_t limits.
    if (before != begin &&
        (after == end ||
         static_cast<uint64_t>(timestamp) -
                 static_cast<uint64_t>(index_[*std::prev(before)].timestamp) <=
             static_cast<uint64_t>(index_[*after].timestamp) -
                 static_cast<uint64_t>(timestamp))) {
      ids.push_back(index_[*--before].id);
    } else {
      ids.push_back(index_[*after++].id);
    }
  }
  return ids;
}
LongTermKeyframe LongTermMapReader::ReadKeyframe(int id,
                                                 size_t max_descriptor_bytes,
                                                 size_t max_points) const {
  const auto it = std::lower_bound(
      index_.begin(), index_.end(), id,
      [](const IndexEntry& entry, int value) { return entry.id < value; });
  if (it == index_.end() || it->id != id)
    throw std::runtime_error("Unknown long-term keyframe ID");
  std::ifstream in(path_, std::ios::binary);
  if (!in) throw std::runtime_error("Cannot open long-term map");
  in.seekg(static_cast<std::streamoff>(it->payload_offset));
  LongTermKeyframe keyframe;
  keyframe.id = Read<int32_t>(in);
  keyframe.timestamp = Read<int64_t>(in);
  if (keyframe.id != id || keyframe.timestamp != it->timestamp)
    throw std::runtime_error("Long-term keyframe index mismatch");
  keyframe.pose = ReadPose(in);
  const uint32_t points = Read<uint32_t>(in);
  if (points > kMaxPointsPerKeyframe ||
      points > (it->payload_size - kKeyframeHeaderSize) / sizeof(int32_t))
    throw std::runtime_error("Invalid long-term point layout");
  if (points > max_points)
    throw LongTermReadLimit("Long-term keyframe point read exceeds limit");
  keyframe.point_ids.resize(points);
  for (auto& point : keyframe.point_ids) {
    point = Read<int32_t>(in);
    if (point < 0 || static_cast<size_t>(point) >= header_.point_count)
      throw std::runtime_error("Invalid long-term point ID");
  }
  const int32_t rows = Read<int32_t>(in);
  const int32_t cols = Read<int32_t>(in);
  const int32_t type = Read<int32_t>(in);
  const uint64_t bytes = Read<uint64_t>(in);
  if (rows < 0 || cols < 0 || type != CV_8UC1 ||
      static_cast<uint64_t>(rows) != points || bool(rows) != bool(cols) ||
      bytes != static_cast<uint64_t>(rows) * static_cast<uint64_t>(cols) ||
      bytes != it->payload_size - kKeyframeHeaderSize -
                   static_cast<uint64_t>(points) * sizeof(int32_t))
    throw std::runtime_error("Long-term descriptor layout mismatch");
  if (bytes > max_descriptor_bytes)
    throw LongTermReadLimit("Long-term descriptor read exceeds limit");
  if (bytes) {
    keyframe.descriptors.create(rows, cols, type);
    in.read(reinterpret_cast<char*>(keyframe.descriptors.data),
            static_cast<std::streamsize>(bytes));
    if (!in) throw std::runtime_error("Truncated long-term descriptors");
  }
  return keyframe;
}
LongTermPoint LongTermMapReader::ReadPoint(int id) const {
  if (id < 0 || static_cast<size_t>(id) >= header_.point_count)
    throw std::runtime_error("Unknown long-term point ID");
  std::ifstream in(path_, std::ios::binary);
  if (!in) throw std::runtime_error("Cannot open long-term map");
  in.seekg(static_cast<std::streamoff>(
      point_table_offset_ + static_cast<uint64_t>(id) * (4 + 3 * 8)));
  LongTermPoint point;
  point.id = Read<int32_t>(in);
  if (point.id != id)
    throw std::runtime_error("Long-term point table mismatch");
  for (int j = 0; j < 3; ++j) point.position[j] = Read<double>(in);
  if (!point.position.allFinite())
    throw std::runtime_error("Nonfinite long-term point");
  if (!point.position.allFinite())
    throw std::runtime_error("Nonfinite long-term point");
  return point;
}
}  // namespace keyframe
