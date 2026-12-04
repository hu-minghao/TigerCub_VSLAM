#include "extras/vslam_keyframe_localization/loop_place_index.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace keyframe {
namespace {
constexpr int64_t kMinimumLoopAgeNanoseconds = 10000000000LL;

}  // namespace

void LoopPlaceIndex::Insert(int frame, int ordinal, int64_t timestamp,
                            const LoopWords& words) {
  if (frame_ids_.count(frame)) {
    throw std::invalid_argument("A keyframe can only be inserted once");
  }
  detail::ValidateLoopWords(words);

  const size_t record_index = records_.size();
  records_.push_back({frame, ordinal, timestamp});
  frame_ids_.insert(frame);
  for (const auto& entry : words) {
    if (entry.second > 0.0F)
      inverted_index_[entry.first].push_back({record_index, entry.second});
  }
}

std::vector<LoopPlace> LoopPlaceIndex::Query(
    const LoopWords& words, int64_t timestamp, size_t limit,
    int current_ordinal, size_t recent_ordinal_window) const {
  detail::ValidateLoopWords(words);
  if (limit == 0 || words.empty()) return {};

  // Ascending query word IDs give each record the same addition order as
  // pairwise scoring. Score only the shared words without rebuilding BoWs.
  std::vector<double> dots(records_.size(), 0.0);
  for (const auto& entry : words) {
    if (entry.second <= 0.0F) continue;
    const auto postings = inverted_index_.find(entry.first);
    if (postings == inverted_index_.end()) continue;
    for (const auto& posting : postings->second) {
#ifdef KEYFRAME_WITH_FBOW
      // FBoW rounds each product to float before summing in double.
      const float product = entry.second * posting.weight;
#else
      const double product = static_cast<double>(entry.second) * posting.weight;
#endif
      dots[posting.record_index] += product;
    }
  }

  std::vector<LoopPlace> places;
  for (size_t i = 0; i < records_.size(); ++i) {
    if (dots[i] == 0.0) continue;
    const auto& record = records_[i];
    const long double age = static_cast<long double>(timestamp) -
                            static_cast<long double>(record.timestamp);
    if (age < static_cast<long double>(kMinimumLoopAgeNanoseconds)) continue;
    if (current_ordinal >= 0 && recent_ordinal_window != 0) {
      const int64_t ordinal_age =
          static_cast<int64_t>(current_ordinal) - record.ordinal;
      if (ordinal_age <= 0 ||
          static_cast<uint64_t>(ordinal_age) <= recent_ordinal_window)
        continue;
    }
    const double score = 1.0 - std::sqrt(std::max(0.0, 1.0 - dots[i]));
    if (score > 0.0)
      places.push_back({record.frame, record.ordinal, record.timestamp, score});
  }

  const size_t count = std::min(places.size(), limit);
  std::partial_sort(places.begin(), places.begin() + count, places.end(),
                    [](const LoopPlace& lhs, const LoopPlace& rhs) {
                      if (lhs.score != rhs.score) return lhs.score > rhs.score;
                      return lhs.frame < rhs.frame;
                    });
  places.resize(count);
  return places;
}

void LoopPlaceIndex::Clear() {
  records_.clear();
  frame_ids_.clear();
  inverted_index_.clear();
}

}  // namespace keyframe
