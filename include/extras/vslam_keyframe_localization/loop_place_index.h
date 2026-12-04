#pragma once

#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "extras/vslam_keyframe_localization/loop_bow.h"

namespace keyframe {

struct LoopPlace {
  int frame = -1;
  int ordinal = -1;
  int64_t timestamp = 0;
  double score = 0.0;
};

class LoopPlaceIndex {
 public:
  void Insert(int frame, int ordinal, int64_t timestamp,
              const LoopWords& words);
  std::vector<LoopPlace> Query(const LoopWords& words, int64_t timestamp,
                               size_t limit = 10, int current_ordinal = -1,
                               size_t recent_ordinal_window = 0) const;
  void Clear();

 private:
  struct Record {
    int frame = -1;
    int ordinal = -1;
    int64_t timestamp = 0;
  };

  struct Posting {
    size_t record_index;
    float weight;
  };

  std::vector<Record> records_;
  std::unordered_set<int> frame_ids_;
  std::unordered_map<uint32_t, std::vector<Posting>> inverted_index_;
};

}  // namespace keyframe
