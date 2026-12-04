#ifndef VSLAM_EXTRAS_ALIASES_INTERNAL_H_
#define VSLAM_EXTRAS_ALIASES_INTERNAL_H_

#include <list>
#include <map>
#include <memory>
#include <vector>

#include "extras/vslam_keyframe_localization/aliases.h"

namespace keyframe {
struct AliasNode {
  int parent = -1;
  unsigned int rank = 0;
  int minimum = -1;
  std::list<int> base_classes;
};

struct AliasRevision::Impl {
  MapCoordinateEpoch epoch;
  bool materialized = true;
  int known_max_id = -1;
  std::map<int, int> id_to_min;
  std::map<int, std::vector<int>> members_by_min;
  std::shared_ptr<const AliasRevision> base;
  std::map<int, AliasNode> nodes;
};

struct AliasBuilder::Impl {
  std::shared_ptr<const AliasRevision> base;
  std::map<int, AliasNode> nodes;
  int known_max_id = -1;
  bool closed = false;
};

int SparseRoot(const std::map<int, AliasNode>& nodes, int key);
}  // namespace keyframe

#endif
