#ifndef VSLAM_EXTRAS_ALIASES_H_
#define VSLAM_EXTRAS_ALIASES_H_

#include <memory>
#include <optional>
#include <vector>

#include "extras/vslam_keyframe_localization/map_coordinates.h"

namespace keyframe {
struct AliasUnion {
  int keep = -1;
  int retire = -1;
};

class AliasBuilder;
class AliasRevision {
 public:
  ~AliasRevision();
  AliasRevision(const AliasRevision&) = delete;
  AliasRevision& operator=(const AliasRevision&) = delete;
  AliasRevision(AliasRevision&&) = delete;
  AliasRevision& operator=(AliasRevision&&) = delete;

  MapCoordinateEpoch epoch() const noexcept;
  bool materialized() const noexcept;
  int known_max_id() const noexcept;
  int Canonical(int point) const;
  std::vector<int> Members(int point) const;

 private:
  struct Impl;
  explicit AliasRevision(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
  friend class AliasBuilder;
  friend std::shared_ptr<const AliasRevision> MakeIdentityAliases(
      MapCoordinateEpoch epoch);
  friend std::shared_ptr<const AliasRevision> MaterializeAliases(
      std::shared_ptr<const AliasRevision> revision);
};

std::shared_ptr<const AliasRevision> MakeIdentityAliases(
    MapCoordinateEpoch epoch);
std::shared_ptr<const AliasRevision> MaterializeAliases(
    std::shared_ptr<const AliasRevision> revision);

class AliasBuilder {
 public:
  explicit AliasBuilder(std::shared_ptr<const AliasRevision> base);
  ~AliasBuilder();
  AliasBuilder(const AliasBuilder&) = delete;
  AliasBuilder& operator=(const AliasBuilder&) = delete;
  AliasBuilder(AliasBuilder&&) = delete;
  AliasBuilder& operator=(AliasBuilder&&) = delete;

  int Canonical(int point) const;
  std::vector<int> Members(int point) const;
  std::optional<AliasUnion> Unite(int first, int second);
  std::shared_ptr<const AliasRevision> Freeze();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace keyframe

#endif
