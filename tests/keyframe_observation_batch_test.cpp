#include "keyframe_prepared_map_write_fixture.h"

namespace {
using namespace prepared_test;

void MergedMembershipAndRanges() {
  Fixture f;
  ObservationReadView before(f.oroot, &f.observations);
  auto pinned = before.RawObservations(10);
  const auto state = MapWriteTestPeer::State(f.geometry, f.observations);
  const auto generation = f.observations.generation();
  PreparedObservationWrite batch(
      f.observations,
      {Raw(10, {Obs(2, 11), Obs(2, 12)}), Raw(20, {Obs(2, 21), Obs(7)}, false),
       Raw(30, {Obs(1, 30), Obs(7)})});
  batch.Validate();
  Check(MapWriteTestPeer::State(f.geometry, f.observations) == state,
        "prepare and validate must leave exact records/postings unchanged");
  batch.Commit();
  Check(f.observations.generation() == generation + 1 &&
            f.observations.retained_frame_count() == 4 &&
            f.observations.posting_entry_count() == 6,
        "one batch advances generation once with final membership count");
  ObservationReadView after(f.oroot, &f.observations);
  Check(after.RawObservers(1) == std::vector<int>({30, 90, 91}) &&
            after.RawObservers(2) == std::vector<int>({10, 20}) &&
            after.RawObservers(7) == std::vector<int>({20, 30}) &&
            after.RawObservers(8).empty(),
        "all changed frames contribute to shared sorted unique postings");
  auto range = after.RawObservations(10);
  Check(range.size() == 2, "duplicate measurements remain in forward order");
  Payload(range.at(0), Obs(2, 11));
  Payload(range.at(1), Obs(2, 12));
  Payload(pinned.at(0), Obs(1, 10));
  Throws<std::logic_error>([&] { before.RawObservers(1); });
  Throws<std::logic_error>([&] { batch.Validate(); });
  Throws<std::logic_error>([&] { batch.Commit(); });
}

void RejectAndCancel() {
  for (int kind = 0; kind < 5; ++kind) {
    Fixture f;
    const auto state = MapWriteTestPeer::State(f.geometry, f.observations);
    ObservationReadView before(f.oroot, &f.observations);
    auto frames = std::vector<FrozenObservationFrame>{Raw(10, {Obs(2)})};
    if (kind == 0) frames.push_back(Raw(10, {}));
    if (kind == 1) frames.push_back(Raw(20, {}, false, 3, 1));
    if (kind == 2) frames.push_back(Raw(30, {}, true, 3, 2, 75));
    if (kind == 3) frames.push_back(Raw(20, {}, true));
    if (kind == 4) frames.push_back(Raw(20, {}, false, 1, 2));
    Throws<std::invalid_argument>([&] {
      PreparedObservationWrite rejected(f.observations, std::move(frames));
    });
    Check(MapWriteTestPeer::State(f.geometry, f.observations) == state,
          "late invalid metadata or duplicate IDs must publish no prefix");
    Payload(before.RawObservations(10).at(0), Obs(1, 10));
  }
  Fixture f;
  Throws<std::invalid_argument>(
      [&] { PreparedObservationWrite empty(f.observations, {}); });
  const auto state = MapWriteTestPeer::State(f.geometry, f.observations);
  {
    PreparedObservationWrite canceled(f.observations,
                                      {Raw(10, {}), Raw(30, {Obs(2)})});
    canceled.Validate();
  }
  Check(MapWriteTestPeer::State(f.geometry, f.observations) == state,
        "destroying a prepared batch leaves live index untouched");
}

void RangeOutlivesBatchAndOverlay() {
  auto range = [] {
    ObservationOverlay overlay(74);
    auto root = ObservationArchiveBuilder(74).Freeze(0);
    PreparedObservationWrite batch(overlay, {Raw(1, {Obs(7, 9)})});
    batch.Commit();
    auto result = ObservationReadView(root, &overlay).RawObservations(1);
    PreparedObservationWrite replacement(overlay, {Raw(1, {}, true, 4, 3)});
    replacement.Commit();
    return result;
  }();
  Payload(range.at(0), Obs(7, 9));
}

void BoundaryChecks() {
  Fixture f;
  PreparedObservationWrite stale(f.observations, {Raw(10, {})});
  f.observations.PutFrame(Raw(40, {Obs(4)}));
  const auto state = MapWriteTestPeer::State(f.geometry, f.observations);
  Throws<std::logic_error>([&] { stale.Validate(); });
  Throws<std::logic_error>([&] { stale.Commit(); });
  Check(MapWriteTestPeer::State(f.geometry, f.observations) == state,
        "stale token cannot install any record or posting");
  PreparedObservationWrite valid(f.observations, {Raw(10, {})});
  bool validate = false, commit = false;
  std::thread other([&] {
    try {
      valid.Validate();
    } catch (const std::logic_error&) {
      validate = true;
    }
    try {
      valid.Commit();
    } catch (const std::logic_error&) {
      commit = true;
    }
  });
  other.join();
  Check(validate && commit, "batch operations require preparing thread");
  valid.Commit();
  MapWriteTestPeer::Generation(f.observations, UINT64_MAX);
  Throws<std::overflow_error>([&] {
    PreparedObservationWrite exhausted(f.observations, {Raw(30, {})});
  });
}
}  // namespace

int main() {
  try {
    MergedMembershipAndRanges();
    RejectAndCancel();
    BoundaryChecks();
    RangeOutlivesBatchAndOverlay();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
