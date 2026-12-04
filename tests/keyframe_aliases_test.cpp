#include <algorithm>
#include <cstdint>
#include <iostream>
#include <map>
#include <numeric>
#include <queue>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

#include "extras/vslam_keyframe_localization/aliases.h"

namespace {
using keyframe::AliasBuilder;
using keyframe::AliasRevision;
using keyframe::AliasUnion;
using keyframe::MapCoordinateEpoch;

void Check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

bool IsUnion(const std::optional<AliasUnion>& actual, int keep, int retire) {
  return actual && actual->keep == keep && actual->retire == retire;
}

template <typename Expected, typename Function>
void ThrowsAs(Function function, const char* message) {
  bool threw = false;
  try {
    function();
  } catch (const Expected&) {
    threw = true;
  } catch (...) {
  }
  Check(threw, message);
}

void CheckMembers(const AliasRevision& revision, int point,
                  const std::vector<int>& expected) {
  Check(revision.Members(point) == expected, "Alias members must be complete");
  for (int member : expected)
    Check(revision.Canonical(member) == expected.front(),
          "Public representative must be the minimum raw ID");
}

void TestRankRootDiffersFromPublicMinimum() {
  auto base = keyframe::MakeIdentityAliases({7, 10});
  AliasBuilder builder(base);
  Check(IsUnion(builder.Unite(10, 20), 10, 20),
        "First union must report minimum IDs");
  Check(IsUnion(builder.Unite(30, 40), 30, 40),
        "Second union must report minimum IDs");
  Check(IsUnion(builder.Unite(10, 30), 10, 30),
        "Equal-rank union must report minimum IDs");
  Check(IsUnion(builder.Unite(1, 10), 1, 10),
        "Rank root must remain independent of public minimum");
  Check(builder.Canonical(40) == 1,
        "Canonical lookup must return minimum rather than rank root");
  Check(builder.Members(30) == std::vector<int>({1, 10, 20, 30, 40}),
        "Union must retain all raw class members");
  const auto revision = builder.Freeze();
  Check(revision->epoch().global_epoch == 11,
        "Freeze must advance the proposal epoch once");
  CheckMembers(*revision, 20, {1, 10, 20, 30, 40});
  Check(base->Canonical(40) == 40,
        "A proposal must not mutate its immutable base");
}

void TestIndependentConnectedComponentOracle() {
  auto base = keyframe::MakeIdentityAliases({3, 0});
  AliasBuilder builder(base);
  std::map<int, std::vector<int>> graph;
  for (int id = 0; id < 80; ++id) graph[id] = {};
  std::uint32_t state = 0x51a7U;
  for (int i = 0; i < 180; ++i) {
    state = state * 1664525U + 1013904223U;
    const int first = static_cast<int>((state >> 8) % 80);
    state = state * 1664525U + 1013904223U;
    const int second = static_cast<int>((state >> 8) % 80);
    const auto outcome = builder.Unite(first, second);
    if (outcome) {
      graph[first].push_back(second);
      graph[second].push_back(first);
    } else {
      Check(first == second ||
                builder.Canonical(first) == builder.Canonical(second),
            "A no-op union must already connect the requested IDs");
    }
  }
  for (int id = 0; id < 80; ++id) {
    std::vector<int> expected;
    std::vector<bool> visited(80, false);
    std::queue<int> pending;
    pending.push(id);
    visited[id] = true;
    while (!pending.empty()) {
      const int current = pending.front();
      pending.pop();
      expected.push_back(current);
      for (int neighbor : graph[current]) {
        if (!visited[neighbor]) {
          visited[neighbor] = true;
          pending.push(neighbor);
        }
      }
    }
    std::sort(expected.begin(), expected.end());
    Check(builder.Canonical(id) == expected.front(),
          "Sparse classes must match independent connected components");
    Check(builder.Members(id) == expected,
          "Sparse member lists must match independent connected components");
  }
}

void TestMaterializedBaseAndSparseCompaction() {
  auto identity = keyframe::MakeIdentityAliases({9, 0});
  AliasBuilder first(identity);
  first.Unite(100, 101);
  first.Unite(102, 103);
  first.Unite(101, 103);
  first.Unite(200, 201);
  const auto sparse = first.Freeze();
  Check(!sparse->materialized(), "Freeze must retain a sparse proposal");
  ThrowsAs<std::invalid_argument>([&] { AliasBuilder invalid(sparse); },
                                  "A new proposal must reject a sparse base");

  const auto compacted = keyframe::MaterializeAliases(sparse);
  Check(compacted->materialized(),
        "Compaction must produce a materialized root");
  Check(compacted->epoch().global_epoch == sparse->epoch().global_epoch,
        "Compaction must preserve the proposal epoch");
  CheckMembers(*compacted, 103, {100, 101, 102, 103});
  Check(keyframe::MaterializeAliases(compacted) == compacted,
        "Materialized roots may be returned unchanged");

  AliasBuilder second(compacted);
  Check(second.Canonical(102) == 100,
        "A fresh proposal must see all compacted aliases");
  second.Unite(1, 100);
  const auto next = second.Freeze();
  CheckMembers(*next, 103, {1, 100, 101, 102, 103});
  CheckMembers(*compacted, 100, {100, 101, 102, 103});
  CheckMembers(*next, 200, {200, 201});

  const auto compacted_next = keyframe::MaterializeAliases(next);
  Check(compacted_next->materialized(),
        "A second proposal must materialize successfully");
  Check(compacted_next->epoch().session == next->epoch().session &&
            compacted_next->epoch().global_epoch == next->epoch().global_epoch,
        "Second compaction must preserve its proposal epoch");
  CheckMembers(*compacted_next, 103, {1, 100, 101, 102, 103});
  CheckMembers(*compacted_next, 200, {200, 201});
  Check(compacted_next->Canonical(103) == 1 &&
            compacted_next->Canonical(201) == 200,
        "Second compaction must preserve both class minima");
  CheckMembers(*compacted, 103, {100, 101, 102, 103});
  CheckMembers(*next, 201, {200, 201});
}

void TestIdentityNoopAndSparseIDs() {
  ThrowsAs<std::invalid_argument>([] { keyframe::MakeIdentityAliases({0, 0}); },
                                  "Identity roots must reject a zero session");
  ThrowsAs<std::invalid_argument>(
      [] { keyframe::MaterializeAliases(nullptr); },
      "Materialization must reject a null revision");
  auto identity = keyframe::MakeIdentityAliases({11, UINT64_MAX});
  Check(identity->materialized(), "Identity root must be materialized");
  Check(identity->known_max_id() == -1,
        "Untouched identity aliases must retain no point IDs");
  Check(identity->Canonical(2000000000) == 2000000000,
        "Large sparse IDs must remain implicit identities");
  Check(identity->Members(2000000000) == std::vector<int>({2000000000}),
        "Unknown IDs must expose singleton membership");
  ThrowsAs<std::invalid_argument>([&] { identity->Canonical(-1); },
                                  "Negative canonical queries must reject IDs");
  ThrowsAs<std::invalid_argument>([&] { identity->Members(-2); },
                                  "Negative member queries must reject IDs");
  ThrowsAs<std::overflow_error>([&] { AliasBuilder cannot_advance(identity); },
                                "Maximum epoch must not be advanced");

  auto base = keyframe::MakeIdentityAliases({11, 4});
  AliasBuilder untouched(base);
  Check(!untouched.Unite(900000000, 900000000),
        "Same-ID union must not retain an otherwise unknown identity");
  Check(untouched.Freeze()->known_max_id() == -1,
        "A no-op union must not raise the retained-ID bound");

  AliasBuilder builder(base);
  Check(!builder.Unite(2000000000, 2000000000),
        "Same-ID union must not create an alias");
  Check(IsUnion(builder.Unite(2000000000, 17), 17, 2000000000),
        "Large sparse ID must union without a dense allocation");
  const auto sparse = builder.Freeze();
  Check(sparse->known_max_id() == 2000000000,
        "Known maximum must include retained raw IDs");
  CheckMembers(*sparse, 2000000000, {17, 2000000000});
}

void TestEmptyFreezeAndClosedBuilder() {
  auto base = keyframe::MakeIdentityAliases({2, 12});
  AliasBuilder builder(base);
  const auto empty = builder.Freeze();
  Check(empty->epoch().global_epoch == 13,
        "Empty Freeze must still advance the proposal epoch");
  Check(!empty->materialized(),
        "Empty proposal remains sparse until compacted");
  Check(keyframe::MaterializeAliases(empty)->epoch().global_epoch == 13,
        "Compaction must not advance an empty proposal epoch");
  ThrowsAs<std::logic_error>([&] { builder.Canonical(0); },
                             "Closed builder queries must reject");
  ThrowsAs<std::logic_error>([&] { builder.Members(0); },
                             "Closed builder members must reject");
  ThrowsAs<std::logic_error>([&] { builder.Unite(1, 2); },
                             "Closed builder unions must reject");
  ThrowsAs<std::logic_error>([&] { builder.Freeze(); },
                             "Closed builder cannot freeze twice");
}

void TestBuilderValidationAfterValidUse() {
  ThrowsAs<std::invalid_argument>([] { AliasBuilder invalid(nullptr); },
                                  "A builder must reject a null base");

  auto base = keyframe::MakeIdentityAliases({5, 8});
  AliasBuilder builder(base);
  Check(
      builder.Canonical(7) == 7 && builder.Members(7) == std::vector<int>({7}),
      "A valid builder must admit normal queries");
  Check(IsUnion(builder.Unite(7, 9), 7, 9),
        "A valid builder must admit a normal union before invalid input");
  const std::vector<int> expected_members{7, 9};
  const auto unchanged = [&] {
    Check(builder.Canonical(7) == 7 && builder.Canonical(9) == 7 &&
              builder.Members(7) == expected_members,
          "Rejected IDs must leave the open builder unchanged");
  };

  ThrowsAs<std::invalid_argument>(
      [&] { builder.Canonical(-1); },
      "Open builder Canonical must reject negatives");
  unchanged();
  ThrowsAs<std::invalid_argument>([&] { builder.Members(-1); },
                                  "Open builder Members must reject negatives");
  unchanged();
  ThrowsAs<std::invalid_argument>([&] { builder.Unite(-1, 12); },
                                  "Unite must reject a negative first ID");
  unchanged();
  ThrowsAs<std::invalid_argument>([&] { builder.Unite(12, -1); },
                                  "Unite must reject a negative second ID");
  unchanged();

  Check(IsUnion(builder.Unite(20, 30), 20, 30),
        "A valid builder must remain usable after rejected IDs");
  unchanged();
}

void TestDescendingLargeUnionChain() {
  auto base = keyframe::MakeIdentityAliases({1, 0});
  AliasBuilder builder(base);
  for (int id = 10000; id > 1; --id) builder.Unite(id, id - 1);
  const auto members = builder.Members(5000);
  Check(members.size() == 10000 && members.front() == 1 &&
            members.back() == 10000,
        "Long union sequences must preserve complete sorted membership");
  Check(builder.Canonical(10000) == 1,
        "Long union sequences must preserve the public minimum");
}

static_assert(!std::is_copy_constructible<AliasRevision>::value,
              "AliasRevision must not be copy constructible");
static_assert(!std::is_move_constructible<AliasRevision>::value,
              "AliasRevision must not be move constructible");
static_assert(!std::is_copy_assignable<AliasRevision>::value,
              "AliasRevision must not be copy assignable");
static_assert(!std::is_move_assignable<AliasRevision>::value,
              "AliasRevision must not be move assignable");
static_assert(!std::is_copy_constructible<AliasBuilder>::value,
              "AliasBuilder must not be copy constructible");
static_assert(!std::is_move_constructible<AliasBuilder>::value,
              "AliasBuilder must not be move constructible");
static_assert(!std::is_copy_assignable<AliasBuilder>::value,
              "AliasBuilder must not be copy assignable");
static_assert(!std::is_move_assignable<AliasBuilder>::value,
              "AliasBuilder must not be move assignable");

}  // namespace

int main() {
  try {
    TestRankRootDiffersFromPublicMinimum();
    TestIndependentConnectedComponentOracle();
    TestMaterializedBaseAndSparseCompaction();
    TestIdentityNoopAndSparseIDs();
    TestEmptyFreezeAndClosedBuilder();
    TestBuilderValidationAfterValidUse();
    TestDescendingLargeUnionChain();
    std::cout << "keyframe_aliases_test passed\n";
  } catch (const std::exception& error) {
    std::cerr << "keyframe_aliases_test: " << error.what() << '\n';
    return 1;
  }
}
