#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <opencv2/core.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include "extras/vslam_keyframe_localization/global_loop_detector.h"
#include "extras/vslam_keyframe_localization/loop_bow.h"
#include "extras/vslam_keyframe_localization/loop_place_index.h"

namespace {
using keyframe::Camera;
using keyframe::GlobalLoopDetector;
using keyframe::LoopPlaceIndex;
using keyframe::LoopVocabulary;
using keyframe::LoopWords;
using keyframe::StereoFrame;
using keyframe::StereoImages;

void Check(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

void MissingVocabularyFails() {
  const char* expected_fbow = std::getenv("KEYFRAME_EXPECT_FBOW");
  if (expected_fbow != nullptr) {
    const bool expected_available = std::string(expected_fbow) == "1";
    Check(LoopVocabulary::Available() == expected_available,
          "FBoW availability must match the CMake dependency configuration");
  }
  bool threw = false;
  try {
    LoopVocabulary vocabulary("/path/that/does/not/exist/orb.fbow");
  } catch (const std::exception&) {
    threw = true;
  }
  Check(threw, "A missing vocabulary must fail explicitly");
}

void DescriptorTypeRejected() {
  if (!LoopVocabulary::Available()) return;
  const char* vocabulary_path = std::getenv("KEYFRAME_LOOP_TEST_VOCABULARY");
  if (vocabulary_path == nullptr) return;
  Check(std::filesystem::exists(vocabulary_path),
        "The configured FBoW test vocabulary path must exist");
  LoopVocabulary vocabulary(vocabulary_path);
  cv::Mat wrong_type(2, 32, CV_32F, cv::Scalar(0));
  bool threw = false;
  try {
    vocabulary.Transform(wrong_type);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  Check(threw, "The ORB vocabulary must reject non-CV_8U descriptors");
  Check(vocabulary.Transform(cv::Mat(0, 32, CV_8U)).empty(),
        "An empty descriptor matrix must produce an empty BoW vector");
  const cv::Mat descriptors(2, 32, CV_8U, cv::Scalar(0));
  const LoopWords transformed = vocabulary.Transform(descriptors);
  Check(!transformed.empty(),
        "The fixed ORB vocabulary must transform real descriptor rows");
  for (const auto& word : transformed) {
    Check(std::isfinite(word.second) && word.second > 0.0F,
          "Vocabulary output must contain finite positive weights");
  }
}

void TruncatedVocabularyRejected() {
  if (!LoopVocabulary::Available()) return;
  const char* vocabulary_path = std::getenv("KEYFRAME_LOOP_TEST_VOCABULARY");
  if (vocabulary_path == nullptr) return;
  Check(std::filesystem::is_regular_file(vocabulary_path),
        "The configured FBoW test vocabulary must be a regular file");

  const auto suffix =
      std::chrono::steady_clock::now().time_since_epoch().count();
  const auto temporary_directory =
      std::filesystem::temp_directory_path() /
      ("keyframe_loop_bad_vocab_" + std::to_string(suffix));
  std::filesystem::create_directories(temporary_directory);
  const auto truncated = temporary_directory / "truncated.fbow";
  std::filesystem::copy_file(vocabulary_path, truncated);
  const uintmax_t original_size = std::filesystem::file_size(truncated);
  Check(original_size > 128, "The test vocabulary must contain payload data");
  std::filesystem::resize_file(truncated, original_size - 1);

  bool threw = false;
  try {
    LoopVocabulary vocabulary(truncated);
  } catch (const std::exception&) {
    threw = true;
  }
  std::error_code cleanup_error;
  std::filesystem::remove_all(temporary_directory, cleanup_error);
  Check(!cleanup_error, "The temporary malformed vocabulary must be removed");
  Check(threw, "A vocabulary truncated by one byte must be rejected safely");
}

void MalformedVocabularyHeaderRejected() {
  if (!LoopVocabulary::Available()) return;
  const auto suffix =
      std::chrono::steady_clock::now().time_since_epoch().count();
  const auto temporary_directory =
      std::filesystem::temp_directory_path() /
      ("keyframe_loop_bad_header_" + std::to_string(suffix));
  std::filesystem::create_directories(temporary_directory);
  const auto malformed = temporary_directory / "malformed.fbow";
  {
    std::ofstream output(malformed, std::ios::binary);
    const std::vector<unsigned char> invalid_header(128, 0);
    output.write(reinterpret_cast<const char*>(invalid_header.data()),
                 invalid_header.size());
    Check(static_cast<bool>(output),
          "The malformed vocabulary fixture must be written");
  }

  bool threw = false;
  try {
    LoopVocabulary vocabulary(malformed);
  } catch (const std::exception&) {
    threw = true;
  }
  std::error_code cleanup_error;
  std::filesystem::remove_all(temporary_directory, cleanup_error);
  Check(!cleanup_error, "The temporary malformed header must be removed");
  Check(threw, "A vocabulary with an invalid magic header must be rejected");
}

void FbowL2ScoreIsPreserved() {
  const double score = LoopVocabulary::Score({{4, 1.0F}}, {{4, 0.5F}});
  Check(std::abs(score - (1.0 - std::sqrt(0.5))) < 1e-6,
        "The adapter must preserve the FBoW L2 similarity score");
}

void ScoreRejectsInvalidWeights() {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float infinity = std::numeric_limits<float>::infinity();
  const std::vector<float> invalid_weights{nan, infinity, -1.0F};
  for (const float invalid : invalid_weights) {
    const std::vector<std::pair<LoopWords, LoopWords>> inputs = {
        {{{1, invalid}}, {{1, 1.0F}}},
        {{{1, 1.0F}}, {{1, invalid}}},
        {{{1, 1.0F}, {2, invalid}}, {{1, 1.0F}}},
        {{{1, 1.0F}}, {{1, 1.0F}, {2, invalid}}},
    };
    for (const auto& input : inputs) {
      bool threw = false;
      try {
        (void)LoopVocabulary::Score(input.first, input.second);
      } catch (const std::invalid_argument&) {
        threw = true;
      }
      Check(threw,
            "Score must reject invalid weights in either input, including "
            "non-shared words");
    }
  }
}

void QueryBeforeInsert() {
  LoopPlaceIndex index;
  Check(index.Query({{1, 1.0F}}, 20000000000LL).empty(),
        "An empty place index must have no candidates");
}

void StableTopTen() {
  LoopPlaceIndex index;
  const LoopWords words{{1, 1.0F}};
  for (int frame = 14; frame >= 0; --frame)
    index.Insert(frame, frame * 2, 0, words);

  const auto places = index.Query(words, 10000000000LL);
  Check(places.size() == 10, "The default query limit must be ten");
  for (size_t i = 0; i < places.size(); ++i) {
    Check(places[i].frame == static_cast<int>(i),
          "Equal-score candidates must use ascending frame IDs as a tie break");
    Check(places[i].ordinal == static_cast<int>(i) * 2,
          "Place metadata must survive inverted-index retrieval");
    Check(std::isfinite(places[i].score), "Candidate score must be finite");
  }
}

void QueryMatchesPairwiseVocabularyScore() {
  constexpr int64_t kQueryTime = 20000000000LL;
  constexpr int64_t kMinimumAge = 10000000000LL;
  const LoopWords query{{1, .38F}, {3, .41F}, {5, 0.0F}, {9, .27F}};
  struct IndexedFrame {
    int frame;
    int ordinal;
    int64_t timestamp;
    LoopWords words;
  };
  const std::vector<IndexedFrame> indexed{
      {31, 2, 0, {{1, .41F}, {3, .38F}, {4, .90F}}},
      {7, 8, kQueryTime - kMinimumAge, {{1, .41F}, {3, .38F}}},
      {12, 4, kQueryTime - kMinimumAge + 1, {{1, 4.0F}}},
      {8, 15, 0, {{9, 4.5F}}},
      {3, 1, 0, {{5, 2.0F}, {99, 1.0F}}},
      {24, 3, 0, {{1, .1021F}, {9, .4443F}}},
      {6, 5, 0, {{1, 0.0F}, {3, .13432F}}},
      {9, 0, 0, {{1, 5.0F}, {3, 6.0F}}}};

  LoopPlaceIndex index;
  for (const auto& frame : indexed)
    index.Insert(frame.frame, frame.ordinal, frame.timestamp, frame.words);

  std::vector<keyframe::LoopPlace> expected;
  for (const auto& frame : indexed) {
    if (kQueryTime - frame.timestamp < kMinimumAge || frame.ordinal >= 15)
      continue;
    const double score = LoopVocabulary::Score(query, frame.words);
    if (score > 0.0)
      expected.push_back({frame.frame, frame.ordinal, frame.timestamp, score});
  }
  std::sort(expected.begin(), expected.end(), [](const auto& a, const auto& b) {
    if (a.score != b.score) return a.score > b.score;
    return a.frame < b.frame;
  });

  for (const size_t limit : {1u, 3u, 20u}) {
    const auto actual = index.Query(query, kQueryTime, limit, 20, 5);
    Check(actual.size() == std::min(limit, expected.size()),
          "The ranking must include the expected number of eligible places");
    for (size_t i = 0; i < actual.size(); ++i)
      Check(actual[i].frame == expected[i].frame &&
                actual[i].ordinal == expected[i].ordinal &&
                actual[i].timestamp == expected[i].timestamp &&
                actual[i].score == expected[i].score,
            "Postings must reproduce exact pairwise scores and tie order");
  }
}

void FullWidthRecentWindowExcludesAllCandidates() {
  LoopPlaceIndex index;
  const LoopWords words{{7, 1.0F}};
  index.Insert(1, 0, 0, words);
  Check(index
            .Query(words, 10000000000LL, 10, 1,
                   std::numeric_limits<size_t>::max())
            .empty(),
        "The full-width recent window must exclude every historical ordinal");
}

void RecentExcludedAtStrictTenSecondBoundary() {
  LoopPlaceIndex index;
  const LoopWords words{{7, 1.0F}};
  index.Insert(1, 0, 10000000000LL, words);
  index.Insert(2, 1, 10000000001LL, words);
  index.Insert(3, 2, 10000000002LL, words);
  const auto places = index.Query(words, 20000000000LL);
  Check(places.size() == 1 && places.front().frame == 1,
        "Candidates less than ten seconds old must be excluded; the exact "
        "boundary must remain eligible");
}

void EmptyWordsAndDuplicateFrames() {
  LoopPlaceIndex index;
  index.Insert(1, 0, 0, {{1, 1.0F}});
  Check(index.Query({}, 10000000000LL).empty(),
        "An empty query BoW must return no candidates");
  bool threw = false;
  try {
    index.Insert(1, 1, 20000000000LL, {{2, 1.0F}});
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  Check(threw, "Inserting a frame twice must fail explicitly");
}

void NonFiniteWeightsRejected() {
  LoopPlaceIndex index;
  bool threw = false;
  try {
    index.Insert(1, 0, 0, {{1, std::numeric_limits<float>::quiet_NaN()}});
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  Check(threw, "The inverted index must reject non-finite word weights");
}

void ClearIndex() {
  LoopPlaceIndex index;
  index.Insert(1, 0, 0, {{1, 1.0F}});
  index.Clear();
  Check(index.Query({{1, 1.0F}}, 10000000000LL).empty(),
        "Clear must remove all frame records and inverted postings");
  index.Insert(1, 0, 0, {{1, 1.0F}});
  Check(index.Query({{1, 1.0F}}, 10000000000LL).size() == 1,
        "A cleared index must accept frame IDs again");
}

std::filesystem::path TestVocabularyPath() {
  const char* path = std::getenv("KEYFRAME_LOOP_TEST_VOCABULARY");
  if (path == nullptr || !LoopVocabulary::Available()) return {};
  return path;
}

StereoImages RepeatedStereoImage() {
  StereoImages images;
  images.left.create(240, 320, CV_8U);
  cv::RNG rng(0x51a7);
  rng.fill(images.left, cv::RNG::UNIFORM, 0, 256);
  images.right = cv::Mat::zeros(images.left.size(), CV_8U);
  images.left(cv::Rect(8, 0, 312, 240))
      .copyTo(images.right(cv::Rect(0, 0, 312, 240)));
  return images;
}

StereoFrame TimedFrame(int id, int64_t seconds, double far_translation) {
  StereoFrame frame;
  frame.id = id;
  frame.timestamp = seconds * 1000000000LL;
  frame.pose.translation.x() = far_translation;
  return frame;
}

void ThreeQueriesConfirmIndependentOfPosition() {
  const auto vocabulary_path = TestVocabularyPath();
  if (vocabulary_path.empty()) return;
  Camera camera{250, 250, 160, 120, 0.12};
  GlobalLoopDetector detector(camera, vocabulary_path);
  const StereoImages images = RepeatedStereoImage();
  Check(detector.QueryAndRemember(images, TimedFrame(0, 0, 0), 0).empty(),
        "The first frame must be remembered after the empty history query");
  Check(detector.QueryAndRemember(images, TimedFrame(1, 10, 100), 10).empty(),
        "The first historical hit must not be confirmed");
  Check(detector.QueryAndRemember(images, TimedFrame(2, 11, -100), 11).empty(),
        "The second historical hit must not be confirmed");
  const auto confirmed =
      detector.QueryAndRemember(images, TimedFrame(3, 12, 1000), 12);
  Check(!confirmed.empty() && confirmed.front().frame == 0,
        "Three consecutive hits must confirm the old visual place despite a "
        "large estimated-position difference");
  const auto& features = detector.Features(3);
  Check(features.descriptors.rows ==
                static_cast<int>(features.keypoints.size()) &&
            features.keypoints.size() == features.observations.size() &&
            features.keypoints.size() == features.camera_points.size() &&
            features.keypoints.size() == features.depth_valid.size(),
        "Every extracted measurement array must align with descriptor rows");
  Check(features.descriptors.isContinuous(),
        "Cached descriptor storage must be contiguous and owned");
  Check(features.image_size == images.left.size(),
        "The feature record must retain image dimensions");
}

void NeighboringCandidateGroupsIntersect() {
  const auto vocabulary_path = TestVocabularyPath();
  if (vocabulary_path.empty()) return;
  Camera camera{250, 250, 160, 120, 0.12};
  GlobalLoopDetector detector(camera, vocabulary_path);
  const StereoImages images = RepeatedStereoImage();
  detector.QueryAndRemember(images, TimedFrame(0, 0, 0), 0);
  detector.QueryAndRemember(images, TimedFrame(6, 1, 0), 6);
  detector.QueryAndRemember(images, TimedFrame(10, 10, 0), 10);
  detector.QueryAndRemember(images, TimedFrame(11, 11, 0), 11);
  const auto confirmed =
      detector.QueryAndRemember(images, TimedFrame(12, 12, 0), 12);
  Check(confirmed.size() == 2 && confirmed[0].frame == 0 &&
            confirmed[1].frame == 6,
        "Candidate groups whose keyframe neighborhoods intersect must form "
        "one consistent place");
}

void RestartClearsAndCooldownTenNewKeyframes() {
  const auto vocabulary_path = TestVocabularyPath();
  if (vocabulary_path.empty()) return;
  Camera camera{250, 250, 160, 120, 0.12};
  GlobalLoopDetector detector(camera, vocabulary_path);
  const StereoImages images = RepeatedStereoImage();
  detector.QueryAndRemember(images, TimedFrame(0, 0, 0), 0);
  detector.QueryAndRemember(images, TimedFrame(1, 10, 0), 10);
  detector.QueryAndRemember(images, TimedFrame(2, 11, 0), 11);
  Check(!detector.QueryAndRemember(images, TimedFrame(3, 12, 0), 12).empty(),
        "The setup must confirm a three-query place");
  detector.Accepted(12);
  for (int ordinal = 13; ordinal < 22; ++ordinal) {
    const int id = ordinal;
    Check(detector.QueryAndRemember(images, TimedFrame(id, ordinal, 0), ordinal)
              .empty(),
          "No candidate may be emitted before ten new keyframes elapse");
  }
  Check(!detector.QueryAndRemember(images, TimedFrame(22, 22, 0), 22).empty(),
        "A continuous candidate may emit at the ten-keyframe boundary");
  Check(detector.Features(22).frame == 22,
        "A remembered keyframe must have an accessible feature record");
  detector.Clear();
  Check(detector.QueryAndRemember(images, TimedFrame(0, 0, 0), 0).empty(),
        "Clear must remove index, feature cache, and consistency state");
  bool missing_features_threw = false;
  try {
    (void)detector.Features(22);
  } catch (const std::out_of_range&) {
    missing_features_threw = true;
  }
  Check(missing_features_threw,
        "Cleared feature records must not remain accessible");
}

void ExtractionOwnsPixelsAndRestoresOpenCvRng() {
  const auto vocabulary_path = TestVocabularyPath();
  if (vocabulary_path.empty()) return;
  Camera camera{250, 250, 160, 120, 0.12};
  GlobalLoopDetector detector(camera, vocabulary_path);
  const StereoImages images = RepeatedStereoImage();
  cv::theRNG().state = 0x12345678;
  const uint64_t rng_before = cv::theRNG().state;
  detector.QueryAndRemember(images, TimedFrame(0, 0, 0), 0);
  Check(cv::theRNG().state == rng_before,
        "Feature extraction must restore global OpenCV RNG state on success");
  const auto& cached = detector.Features(0);
  const cv::Mat original = cached.descriptors.clone();
  cv::Mat mutable_image = images.left.clone();
  StereoImages mutable_images{mutable_image, images.right.clone()};
  mutable_images.left.setTo(0);
  Check(cv::countNonZero(cached.descriptors != original) == 0,
        "Cached descriptors must own their storage independently of input "
        "images");

  const uint64_t before_failure = cv::theRNG().state;
  bool invalid_image_threw = false;
  try {
    (void)keyframe::ExtractLoopFeatures(camera, {}, TimedFrame(9, 20, 0), 20);
  } catch (const std::invalid_argument&) {
    invalid_image_threw = true;
  }
  Check(invalid_image_threw,
        "Malformed stereo input must fail during feature extraction");
  Check(cv::theRNG().state == before_failure,
        "Feature extraction must restore global OpenCV RNG state on failure");

  bool duplicate_threw = false;
  try {
    detector.QueryAndRemember(images, TimedFrame(0, 20, 0), 20);
  } catch (const std::invalid_argument&) {
    duplicate_threw = true;
  }
  Check(duplicate_threw, "Duplicate frame insertion must fail explicitly");
  Check(cv::theRNG().state == before_failure,
        "Feature extraction must restore global OpenCV RNG state on failure");
}
}  // namespace

int main() {
  try {
    MissingVocabularyFails();
    DescriptorTypeRejected();
    TruncatedVocabularyRejected();
    MalformedVocabularyHeaderRejected();
    FbowL2ScoreIsPreserved();
    ScoreRejectsInvalidWeights();
    QueryBeforeInsert();
    StableTopTen();
    QueryMatchesPairwiseVocabularyScore();
    FullWidthRecentWindowExcludesAllCandidates();
    RecentExcludedAtStrictTenSecondBoundary();
    EmptyWordsAndDuplicateFrames();
    NonFiniteWeightsRejected();
    ClearIndex();
    ThreeQueriesConfirmIndependentOfPosition();
    NeighboringCandidateGroupsIntersect();
    RestartClearsAndCooldownTenNewKeyframes();
    ExtractionOwnsPixelsAndRestoresOpenCvRng();
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  std::cout << "Place-index tests passed\n";
  return 0;
}
