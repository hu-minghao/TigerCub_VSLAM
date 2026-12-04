#ifndef VSLAM_KEYFRAME_TEST_LOCALE_H_
#define VSLAM_KEYFRAME_TEST_LOCALE_H_

#include <locale>
#include <string>

namespace keyframe_test {
namespace detail {
class GroupedDigits : public std::numpunct<char> {
 protected:
  char do_thousands_sep() const override { return '_'; }
  std::string do_grouping() const override { return "\3"; }
};
}  // namespace detail
// Tests non-default punctuation without depending on installed system locales.
class GroupedNumericLocale {
 public:
  GroupedNumericLocale() : previous_(std::locale()) {
    std::locale::global(std::locale(previous_, new detail::GroupedDigits));
  }
  ~GroupedNumericLocale() { std::locale::global(previous_); }
  GroupedNumericLocale(const GroupedNumericLocale&) = delete;
  GroupedNumericLocale& operator=(const GroupedNumericLocale&) = delete;

 private:
  std::locale previous_;
};
}  // namespace keyframe_test
#endif
