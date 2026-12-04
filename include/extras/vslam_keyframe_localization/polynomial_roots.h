#ifndef VSLAM_KEYFRAME_POLYNOMIAL_ROOTS_H_
#define VSLAM_KEYFRAME_POLYNOMIAL_ROOTS_H_
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>
namespace keyframe {
namespace detail {
// Isolate positive roots between zero and a finite upper bound, recursively
// splitting at derivative roots. Long double keeps the quartic evaluation
// finite even when the search interval reaches the largest double.
inline long double PolynomialValue(const std::vector<long double>& c,
                                   long double x) {
  long double v = 0;
  for (auto i = c.rbegin(); i != c.rend(); ++i) v = v * x + *i;
  return v;
}
inline std::vector<long double> PositivePolynomialRoots(
    std::vector<long double> c, long double upper) {
  while (c.size() > 1 && c.back() == 0) c.pop_back();
  if (c.size() == 1) return {};
  std::vector<long double> derivative(c.size() - 1);
  for (std::size_t i = 1; i < c.size(); ++i) derivative[i - 1] = i * c[i];
  std::vector<long double> boundaries{0};
  auto critical = PositivePolynomialRoots(derivative, upper);
  boundaries.insert(boundaries.end(), critical.begin(), critical.end());
  boundaries.push_back(upper);
  std::vector<long double> roots;
  for (std::size_t i = 1; i < boundaries.size(); ++i) {
    long double a = boundaries[i - 1], b = boundaries[i];
    long double fa = PolynomialValue(c, a), fb = PolynomialValue(c, b);
    if ((fa < 0 && fb > 0) || (fa > 0 && fb < 0)) {
      for (int j = 0; j < 2200; ++j) {
        long double m = a + (b - a) / 2;
        if (m == a || m == b) break;
        long double fm = PolynomialValue(c, m);
        if (fm == 0) {
          a = b = m;
          break;
        }
        if ((fa > 0) == (fm > 0)) {
          a = m;
          fa = fm;
        } else {
          b = m;
        }
      }
      roots.push_back(a + (b - a) / 2);
    }
    // A multiple root occurs at a derivative root and does not change sign.
    if (i + 1 < boundaries.size()) {
      long double scale = 0, power = 1;
      for (long double v : c) {
        scale += std::abs(v) * power;
        power *= boundaries[i];
      }
      if (std::abs(fb) <= 1e-12L * scale) roots.push_back(boundaries[i]);
    } else if (fb == 0) {
      roots.push_back(boundaries[i]);
    }
  }
  std::sort(roots.begin(), roots.end());
  return roots;
}
}  // namespace detail
}  // namespace keyframe
#endif
