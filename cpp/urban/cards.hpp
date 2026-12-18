#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <string>
namespace cards {
enum Action {
  Tunnel,
  Exit,
  Cross,
  Park,
  Straight,
  Stop,
  Left,
  Right,
  Yield,
  Unknown
};
constexpr const char *names[] = {"tunnel", "exit", "cross", "park",  "straight",
                                 "stop",   "left", "right", "yield", "unknown"};
using Patch = std::array<float, 256>;
using Model = std::array<Patch, 18>;
inline float distance(const Patch &a, const Patch &b) {
  float d = 0;
  for (int i = 0; i < 256; i++)
    d += std::abs(a[i] - b[i]);
  return d / 256;
}
inline void normalize(Patch &p) {
  auto mm = std::minmax_element(p.begin(), p.end());
  float lo = *mm.first, span = std::max(.25f, *mm.second - lo);
  for (auto &x : p)
    x = (x - lo) / span;
}
} // namespace cards
