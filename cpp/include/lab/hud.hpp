#pragma once
#include <functional>
#include <string>
#include <vector>

#include "lab/params.hpp"

namespace lab {

using LabelFn = std::function<void(int, const std::string&, double, double,
                                   double, int, double, const std::string&)>;

class Hud {
 public:
  Hud(LabelFn label, const HudParams& config);
  void show(const std::vector<std::string>& lines, bool warning = false);
  void clear();
  bool enabled() const { return enabled_; }

 private:
  LabelFn label_;
  HudParams cfg_;
  std::vector<int> ids_;
  bool enabled_{false};
};

}  // namespace lab
