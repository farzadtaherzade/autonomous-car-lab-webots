#include "lab/hud.hpp"

#include <iostream>

namespace lab {

Hud::Hud(LabelFn label, const HudParams& config)
    : label_(std::move(label)), cfg_(config) {
  enabled_ = cfg_.enabled && static_cast<bool>(label_);
}

void Hud::show(const std::vector<std::string>& lines, bool warning) {
  if (!enabled_) return;
  try {
    const int colour = warning ? cfg_.warning_color : cfg_.color;
    for (size_t i = 0; i < lines.size(); ++i) {
      const int id = 10 + static_cast<int>(i);
      label_(id, lines[i], cfg_.x, cfg_.y + i * cfg_.line_spacing, cfg_.size,
             colour, cfg_.transparency, cfg_.font);
      if (i == ids_.size()) ids_.push_back(id);
    }
  } catch (const std::exception& exc) {
    std::cerr << "[hud] disabled after Webots label error: " << exc.what()
              << "\n";
    enabled_ = false;
  }
}

void Hud::clear() {
  if (!enabled_) return;
  try {
    for (int id : ids_) label_(id, "", 0.0, 0.0, 0.0, 0, 1.0, "Arial");
  } catch (...) {
  }
  ids_.clear();
}

}  // namespace lab
