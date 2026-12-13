#include "lab/config.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace lab {
namespace {

std::string trim(std::string s) {
  auto not_space = [](unsigned char c) { return !std::isspace(c); };
  s.erase(s.begin(), std::find_if(s.begin(), s.end(), not_space));
  s.erase(std::find_if(s.rbegin(), s.rend(), not_space).base(), s.end());
  return s;
}

}  // namespace

Config::Config(std::filesystem::path project_root) : root_(std::move(project_root)) {
  std::ifstream in(root_ / ".env");
  if (!in) return;
  std::string line;
  while (std::getline(in, line)) {
    const auto pos = line.find('=');
    if (pos == std::string::npos) continue;
    auto key = trim(line.substr(0, pos));
    if (key.empty() || key[0] == '#') continue;
    auto value = trim(line.substr(pos + 1));
    if (value.size() >= 2 && ((value.front() == '"' && value.back() == '"') ||
                             (value.front() == '\'' && value.back() == '\''))) {
      value = value.substr(1, value.size() - 2);
    }
    values_[key] = value;
  }
}

bool Config::envAllowed(const std::string& key) {
  static const char* prefixes[] = {
      "CAM_", "VEH_", "BEV_", "SEG_", "FIT_", "CTRL_", "YOLO_", "LOG_",
      "REPORT_", "TIMESTEP_", "SIM_", "GATE_", "DATA_", "TRAIN_", "VERIFY_",
      "WORLD_", "PATH_", "VIEW_", "HUD_"};
  for (const char* prefix : prefixes) {
    if (key.rfind(prefix, 0) == 0) return true;
  }
  return false;
}

std::string Config::get(const std::string& key, const std::string& fallback) const {
  if (envAllowed(key)) {
    if (const char* env = std::getenv(key.c_str())) return env;
  }
  auto it = values_.find(key);
  return it == values_.end() ? fallback : it->second;
}

double Config::getDouble(const std::string& key, double fallback) const {
  try {
    return std::stod(get(key, std::to_string(fallback)));
  } catch (...) {
    return fallback;
  }
}

int Config::getInt(const std::string& key, int fallback) const {
  return static_cast<int>(getDouble(key, static_cast<double>(fallback)));
}

bool Config::getBool(const std::string& key, bool fallback) const {
  auto value = get(key, fallback ? "true" : "false");
  std::transform(value.begin(), value.end(), value.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return value == "1" || value == "true" || value == "yes" || value == "on";
}

std::vector<double> Config::getTuple(const std::string& key,
                                     const std::vector<double>& fallback) const {
  std::string fallback_text;
  for (size_t i = 0; i < fallback.size(); ++i) {
    if (i) fallback_text += ",";
    fallback_text += std::to_string(fallback[i]);
  }
  auto text = get(key, fallback_text);
  std::vector<double> out;
  std::stringstream ss(text);
  std::string part;
  while (std::getline(ss, part, ',')) {
    part = trim(part);
    if (part.empty()) continue;
    try {
      out.push_back(std::stod(part));
    } catch (...) {
      return fallback;
    }
  }
  return out.empty() ? fallback : out;
}

std::filesystem::path Config::getPath(const std::string& key,
                                      const std::string& fallback) const {
  std::filesystem::path value(get(key, fallback));
  if (value.empty()) value = fallback;
  if (value.is_absolute()) return value;
  return root_ / value;
}

}  // namespace lab
