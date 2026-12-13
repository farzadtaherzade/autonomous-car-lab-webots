#pragma once
#include <filesystem>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace lab {

class Config {
 public:
  explicit Config(std::filesystem::path project_root);

  std::string get(const std::string& key, const std::string& fallback) const;
  double getDouble(const std::string& key, double fallback) const;
  int getInt(const std::string& key, int fallback) const;
  bool getBool(const std::string& key, bool fallback) const;
  std::vector<double> getTuple(const std::string& key,
                               const std::vector<double>& fallback) const;
  std::filesystem::path getPath(const std::string& key,
                                const std::string& fallback) const;

 private:
  static bool envAllowed(const std::string& key);
  std::filesystem::path root_;
  std::unordered_map<std::string, std::string> values_;
};

}  // namespace lab
