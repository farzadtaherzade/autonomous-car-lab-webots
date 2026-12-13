#pragma once
#include <filesystem>
#include <nlohmann/json.hpp>

#include "lab/params.hpp"

namespace lab {

nlohmann::ordered_json collectReport(const std::filesystem::path& run_dir,
                                     const ReportParams& cfg);
void writeReport(const std::filesystem::path& run_dir, const ReportParams& cfg);

}  // namespace lab
