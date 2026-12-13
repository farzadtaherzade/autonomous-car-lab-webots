#include <filesystem>
#include <iostream>

#include "lab/config.hpp"
#include "lab/params.hpp"
#include "lab/report.hpp"

int main(int argc, char** argv) {
  namespace fs = std::filesystem;
  if (argc < 2) {
    std::cerr << "usage: run_report <run_dir>\n";
    return 2;
  }
  const fs::path root = fs::path(__FILE__).parent_path().parent_path()
                            .parent_path().parent_path();
  lab::Config config(root);
  const lab::Params params = lab::Params::load(config);
  const fs::path run_dir = argv[1];
  lab::writeReport(run_dir, params.report);
  std::cout << "report: " << (run_dir / "report.md").string() << "\n";
  std::cout << "data:   " << (run_dir / "report.json").string() << "\n";
  return 0;
}
