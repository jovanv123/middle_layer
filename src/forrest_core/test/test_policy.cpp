#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "forrest_core/policy.hpp"

using namespace forrest_core;

TEST(Policy, MatchesGoldenPairs) {
  // golden.csv: header row, then one row per sample: obs_0..obs_63, act_0..act_7
  const std::string models = FORREST_MODELS_DIR;
  std::ifstream file(models + "/golden.csv");
  ASSERT_TRUE(file.is_open()) << "cannot open " << models << "/golden.csv";

  Policy policy(models + "/policy.onnx");

  std::string line;
  std::getline(file, line);  // skip header

  // float32 results differ slightly between runtimes, so use abs + relative tolerance.
  constexpr float kAbsTol = 1e-5f;
  constexpr float kRelTol = 1e-5f;
  int row = 0;
  double max_err = 0.0;
  while (std::getline(file, line)) {
    if (line.empty())
      continue;
    ++row;

    std::vector<float> values;
    std::stringstream ss(line);
    std::string cell;
    while (std::getline(ss, cell, ','))
      values.push_back(std::stof(cell));
    ASSERT_EQ(values.size(), static_cast<size_t>(kObservationsDim + kActionsDim))
        << "bad column count in row " << row;

    Observation obs{};
    for (int i = 0; i < kObservationsDim; ++i)
      obs[i] = values[i];

    const Action act = policy.infer(obs);
    for (int i = 0; i < kActionsDim; ++i) {
      const float expected = values[kObservationsDim + i];
      max_err = std::max(max_err, static_cast<double>(std::fabs(act[i] - expected)));
      EXPECT_NEAR(act[i], expected, kAbsTol + kRelTol * std::fabs(expected))
          << "row " << row << ", act_" << i;
    }
  }
  EXPECT_GT(row, 0) << "golden.csv has no data rows";
  std::cout << "[golden] " << row << " rows, max abs error = " << max_err << "\n";
}
