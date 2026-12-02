#pragma once
// ONNX Runtime wrapper (PIMPL: ORT headers stay inside policy.cpp).

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "forrest_core/observation.hpp"

namespace forrest_core {

inline constexpr int kActionsDim = 8;
inline constexpr int kObservationsDim = 64;

class Policy {
 public:
  explicit Policy(const std::string& onnx_path);
  ~Policy();

  Policy(const Policy&) = delete;
  Policy& operator=(const Policy&) = delete;
  Policy(Policy&&) noexcept;
  Policy& operator=(Policy&&) noexcept;

  Action infer(const Observation& obs);

  int spec_version() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace forrest_core
