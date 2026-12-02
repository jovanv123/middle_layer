// ONNX Runtime inference for the policy. Buffers and tensors are allocated once in the
// constructor; infer() only copies the observation in and runs the session.

#include "forrest_core/policy.hpp"

#include <onnxruntime_cxx_api.h>

#include <stdexcept>

namespace forrest_core {

struct Policy::Impl {
  Ort::Env env;
  Ort::SessionOptions opts = [] {
    Ort::SessionOptions o;
    o.SetIntraOpNumThreads(1);
    o.SetInterOpNumThreads(1);
    return o;
  }();

  Ort::Session session;
  Ort::MemoryInfo memory_info;

  std::array<float, kObservationsDim> input_buffer{};
  std::array<int64_t, 2> input_shape{1, kObservationsDim};
  std::array<float, kActionsDim> output_buffer{};
  std::array<int64_t, 2> output_shape{1, kActionsDim};

  std::string input_name;
  std::string output_name;

  const char* input_name_cstr;
  const char* output_name_cstr;

  Ort::Value input_tensor;
  Ort::Value output_tensor;

  int spec_version = 0;

  explicit Impl(const std::string& path)
      :

        env(ORT_LOGGING_LEVEL_WARNING, "forrest_policy"),
        session(env, path.c_str(), opts),
        memory_info(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)),

        // The tensors wrap the buffers: infer() only copies into input_buffer.
        input_name(session.GetInputNameAllocated(0, Ort::AllocatorWithDefaultOptions()).get()),
        output_name(session.GetOutputNameAllocated(0, Ort::AllocatorWithDefaultOptions()).get()),
        input_name_cstr(input_name.c_str()),
        output_name_cstr(output_name.c_str()),

        input_tensor(Ort::Value::CreateTensor<float>(memory_info, input_buffer.data(),
                                                     input_buffer.size(), input_shape.data(),
                                                     input_shape.size())),
        output_tensor(Ort::Value::CreateTensor<float>(memory_info, output_buffer.data(),
                                                      output_buffer.size(), output_shape.data(),
                                                      output_shape.size())) {}
};

Policy::Policy(const std::string& onnx_path) : impl_(std::make_unique<Impl>(onnx_path)) {
  if (impl_->session.GetInputCount() != 1)
    throw std::runtime_error("Expected 1 input, but model has " +
                             std::to_string(impl_->session.GetInputCount()));
  if (impl_->session.GetOutputCount() != 1)
    throw std::runtime_error("Expected 1 output, but model has " +
                             std::to_string(impl_->session.GetOutputCount()));

  // Batch dim may be dynamic (-1) or 1; we always run batch 1.
  auto check_shape = [](const std::vector<int64_t>& shape, int64_t dim, const std::string& what) {
    const bool ok = shape.size() == 2 && (shape[0] == -1 || shape[0] == 1) && shape[1] == dim;
    if (!ok) {
      std::string got;
      for (size_t i = 0; i < shape.size(); ++i)
        got += (i ? "x" : "") + std::to_string(shape[i]);
      throw std::runtime_error(what + " shape is " + got + ", expected 1x" + std::to_string(dim));
    }
  };
  check_shape(impl_->session.GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape(),
              kObservationsDim, "Input");
  check_shape(impl_->session.GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape(),
              kActionsDim, "Output");
}

// Defined here because Impl is incomplete in the header.
Policy::~Policy() = default;
Policy::Policy(Policy&&) noexcept = default;
Policy& Policy::operator=(Policy&&) noexcept = default;

Action Policy::infer(const Observation& obs) {
  impl_->input_buffer = obs;
  impl_->session.Run(Ort::RunOptions{nullptr}, &impl_->input_name_cstr, &impl_->input_tensor, 1,
                     &impl_->output_name_cstr, &impl_->output_tensor, 1);
  return Action{impl_->output_buffer};
}

int Policy::spec_version() const {
  return impl_->spec_version;
}

}  // namespace forrest_core
