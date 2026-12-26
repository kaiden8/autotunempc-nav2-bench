// SPDX-License-Identifier: LicenseRef-AutoTuneMPC-Commercial
// AutoTuneMPC Generated C++20 Controller — Commercial Export (Zero-DRM, Royalty-Free)
#ifndef AUTOTUNEMPC_CORE_RESIDUAL_MODEL_HPP_
#define AUTOTUNEMPC_CORE_RESIDUAL_MODEL_HPP_

#include <cstddef>

#include "autotunempc_core/plant_config.hpp"

namespace autotunempc {

struct ResidualModel {
  static constexpr bool kEnabled = false;

  static double eval(const double* x, const double* u, double* r_out) noexcept {
    (void)x;
    (void)u;
    if (r_out != nullptr) {
      for (std::size_t i = 0; i < kNx; ++i) {
        r_out[i] = 0.0;
      }
    }
    return 0.0;
  }
};

}  // namespace autotunempc

#endif  // AUTOTUNEMPC_CORE_RESIDUAL_MODEL_HPP_
