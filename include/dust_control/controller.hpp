/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <memory>
#include <string>

#include "control_io.hpp"

namespace dust_control::control {
class Controller {
   public:
    explicit Controller(const std::string& chassis_config_path);
    ~Controller();
    // One caller serializes Tick and Reset. Tick performs no I/O.
    [[nodiscard]] ControlOutput Tick(const ControlInput& input);
    void Reset();

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}  // namespace dust_control::control
