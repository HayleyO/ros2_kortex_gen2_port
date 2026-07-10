// Copyright 2026, AABL Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef KORTEX_DRIVER__GEN2_HARDWARE_INTERFACE_HPP_
#define KORTEX_DRIVER__GEN2_HARDWARE_INTERFACE_HPP_

#pragma once

#include <dlfcn.h>

#include <atomic>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/macros.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/time.hpp"

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

#include "std_srvs/srv/set_bool.hpp"

#include "kortex_driver/visibility_control.h"
#include "KinovaTypes.h"

using hardware_interface::return_type;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace kortex_driver
{

class Gen2HardwareInterface : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(Gen2HardwareInterface)

  KORTEX_DRIVER_PUBLIC
  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) final;

  KORTEX_DRIVER_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces() final;

  KORTEX_DRIVER_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() final;

  KORTEX_DRIVER_PUBLIC
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) final;

  KORTEX_DRIVER_PUBLIC
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) final;

  KORTEX_DRIVER_PUBLIC
  return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) final;

  KORTEX_DRIVER_PUBLIC
  return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) final;

private:
  // ── Gen2 C API function pointers ─────────────────────────────────────────
  void * api_handle_{nullptr};

  using Fn_InitAPI                  = int (*)();
  using Fn_CloseAPI                 = int (*)();
  using Fn_StartControlAPI          = int (*)();
  using Fn_StopControlAPI           = int (*)();
  using Fn_SetAngularControl        = int (*)();
  using Fn_GetAngularPosition       = int (*)(AngularPosition &);
  using Fn_GetAngularVelocity       = int (*)(AngularPosition &);
  using Fn_GetAngularForce          = int (*)(AngularPosition &);
  using Fn_SendAdvanceTrajectory    = int (*)(TrajectoryPoint);
  using Fn_EraseAllTrajectories     = int (*)();
  using Fn_SwitchTrajectoryTorque   = int (*)(int);
  using Fn_SetTorqueZero             = int (*)(int);
  using Fn_SendAngularTorqueCommand  = int (*)(float[70]);

  Fn_InitAPI               InitAPI_{nullptr};
  Fn_CloseAPI              CloseAPI_{nullptr};
  Fn_StartControlAPI       StartControlAPI_{nullptr};
  Fn_StopControlAPI        StopControlAPI_{nullptr};
  Fn_SetAngularControl     SetAngularControl_{nullptr};
  Fn_GetAngularPosition    GetAngularPosition_{nullptr};
  Fn_GetAngularVelocity    GetAngularVelocity_{nullptr};
  Fn_GetAngularForce       GetAngularForce_{nullptr};
  Fn_SendAdvanceTrajectory SendAdvanceTrajectory_{nullptr};
  Fn_EraseAllTrajectories  EraseAllTrajectories_{nullptr};
  Fn_SwitchTrajectoryTorque SwitchTrajectoryTorque_{nullptr};
  Fn_SetTorqueZero            SetTorqueZero_{nullptr};
  Fn_SendAngularTorqueCommand SendAngularTorqueCommand_{nullptr};

  // ── State & command storage ───────────────────────────────────────────────
  std::size_t num_arm_joints_{0};

  std::vector<double> arm_positions_;
  std::vector<double> arm_velocities_;
  std::vector<double> arm_efforts_;
  std::vector<double> arm_commands_positions_;
  std::vector<double> arm_commands_velocities_;

  // ── Configuration ─────────────────────────────────────────────────────────
  std::string api_lib_path_;
  std::string robot_type_;

  // ── Runtime helpers ───────────────────────────────────────────────────────
  bool api_initialized_{false};
  std::atomic<bool> block_write_{false};
  bool first_pass_{true};

  // ── Torque mode service ───────────────────────────────────────────────────
  // Allows external nodes (e.g. teach_and_play.py) to switch the arm between
  // position control and compliant/torque mode without a second API connection.
  // Service: /set_torque_mode  (std_srvs/SetBool)
  //   data=true  → TORQUE mode  (arm is compliant, can be moved by hand)
  //   data=false → POSITION mode (normal trajectory control)
  rclcpp::Node::SharedPtr service_node_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr torque_mode_srv_;
  bool torque_mode_active_{false};

  // ── Degree / radian helpers ───────────────────────────────────────────────
  static constexpr double DEG_TO_RAD = M_PI / 180.0;
  static constexpr double RAD_TO_DEG = 180.0 / M_PI;

  static double wrapDeg(double deg)
  {
    while (deg >  180.0) deg -= 360.0;
    while (deg <= -180.0) deg += 360.0;
    return deg;
  }

  // ── Private helpers ───────────────────────────────────────────────────────
  bool loadApiLibrary();

  template <typename FnPtr>
  bool resolveSymbol(FnPtr & fn, const char * symbol_name);

  void sendJointPositionCommands();

  void handleSetTorqueMode(
    const std_srvs::srv::SetBool::Request::SharedPtr req,
    std_srvs::srv::SetBool::Response::SharedPtr res);
};

}  // namespace kortex_driver

#endif  // KORTEX_DRIVER__GEN2_HARDWARE_INTERFACE_HPP_