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

#include <dlfcn.h>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "kortex_driver/gen2_hardware_interface.hpp"
#include "kortex_driver/kortex_math_util.hpp"

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{
const rclcpp::Logger LOGGER = rclcpp::get_logger("Gen2HardwareInterface");

constexpr char DEFAULT_API_LIB[] = "Kinova.API.USBCommandLayerUbuntu.so";

constexpr int GEN2_API_SUCCESS = 1;

// GENERALCONTROL_TYPE enum values from KinovaTypes.h
constexpr int GENERALCONTROL_POSITION = 0;
constexpr int GENERALCONTROL_TORQUE   = 1;
}  // namespace

namespace kortex_driver
{

// ─────────────────────────────────────────────────────────────────────────────
//  on_init
// ─────────────────────────────────────────────────────────────────────────────
CallbackReturn Gen2HardwareInterface::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  RCLCPP_INFO(LOGGER, "Initializing Gen2HardwareInterface");

  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  info_ = params.hardware_info;

  robot_type_ = info_.hardware_parameters.count("robot_type")
    ? info_.hardware_parameters.at("robot_type") : "j2s7s300";
  RCLCPP_INFO(LOGGER, "robot_type: '%s'", robot_type_.c_str());

  api_lib_path_ = info_.hardware_parameters.count("api_lib_path")
    ? info_.hardware_parameters.at("api_lib_path") : DEFAULT_API_LIB;
  RCLCPP_INFO(LOGGER, "api_lib_path: '%s'", api_lib_path_.c_str());

  num_arm_joints_ = info_.joints.size();
  RCLCPP_INFO(LOGGER, "Number of arm joints: %zu", num_arm_joints_);

  if (num_arm_joints_ == 0) {
    RCLCPP_FATAL(LOGGER, "No joints found in hardware info!");
    return CallbackReturn::ERROR;
  }

  for (const auto & joint : info_.joints) {
    bool has_pos_cmd = false;
    for (const auto & ci : joint.command_interfaces) {
      if (ci.name == hardware_interface::HW_IF_POSITION) {
        has_pos_cmd = true;
      } else if (
        ci.name != hardware_interface::HW_IF_VELOCITY &&
        ci.name != hardware_interface::HW_IF_EFFORT)
      {
        RCLCPP_WARN(LOGGER, "Joint '%s' has unexpected command interface '%s' — ignoring.",
          joint.name.c_str(), ci.name.c_str());
      }
    }
    if (!has_pos_cmd) {
      RCLCPP_FATAL(LOGGER, "Joint '%s' is missing required 'position' command interface.",
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }

    bool has_pos_state = false;
    for (const auto & si : joint.state_interfaces) {
      if (si.name == hardware_interface::HW_IF_POSITION) {
        has_pos_state = true;
      }
    }
    if (!has_pos_state) {
      RCLCPP_FATAL(LOGGER, "Joint '%s' is missing required 'position' state interface.",
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }
  }

  arm_positions_.assign(num_arm_joints_, std::numeric_limits<double>::quiet_NaN());
  arm_velocities_.assign(num_arm_joints_, std::numeric_limits<double>::quiet_NaN());
  arm_efforts_.assign(num_arm_joints_, std::numeric_limits<double>::quiet_NaN());
  arm_commands_positions_.assign(num_arm_joints_, std::numeric_limits<double>::quiet_NaN());
  arm_commands_velocities_.assign(num_arm_joints_, 0.0);

  if (!loadApiLibrary()) {
    return CallbackReturn::ERROR;
  }

  // ── Torque mode service ───────────────────────────────────────────────────
  // Created here (not on_activate) so it's available immediately after init.
  // The service does nothing until api_initialized_ is true.
  service_node_ = std::make_shared<rclcpp::Node>("gen2_torque_mode_service");
  torque_mode_srv_ = service_node_->create_service<std_srvs::srv::SetBool>(
    "set_torque_mode",
    [this](
      const std_srvs::srv::SetBool::Request::SharedPtr req,
      std_srvs::srv::SetBool::Response::SharedPtr res)
    {
      handleSetTorqueMode(req, res);
    });
  RCLCPP_INFO(LOGGER, "Torque mode service ready at /set_torque_mode");

  RCLCPP_INFO(LOGGER, "Gen2HardwareInterface initialized successfully.");
  return CallbackReturn::SUCCESS;
}

// ─────────────────────────────────────────────────────────────────────────────
//  handleSetTorqueMode  (service callback)
// ─────────────────────────────────────────────────────────────────────────────
void Gen2HardwareInterface::handleSetTorqueMode(
  const std_srvs::srv::SetBool::Request::SharedPtr req,
  std_srvs::srv::SetBool::Response::SharedPtr res)
{
  if (!api_initialized_) {
    res->success = false;
    res->message = "API not initialized — arm not connected.";
    RCLCPP_WARN(LOGGER, "set_torque_mode called but API not initialized.");
    return;
  }

  if (req->data) {
    block_write_ = true;

    // Zero torque sensors on all 7 actuators before switching modes
    // Actuator addresses for j2s7s300 are 16-22
    for (int addr = 16; addr <= 22; ++addr) {
      SetTorqueZero_(addr);
    }

    int ret = SwitchTrajectoryTorque_(GENERALCONTROL_TORQUE);
    if (ret == GEN2_API_SUCCESS) {
      torque_mode_active_ = true;
      res->success = true;
      res->message = "Switched to TORQUE (compliant) mode.";
      RCLCPP_INFO(LOGGER, "Arm switched to TORQUE (compliant) mode.");
    } else {
      block_write_ = false;
      res->success = false;
      res->message = "SwitchTrajectoryTorque(TORQUE) failed, error " + std::to_string(ret);
      RCLCPP_ERROR(LOGGER, "%s", res->message.c_str());
    }
  } else {
    int ret = SetAngularControl_();
    if (ret != GEN2_API_SUCCESS) {
      RCLCPP_WARN(LOGGER, "SetAngularControl() returned %d.", ret);
    }
    ret = SwitchTrajectoryTorque_(GENERALCONTROL_POSITION);
    if (ret == GEN2_API_SUCCESS) {
      torque_mode_active_ = false;
      AngularPosition cur;
      if (GetAngularPosition_(cur) == GEN2_API_SUCCESS) {
        const float raw[7] = {
          cur.Actuators.Actuator1, cur.Actuators.Actuator2, cur.Actuators.Actuator3,
          cur.Actuators.Actuator4, cur.Actuators.Actuator5, cur.Actuators.Actuator6,
          cur.Actuators.Actuator7,
        };
        for (std::size_t i = 0; i < num_arm_joints_; ++i) {
          arm_commands_positions_[i] = wrapDeg(static_cast<double>(raw[i])) * DEG_TO_RAD;
        }
      }
      block_write_ = false;
      res->success = true;
      res->message = "Switched to POSITION control.";
      RCLCPP_INFO(LOGGER, "Arm switched back to POSITION control.");
    } else {
      res->success = false;
      res->message = "SwitchTrajectoryTorque(POSITION) failed, error " + std::to_string(ret);
      RCLCPP_ERROR(LOGGER, "%s", res->message.c_str());
    }
  }
}

// ─────────────────────────────────────────────────────────────────────────────
//  export_state_interfaces
// ─────────────────────────────────────────────────────────────────────────────
std::vector<hardware_interface::StateInterface>
Gen2HardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;

  for (std::size_t i = 0; i < num_arm_joints_; ++i) {
    const std::string & name = info_.joints[i].name;
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(name, hardware_interface::HW_IF_POSITION,
        &arm_positions_[i]));
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(name, hardware_interface::HW_IF_VELOCITY,
        &arm_velocities_[i]));
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(name, hardware_interface::HW_IF_EFFORT,
        &arm_efforts_[i]));
  }

  return state_interfaces;
}

// ─────────────────────────────────────────────────────────────────────────────
//  export_command_interfaces
// ─────────────────────────────────────────────────────────────────────────────
std::vector<hardware_interface::CommandInterface>
Gen2HardwareInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;

  for (std::size_t i = 0; i < num_arm_joints_; ++i) {
    const std::string & name = info_.joints[i].name;
    command_interfaces.emplace_back(
      hardware_interface::CommandInterface(name, hardware_interface::HW_IF_POSITION,
        &arm_commands_positions_[i]));
    command_interfaces.emplace_back(
      hardware_interface::CommandInterface(name, hardware_interface::HW_IF_VELOCITY,
        &arm_commands_velocities_[i]));
  }

  return command_interfaces;
}

// ─────────────────────────────────────────────────────────────────────────────
//  on_activate
// ─────────────────────────────────────────────────────────────────────────────
CallbackReturn Gen2HardwareInterface::on_activate(
  const rclcpp_lifecycle::State & /* previous_state */)
{
  RCLCPP_INFO(LOGGER, "Activating Gen2HardwareInterface...");

  int result = InitAPI_();
  if (result != GEN2_API_SUCCESS) {
    RCLCPP_FATAL(LOGGER, "InitAPI() failed with error code %d. "
      "Check USB connection and udev rules.", result);
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(LOGGER, "Gen2 USB API initialized (InitAPI returned %d).", result);

  using namespace std::chrono_literals;
  std::this_thread::sleep_for(2000ms);

  result = StartControlAPI_();
  if (result != GEN2_API_SUCCESS) {
    RCLCPP_WARN(LOGGER, "StartControlAPI() returned %d (non-fatal).", result);
  }

  result = SetAngularControl_();
  if (result != GEN2_API_SUCCESS) {
    RCLCPP_FATAL(LOGGER, "SetAngularControl() failed with error code %d.", result);
    CloseAPI_();
    return CallbackReturn::ERROR;
  }

  api_initialized_ = true;

  AngularPosition current_pos;
  result = GetAngularPosition_(current_pos);
  if (result != GEN2_API_SUCCESS) {
    RCLCPP_FATAL(LOGGER, "GetAngularPosition() failed with error code %d.", result);
    CloseAPI_();
    api_initialized_ = false;
    return CallbackReturn::ERROR;
  }

  const float raw_deg[7] = {
    current_pos.Actuators.Actuator1,
    current_pos.Actuators.Actuator2,
    current_pos.Actuators.Actuator3,
    current_pos.Actuators.Actuator4,
    current_pos.Actuators.Actuator5,
    current_pos.Actuators.Actuator6,
    current_pos.Actuators.Actuator7,
  };

  for (std::size_t i = 0; i < num_arm_joints_; ++i) {
    double rad = wrapDeg(static_cast<double>(raw_deg[i])) * DEG_TO_RAD;
    arm_positions_[i]           = rad;
    arm_velocities_[i]          = 0.0;
    arm_efforts_[i]             = 0.0;
    arm_commands_positions_[i]  = rad;
    arm_commands_velocities_[i] = 0.0;
  }

  first_pass_         = true;
  block_write_        = false;
  torque_mode_active_ = false;

  RCLCPP_INFO(LOGGER, "Gen2HardwareInterface activated. Initial joint positions (deg):");
  for (std::size_t i = 0; i < num_arm_joints_; ++i) {
    RCLCPP_INFO(LOGGER, "  %s: %.2f deg",
      info_.joints[i].name.c_str(), arm_positions_[i] * RAD_TO_DEG);
  }

  return CallbackReturn::SUCCESS;
}

// ─────────────────────────────────────────────────────────────────────────────
//  on_deactivate
// ─────────────────────────────────────────────────────────────────────────────
CallbackReturn Gen2HardwareInterface::on_deactivate(
  const rclcpp_lifecycle::State & /* previous_state */)
{
  RCLCPP_INFO(LOGGER, "Deactivating Gen2HardwareInterface...");

  block_write_ = true;

  if (api_initialized_) {
    // If still in torque mode, switch back first
    if (torque_mode_active_) {
      SetAngularControl_();
      SwitchTrajectoryTorque_(GENERALCONTROL_POSITION);
      torque_mode_active_ = false;
    }
    EraseAllTrajectories_();
    StopControlAPI_();
    CloseAPI_();
    api_initialized_ = false;
    RCLCPP_INFO(LOGGER, "Gen2 USB API closed.");
  }

  return CallbackReturn::SUCCESS;
}

// ─────────────────────────────────────────────────────────────────────────────
//  read
// ─────────────────────────────────────────────────────────────────────────────
return_type Gen2HardwareInterface::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!api_initialized_) {
    return return_type::OK;
  }

  // Spin the service node so torque mode requests are handled in the control loop
  rclcpp::spin_some(service_node_);

  AngularPosition pos;
  if (GetAngularPosition_(pos) == GEN2_API_SUCCESS) {
    const float raw[7] = {
      pos.Actuators.Actuator1, pos.Actuators.Actuator2, pos.Actuators.Actuator3,
      pos.Actuators.Actuator4, pos.Actuators.Actuator5, pos.Actuators.Actuator6,
      pos.Actuators.Actuator7,
    };
    for (std::size_t i = 0; i < num_arm_joints_; ++i) {
      arm_positions_[i] = wrapDeg(static_cast<double>(raw[i])) * DEG_TO_RAD;
    }
  } else {
    RCLCPP_WARN_THROTTLE(LOGGER, *rclcpp::Clock::make_shared(), 1000,
      "GetAngularPosition() failed — keeping last known position.");
  }

  AngularPosition vel;
  if (GetAngularVelocity_(vel) == GEN2_API_SUCCESS) {
    const float raw[7] = {
      vel.Actuators.Actuator1, vel.Actuators.Actuator2, vel.Actuators.Actuator3,
      vel.Actuators.Actuator4, vel.Actuators.Actuator5, vel.Actuators.Actuator6,
      vel.Actuators.Actuator7,
    };
    for (std::size_t i = 0; i < num_arm_joints_; ++i) {
      arm_velocities_[i] = static_cast<double>(raw[i]) * DEG_TO_RAD;
    }
  }

  AngularPosition force;
  if (GetAngularForce_(force) == GEN2_API_SUCCESS) {
    const float raw[7] = {
      force.Actuators.Actuator1, force.Actuators.Actuator2, force.Actuators.Actuator3,
      force.Actuators.Actuator4, force.Actuators.Actuator5, force.Actuators.Actuator6,
      force.Actuators.Actuator7,
    };
    for (std::size_t i = 0; i < num_arm_joints_; ++i) {
      arm_efforts_[i] = static_cast<double>(raw[i]);
    }
  }

  if (first_pass_) {
    first_pass_ = false;
    for (std::size_t i = 0; i < num_arm_joints_; ++i) {
      if (std::isnan(arm_commands_positions_[i])) {
        arm_commands_positions_[i] = arm_positions_[i];
      }
    }
  }

  return return_type::OK;
}

// ─────────────────────────────────────────────────────────────────────────────
//  write
// ─────────────────────────────────────────────────────────────────────────────
return_type Gen2HardwareInterface::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!api_initialized_) {
    return return_type::OK;
  }

  // In torque mode: send zero torques continuously so gravity compensation
  // keeps the arm compliant. Without this the arm stays rigid.
  if (torque_mode_active_) {
    float zero_torques[70] = {};  // zero-initialized
    SendAngularTorqueCommand_(zero_torques);
    return return_type::OK;
  }

  if (block_write_) {
    return return_type::OK;
  }

  for (std::size_t i = 0; i < num_arm_joints_; ++i) {
    if (std::isnan(arm_commands_positions_[i])) {
      return return_type::OK;
    }
  }

  sendJointPositionCommands();
  return return_type::OK;
}

// ─────────────────────────────────────────────────────────────────────────────
//  sendJointPositionCommands
// ─────────────────────────────────────────────────────────────────────────────
void Gen2HardwareInterface::sendJointPositionCommands()
{
  TrajectoryPoint point;
  memset(&point, 0, sizeof(point));
  point.InitStruct();
  point.Position.Type = ANGULAR_POSITION;

  const double cmd_deg[7] = {
    KortexMathUtil::wrapDegreesFromZeroTo360(arm_commands_positions_[0] * RAD_TO_DEG),
    KortexMathUtil::wrapDegreesFromZeroTo360(arm_commands_positions_[1] * RAD_TO_DEG),
    KortexMathUtil::wrapDegreesFromZeroTo360(arm_commands_positions_[2] * RAD_TO_DEG),
    KortexMathUtil::wrapDegreesFromZeroTo360(arm_commands_positions_[3] * RAD_TO_DEG),
    KortexMathUtil::wrapDegreesFromZeroTo360(arm_commands_positions_[4] * RAD_TO_DEG),
    KortexMathUtil::wrapDegreesFromZeroTo360(arm_commands_positions_[5] * RAD_TO_DEG),
    KortexMathUtil::wrapDegreesFromZeroTo360(arm_commands_positions_[6] * RAD_TO_DEG),
  };

  point.Position.Actuators.Actuator1 = static_cast<float>(cmd_deg[0]);
  point.Position.Actuators.Actuator2 = static_cast<float>(cmd_deg[1]);
  point.Position.Actuators.Actuator3 = static_cast<float>(cmd_deg[2]);
  point.Position.Actuators.Actuator4 = static_cast<float>(cmd_deg[3]);
  point.Position.Actuators.Actuator5 = static_cast<float>(cmd_deg[4]);
  point.Position.Actuators.Actuator6 = static_cast<float>(cmd_deg[5]);
  point.Position.Actuators.Actuator7 = static_cast<float>(cmd_deg[6]);

  point.Position.Fingers.Finger1 = 0.0f;
  point.Position.Fingers.Finger2 = 0.0f;
  point.Position.Fingers.Finger3 = 0.0f;

  int result = SendAdvanceTrajectory_(point);
  if (result != GEN2_API_SUCCESS) {
    RCLCPP_WARN_THROTTLE(LOGGER, *rclcpp::Clock::make_shared(), 1000,
      "SendAdvanceTrajectory() returned %d.", result);
  }
}

// ─────────────────────────────────────────────────────────────────────────────
//  loadApiLibrary
// ─────────────────────────────────────────────────────────────────────────────
bool Gen2HardwareInterface::loadApiLibrary()
{
  api_handle_ = dlopen(api_lib_path_.c_str(), RTLD_NOW | RTLD_GLOBAL);
  if (!api_handle_) {
    RCLCPP_FATAL(LOGGER, "Failed to open Gen2 API library '%s': %s",
      api_lib_path_.c_str(), dlerror());
    return false;
  }
  RCLCPP_INFO(LOGGER, "Loaded Gen2 API library: %s", api_lib_path_.c_str());

  bool ok = true;
  ok &= resolveSymbol(InitAPI_,                "InitAPI");
  ok &= resolveSymbol(CloseAPI_,               "CloseAPI");
  ok &= resolveSymbol(StartControlAPI_,        "StartControlAPI");
  ok &= resolveSymbol(StopControlAPI_,         "StopControlAPI");
  ok &= resolveSymbol(SetAngularControl_,      "SetAngularControl");
  ok &= resolveSymbol(GetAngularPosition_,     "GetAngularPosition");
  ok &= resolveSymbol(GetAngularVelocity_,     "GetAngularVelocity");
  ok &= resolveSymbol(GetAngularForce_,        "GetAngularForce");
  ok &= resolveSymbol(SendAdvanceTrajectory_,  "SendAdvanceTrajectory");
  ok &= resolveSymbol(EraseAllTrajectories_,   "EraseAllTrajectories");
  ok &= resolveSymbol(SwitchTrajectoryTorque_, "SwitchTrajectoryTorque");
  ok &= resolveSymbol(SetTorqueZero_,            "SetTorqueZero");
  ok &= resolveSymbol(SendAngularTorqueCommand_,  "SendAngularTorqueCommand");

  if (!ok) {
    dlclose(api_handle_);
    api_handle_ = nullptr;
    return false;
  }

  return true;
}

// ─────────────────────────────────────────────────────────────────────────────
//  resolveSymbol
// ─────────────────────────────────────────────────────────────────────────────
template <typename FnPtr>
bool Gen2HardwareInterface::resolveSymbol(FnPtr & fn, const char * symbol_name)
{
  dlerror();
  void * sym = dlsym(api_handle_, symbol_name);
  const char * err = dlerror();
  if (err || !sym) {
    RCLCPP_FATAL(LOGGER, "Failed to resolve symbol '%s': %s",
      symbol_name, err ? err : "(unknown)");
    return false;
  }
  memcpy(&fn, &sym, sizeof(FnPtr));
  return true;
}

}  // namespace kortex_driver

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  kortex_driver::Gen2HardwareInterface, hardware_interface::SystemInterface)