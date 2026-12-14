// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#include <gtest/gtest.h>

#include "controller_interface/chainable_controller_interface.hpp"
#include "controller_interface/controller_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_shm_core/buffer.hpp"
#include "tf2_shm_core/direct_ring_writer.hpp"

#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace
{
using namespace std::chrono_literals;
using Controller = controller_interface::ChainableControllerInterface;
using controller_interface::return_type;
using Names = std::vector<std::string>;

void configure_base(rclcpp::NodeOptions & options, const std::string & type)
{
  if (type == "DiffDriveController") {
    options.append_parameter_override("left_wheel_names", Names{"left"});
    options.append_parameter_override("right_wheel_names", Names{"right"});
    options.append_parameter_override("wheel_separation", 0.4);
    options.append_parameter_override("wheel_radius", 0.1);
  } else if (type == "OmniWheelDriveController") {
    options.append_parameter_override("wheel_names", Names{"a", "b", "c"});
    options.append_parameter_override("robot_radius", 0.3);
    options.append_parameter_override("wheel_radius", 0.1);
    options.append_parameter_override("wheel_offset", 0.0);
  } else if (type == "MecanumDriveController") {
    for (const std::string side : {"front_left", "front_right", "rear_left", "rear_right"}) {
      options.append_parameter_override(side + "_wheel_command_joint_name", side);
    }
    options.append_parameter_override("kinematics.wheels_radius", 0.1);
    options.append_parameter_override("kinematics.sum_of_robot_center_projection_on_X_Y_axis", 0.4);
  } else {
    const bool bicycle = type == "BicycleSteeringController";
    const bool ackermann = type == "AckermannSteeringController";
    options.append_parameter_override("wheelbase", 0.6);
#ifdef TF2_SHM_CONTROL_V2
    options.append_parameter_override("rear_wheels_names",
      bicycle ? Names{"rear"} : Names{"right", "left"});
    options.append_parameter_override("front_wheels_names",
      ackermann ? Names{"front_right", "front_left"} : Names{"front"});
    options.append_parameter_override(bicycle ? "rear_wheel_radius" : "rear_wheels_radius", 0.1);
    options.append_parameter_override(bicycle ? "front_wheel_radius" : "front_wheels_radius", 0.1);
    if (ackermann) {
      options.append_parameter_override("front_wheel_track", 0.4);
      options.append_parameter_override("rear_wheel_track", 0.4);
    } else if (!bicycle) {
      options.append_parameter_override("wheel_track", 0.4);
    }
#else
    options.append_parameter_override("traction_joints_names",
      bicycle ? Names{"rear"} : Names{"right", "left"});
    options.append_parameter_override("steering_joints_names",
      ackermann ? Names{"front_right", "front_left"} : Names{"front"});
    options.append_parameter_override(bicycle ? "traction_wheel_radius" : "traction_wheels_radius",
      0.1);
    if (!bicycle) {options.append_parameter_override("traction_track_width", 0.4);}
    if (ackermann) {options.append_parameter_override("steering_track_width", 0.4);}
#endif
  }
}

#ifndef TF2_SHM_CONTROL_V2
template<typename Interface>
std::shared_ptr<Interface> make_handle(const std::string & name)
{
  const auto separator = name.rfind('/');
  return std::make_shared<Interface>(name.substr(0, separator), name.substr(separator + 1),
    "double", "0.0");
}
#endif

class Controllers : public testing::TestWithParam<std::string>
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    options.shm_namespace = "controller_" + std::to_string(tf2_shm::monotonic_now_ns());
    options.direct_writers = {{"robot/base", "robot/odom"}};
    options.max_frames = 16;
    options.default_capacity = 16;
    const auto type = "tf2_shm_controllers/" + GetParam();
#ifdef TF2_SHM_CONTROL_V2
    if (GetParam() == "DiffDriveController") {
      controller = legacy_loader.createSharedInstance(type);
    } else {
      controller = loader.createSharedInstance(type);
    }
    rclcpp::NodeOptions node_options;
    node_options.allow_undeclared_parameters(true);
    node_options.automatically_declare_parameters_from_overrides(true);
#else
    controller = loader.createSharedInstance(type);
    auto node_options = controller->define_custom_node_options();
#endif
    node_options.append_parameter_override("common.shm_namespace", options.shm_namespace);
    node_options.append_parameter_override("odom_frame_id", "robot/odom");
    node_options.append_parameter_override("base_frame_id", "robot/base");
    node_options.append_parameter_override("enable_odom_tf", false);
    configure_base(node_options, GetParam());
#ifdef TF2_SHM_CONTROL_V2
    ASSERT_EQ(controller->init("test_base", "", node_options), return_type::OK);
#else
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "test_base";
    params.controller_manager_update_rate = 100;
    params.update_rate = 100;
    params.node_options = node_options;
    ASSERT_EQ(controller->init(params), return_type::OK);
#endif
    ASSERT_EQ(controller->configure().label(), "inactive");
    if (controller->is_chainable()) {
      references = controller->export_reference_interfaces();
      ASSERT_FALSE(references.empty());
      ASSERT_TRUE(controller->set_chained_mode(true));
    }

    // Only the in-memory interfaces below receive motor commands.
    std::vector<hardware_interface::LoanedCommandInterface> commands;
    std::vector<hardware_interface::LoanedStateInterface> states;
    for (const auto & name : controller->command_interface_configuration().names) {
#ifdef TF2_SHM_CONTROL_V2
      const auto slash = name.rfind('/');
      outputs.emplace_back(name.substr(0, slash), name.substr(slash + 1), &values.emplace_back(0.0));
      commands.emplace_back(outputs.back());
#else
      outputs.push_back(make_handle<hardware_interface::CommandInterface>(name));
      commands.emplace_back(outputs.back(), nullptr);
#endif
    }
    for (const auto & name : controller->state_interface_configuration().names) {
#ifdef TF2_SHM_CONTROL_V2
      const auto slash = name.rfind('/');
      inputs.emplace_back(name.substr(0, slash), name.substr(slash + 1), &values.emplace_back(0.0));
#else
      inputs.push_back(make_handle<hardware_interface::StateInterface>(name));
#endif
      states.emplace_back(inputs.back());
    }
    controller->assign_interfaces(std::move(commands), std::move(states));
  }

  void TearDown() override
  {
    if (controller && controller->get_node()->get_current_state().label() == "active") {
      controller->get_node()->deactivate();
    }
  }

  void cycle(std::chrono::milliseconds period = 50ms)
  {
#ifdef TF2_SHM_CONTROL_V2
    for (auto & ref : references) {ref.set_value(0.0);}
#else
    for (auto & ref : references) {ASSERT_TRUE(ref->set_value(0.0));}
#endif
    time = time + rclcpp::Duration(period);
    ASSERT_EQ(controller->update(time, rclcpp::Duration(period)), return_type::OK);
  }

  tf2_shm::BufferOptions reader_options() const
  {
    tf2_shm::BufferOptions reader;
    reader.shm_namespace = options.shm_namespace;
    return reader;
  }

  pluginlib::ClassLoader<Controller> loader{
    "controller_interface", "controller_interface::ChainableControllerInterface"};
  tf2_shm::WriterOptions options;
#ifdef TF2_SHM_CONTROL_V2
  pluginlib::ClassLoader<controller_interface::ControllerInterface> legacy_loader{
    "controller_interface", "controller_interface::ControllerInterface"};
  std::deque<double> values;
  std::deque<hardware_interface::StateInterface> inputs;
  std::deque<hardware_interface::CommandInterface> outputs;
  std::vector<hardware_interface::CommandInterface> references;
#else
  std::vector<hardware_interface::CommandInterface::SharedPtr> outputs, references;
  std::vector<hardware_interface::StateInterface::SharedPtr> inputs;
#endif
  std::shared_ptr<controller_interface::ControllerInterfaceBase> controller;
  rclcpp::Time time{1, 0, RCL_ROS_TIME};
};

TEST_P(Controllers, WritesConfiguredEdgeAndReleasesClaim)
{
  tf2_shm::GraphWriter owner(options);
  tf2_shm::Buffer reader(reader_options());
  ASSERT_EQ(controller->get_node()->activate().label(), "active");
  time = controller->get_node()->now();
  const auto period = GetParam() == "DiffDriveController" ? 1ms : 50ms;
  cycle(period);
  // Simulate wheel motion, keeping the steering joints straight.
#ifdef TF2_SHM_CONTROL_V2
  for (size_t i = 0; i < inputs.size(); ++i) {
    if (inputs[i].get_prefix_name().find("front") != 0 || GetParam() == "MecanumDriveController") {
      values[outputs.size() + i] = 1.0;
    }
  }
#else
  for (auto & input : inputs) {
    if (input->get_prefix_name().find("front") != 0 || GetParam() == "MecanumDriveController") {
      ASSERT_TRUE(input->set_value(1.0));
    }
  }
#endif
  // Move again inside the default differential-drive ROS publication period.
  cycle(period);
  const auto sample = reader.lookupTransform("robot/odom", "robot/base", 0);
  ASSERT_EQ(sample.status, tf2_shm::Status::ok);
  EXPECT_NEAR(sample.pose.rotation.norm(), 1.0, 1e-10);
  if (GetParam() != "OmniWheelDriveController") {
    EXPECT_EQ(sample.timestamp, time.nanoseconds());
    EXPECT_GT(sample.pose.translation.x(), 0.0);
  } else {
    // All three omni wheels spinning together produce a yaw change. This controller
    // stamps odometry with its own clock instead of the supplied update time.
    EXPECT_GT(std::abs(sample.pose.rotation.z()), 1e-6);
    EXPECT_LE(sample.timestamp, controller->get_node()->now().nanoseconds());
  }
#ifndef TF2_SHM_CONTROL_V2
  // These controllers return OK on invalid references without estimating a new pose.
  // Never give the previous pose a fresh timestamp on that path.
  if (GetParam() == "DiffDriveController" || GetParam() == "OmniWheelDriveController") {
    ASSERT_TRUE(references.front()->set_value(std::numeric_limits<double>::quiet_NaN()));
    ASSERT_EQ(controller->update(time + rclcpp::Duration(50ms), rclcpp::Duration(50ms)),
      return_type::OK);
    const auto unchanged = reader.lookupTransform("robot/odom", "robot/base", 0);
    ASSERT_EQ(unchanged.status, tf2_shm::Status::ok);
    EXPECT_EQ(unchanged.timestamp, sample.timestamp);
  }
#endif
  ASSERT_EQ(controller->get_node()->deactivate().label(), "inactive");
  EXPECT_NO_THROW(tf2_shm::DirectRingWriter(options, "robot/odom", "robot/base"));
}

TEST_P(Controllers, RecoversAfterMissingReservationAndListenerRestart)
{
  // Missing reservations must not prevent activation or change update results.
  auto missing = options;
  missing.direct_writers.clear();
  auto owner = std::make_unique<tf2_shm::GraphWriter>(missing);
  ASSERT_EQ(controller->get_node()->activate().label(), "active");
  time = controller->get_node()->now();
  cycle();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller->get_node()->get_node_base_interface());
  for (int attempt = 0; attempt < 2; ++attempt) {
    owner.reset();
    cycle();  // Detect the retired listener before reconnecting.
    owner = std::make_unique<tf2_shm::GraphWriter>(options);
    tf2_shm::Buffer reader(reader_options());
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      cycle();
      if (reader.lookupTransform("robot/odom", "robot/base", 0)) {break;}
      std::this_thread::sleep_for(20ms);
    }
    EXPECT_EQ(reader.lookupTransform("robot/odom", "robot/base", 0).status, tf2_shm::Status::ok);
  }
}

const Names mobile_bases{
  "AckermannSteeringController", "BicycleSteeringController", "DiffDriveController",
#ifndef TF2_SHM_CONTROL_V2
  "OmniWheelDriveController",
#endif
  "MecanumDriveController", "TricycleSteeringController"};

INSTANTIATE_TEST_SUITE_P(MobileBases, Controllers, testing::ValuesIn(mobile_bases),
  [](const testing::TestParamInfo<std::string> & info) {return info.param;});
}  // namespace
