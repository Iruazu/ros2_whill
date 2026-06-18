// Copyright (c) 2024 WHILL, Inc.
// Released under the MIT license
// https://opensource.org/licenses/mit-license.php

/**
 * @file    whill_node.hpp
 * @brief   Definitions of the unique node that works as WHILL
 */
#ifndef WHILL_DRIVER_WHILL_NODE_H_
#define WHILL_DRIVER_WHILL_NODE_H_

#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/string.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "whill_msgs/msg/model_cr2_state.hpp"
#include "whill_msgs/srv/set_battery_saving.hpp"
#include "whill_msgs/srv/set_battery_voltage_out.hpp"
#include "whill_msgs/srv/set_power.hpp"
#include "whill_msgs/srv/set_speed_profile.hpp"

#include "angles/angles.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "model_cr2/whill.hpp"

namespace whill_driver
{

class WhillNode : public rclcpp::Node
{
public:
  RCLCPP_PUBLIC
  WhillNode();

  explicit WhillNode(const rclcpp::NodeOptions & options);

  RCLCPP_PUBLIC
  ~WhillNode();

private:
  void Initialize();
  std::shared_ptr<model_cr2::Whill> whill_;

  void OnStatesModelCr2Timer();
  rclcpp::TimerBase::SharedPtr states_model_cr2_timer_;
  rclcpp::Publisher<whill_msgs::msg::ModelCr2State>::SharedPtr states_model_cr2_pub_;

  // Differential-drive odometry derived from motor angle deltas.
  // TF is intentionally NOT broadcast here: in the downstream stack this
  // /whill/odom is fused with IMU by robot_localization, and the EKF owns
  // the odom -> base_link TF. Publishing TF from both ends would cause a
  // conflict (REP-105: exactly one publisher per edge).
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;

  // Previous-sample state for wrap-aware angle differencing.
  // We keep only the two angles (not the whole ModelCr2State) because the
  // odometry math depends solely on them; holding a SharedPtr to the full
  // message would extend the lifetime of unrelated fields unnecessarily.
  bool has_prev_state_ = false;
  float prev_right_angle_ = 0.0f;
  float prev_left_angle_ = 0.0f;
  rclcpp::Time prev_stamp_;

  // Integrated pose in the odom frame. Reset to zero at node start, which
  // matches the EKF expectation of a fresh odom origin per launch.
  double x_ = 0.0;
  double y_ = 0.0;
  double yaw_ = 0.0;

  // Frame ids are parameterised so downstream launches can prefix them
  // (e.g. multi-robot deployments) without rebuilding the driver.
  std::string odom_frame_id_;
  std::string base_frame_id_;

  void OnControllerJoy(const sensor_msgs::msg::Joy::SharedPtr joy);
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr controller_joy_sub_;

  void OnControllerCmdVel(const geometry_msgs::msg::Twist::SharedPtr cmd_vel);
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr controller_cmd_vel_sub_;

  void OnSetPowerSrv(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<whill_msgs::srv::SetPower::Request> request,
    const std::shared_ptr<whill_msgs::srv::SetPower::Response> response);
  rclcpp::Service<whill_msgs::srv::SetPower>::SharedPtr set_power_srv_;

  void OnSetSpeedProfileSrv(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<whill_msgs::srv::SetSpeedProfile::Request> request,
    const std::shared_ptr<whill_msgs::srv::SetSpeedProfile::Response> response);
  rclcpp::Service<whill_msgs::srv::SetSpeedProfile>::SharedPtr set_speed_profile_srv_;

  void OnSetBatteryVoltageOutSrv(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<whill_msgs::srv::SetBatteryVoltageOut::Request> request,
    const std::shared_ptr<whill_msgs::srv::SetBatteryVoltageOut::Response> response);
  rclcpp::Service<whill_msgs::srv::SetBatteryVoltageOut>::SharedPtr set_battery_voltage_out_srv_;

  void OnSetBatterySavingSrv(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<whill_msgs::srv::SetBatterySaving::Request> request,
    const std::shared_ptr<whill_msgs::srv::SetBatterySaving::Response> response);
  rclcpp::Service<whill_msgs::srv::SetBatterySaving>::SharedPtr set_battery_saving_srv_;

  int ConvertToWhillJoy(float raw_joy);
  bool IsOutside(uint8_t target, uint8_t end1, uint8_t end2);
};

}  // namespace whill_driver

#endif  // WHILL_DRIVER_WHILL_NODE_H_
