// ROS services and a safety-state topic over Nova2sDashboard's GPIO (nova2s_driver).
//
//   ~/enable  ~/disable  ~/clear_error       nova2s_msgs/srv/Power
//   ~/request_control  ~/start_drag  ~/stop_drag   nova2s_msgs/srv/Power (2026-12-22)
//   ~/set_output                             nova2s_msgs/srv/SetOutput
//   ~/read_input  ~/read_output              nova2s_msgs/srv/ReadSignal
//   ~/safety_state                           nova2s_msgs/msg/SafetyState
//
// A service writes one request into the GPIO command interfaces (request_seq last, a number
// greater than any before) from update(), and answers when the hardware's request_done says
// that number. Requests are one at a time; a second one while the first is out is answered
// BUSY and never written. The hardware does the sending, checks and judging; this controller
// only relays, and decides nothing about the arm.
//
// Who may call these services is not decided here: the services are meant for the arm
// supervisor alone, and SROS2's permissions (inou-robot-studio-ros2's security/) say so.
#ifndef NOVA2S_CONTROLLERS__DASHBOARD_CONTROLLER_HPP_
#define NOVA2S_CONTROLLERS__DASHBOARD_CONTROLLER_HPP_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

#include "controller_interface/controller_interface.hpp"
#include "nova2s_msgs/msg/dashboard_result.hpp"
#include "nova2s_msgs/msg/safety_state.hpp"
#include "nova2s_msgs/srv/power.hpp"
#include "nova2s_msgs/srv/read_signal.hpp"
#include "nova2s_msgs/srv/set_output.hpp"
#include "realtime_tools/realtime_publisher.hpp"

namespace nova2s_controllers
{

// The request kinds of Nova2sDashboard (nova2s_driver/nova2s_dashboard.hpp).
enum class Kind : int
{
  kEnable = 1,
  kDisable = 2,
  kClearError = 3,
  kSetOutput = 4,
  kReadOutput = 5,
  kReadInput = 6,
  kRequestControl = 7,
  kStartDrag = 8,
  kStopDrag = 9,
};

std::string meaning_of(std::uint8_t code);

class DashboardController : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  // For the tests: the same path a service takes.
  nova2s_msgs::msg::DashboardResult ask(Kind kind, int terminal, double value);

private:
  struct Pending
  {
    double seq = 0.0;
    std::uint64_t activation = 0;  // which activation took it: a seq may come again after one
    Kind kind = Kind::kEnable;
    double terminal = 0.0;
    double value = 0.0;
    bool written = false;
    bool answered = false;
    nova2s_msgs::msg::DashboardResult result;
  };

  std::string name_of(const std::string & interface) const {return dashboard_ + "/" + interface;}
  double state(std::size_t index) const;

  std::string dashboard_;  // the dashboard hardware's name, the GPIO interfaces' prefix
  std::chrono::milliseconds answer_timeout_{0};
  double publish_period_s_ = 0.0;

  std::mutex mutex_;
  std::condition_variable answered_;
  std::optional<Pending> pending_;  // mutex_
  double next_seq_ = 0.0;           // mutex_
  std::uint64_t activation_ = 0;    // mutex_; counts activations
  std::atomic<bool> active_{false};

  rclcpp::Service<nova2s_msgs::srv::Power>::SharedPtr enable_, disable_, clear_error_,
    request_control_, start_drag_, stop_drag_;
  rclcpp::Service<nova2s_msgs::srv::SetOutput>::SharedPtr set_output_;
  rclcpp::Service<nova2s_msgs::srv::ReadSignal>::SharedPtr read_input_, read_output_;
  rclcpp::CallbackGroup::SharedPtr services_group_;
  std::shared_ptr<rclcpp::Publisher<nova2s_msgs::msg::SafetyState>> safety_publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<nova2s_msgs::msg::SafetyState>>
  safety_;
  rclcpp::Time last_published_{0, 0, RCL_ROS_TIME};
  bool published_once_ = false;
};

}  // namespace nova2s_controllers

#endif  // NOVA2S_CONTROLLERS__DASHBOARD_CONTROLLER_HPP_
