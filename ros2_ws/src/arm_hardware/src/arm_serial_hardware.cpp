#include "arm_hardware/arm_serial_hardware.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <sstream>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace arm_hardware
{
namespace
{
const rclcpp::Logger LOGGER = rclcpp::get_logger("ArmSerialHardware");

speed_t to_speed(int baud)
{
  switch (baud) {
    case 9600: return B9600;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: return B115200;
  }
}
}  // namespace

hardware_interface::CallbackReturn ArmSerialHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  auto param = [&](const std::string & key, const std::string & def) {
    auto it = info_.hardware_parameters.find(key);
    return it == info_.hardware_parameters.end() ? def : it->second;
  };
  port_ = param("serial_port", "/dev/ttyUSB0");
  baud_ = std::stoi(param("baud_rate", "115200"));
  range_topic_ = param("range_topic", "/ultrasonic/range");
  range_frame_ = param("range_frame_id", "ultrasonic_link");

  const size_t n = info_.joints.size();
  hw_cmd_pos_.assign(n, 0.0);
  hw_state_pos_.assign(n, 0.0);
  hw_state_vel_.assign(n, 0.0);
  prev_state_pos_.assign(n, 0.0);

  for (size_t i = 0; i < n; ++i) {
    const auto & joint = info_.joints[i];
    if (joint.command_interfaces.size() != 1 ||
      joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION)
    {
      RCLCPP_FATAL(LOGGER, "Joint '%s' needs exactly one 'position' command interface",
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    for (const auto & si : joint.state_interfaces) {
      if (si.name == hardware_interface::HW_IF_POSITION && !si.initial_value.empty()) {
        hw_state_pos_[i] = hw_cmd_pos_[i] = std::stod(si.initial_value);
      }
    }
  }
  return CallbackReturn::SUCCESS;
}

bool ArmSerialHardware::open_port()
{
  fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    RCLCPP_ERROR(LOGGER, "Cannot open %s: %s", port_.c_str(), std::strerror(errno));
    return false;
  }
  termios tty{};
  if (tcgetattr(fd_, &tty) != 0) {
    RCLCPP_ERROR(LOGGER, "tcgetattr failed: %s", std::strerror(errno));
    close_port();
    return false;
  }
  cfmakeraw(&tty);
  cfsetispeed(&tty, to_speed(baud_));
  cfsetospeed(&tty, to_speed(baud_));
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~CRTSCTS;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;
  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    RCLCPP_ERROR(LOGGER, "tcsetattr failed: %s", std::strerror(errno));
    close_port();
    return false;
  }
  tcflush(fd_, TCIOFLUSH);
  return true;
}

void ArmSerialHardware::close_port()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

hardware_interface::CallbackReturn ArmSerialHardware::on_configure(const rclcpp_lifecycle::State &)
{
  if (!open_port()) {
    return CallbackReturn::ERROR;
  }
  // ESP32 resets when the port opens (DTR); give it time to boot.
  usleep(2000 * 1000);
  tcflush(fd_, TCIFLUSH);

  range_node_ = std::make_shared<rclcpp::Node>("arm_hardware_range");
  range_pub_ = range_node_->create_publisher<sensor_msgs::msg::Range>(
    range_topic_, rclcpp::SensorDataQoS());
  rt_range_pub_ = std::make_unique<realtime_tools::RealtimePublisher<sensor_msgs::msg::Range>>(
    range_pub_);
  auto & m = rt_range_pub_->msg_;
  m.header.frame_id = range_frame_;
  m.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
  m.field_of_view = 0.26f;  // ~15 deg
  m.min_range = 0.02f;
  m.max_range = 2.0f;

  RCLCPP_INFO(LOGGER, "Opened %s @ %d", port_.c_str(), baud_);
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmSerialHardware::on_cleanup(const rclcpp_lifecycle::State &)
{
  rt_range_pub_.reset();
  range_pub_.reset();
  range_node_.reset();
  close_port();
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmSerialHardware::on_activate(const rclcpp_lifecycle::State &)
{
  // Wait briefly for the first state line so controllers start from the real pose.
  const auto t0 = std::chrono::steady_clock::now();
  while (!got_state_ && std::chrono::steady_clock::now() - t0 < std::chrono::seconds(2)) {
    read(rclcpp::Clock().now(), rclcpp::Duration(0, 0));
    usleep(10 * 1000);
  }
  if (!got_state_) {
    RCLCPP_WARN(LOGGER, "No state from ESP32 yet, starting from initial values");
  }
  hw_cmd_pos_ = hw_state_pos_;
  prev_state_pos_ = hw_state_pos_;
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmSerialHardware::on_deactivate(const rclcpp_lifecycle::State &)
{
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> ArmSerialHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_state_pos_[i]);
    out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_state_vel_[i]);
  }
  return out;
}

std::vector<hardware_interface::CommandInterface> ArmSerialHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_cmd_pos_[i]);
  }
  return out;
}

void ArmSerialHardware::handle_line(const std::string & line, const rclcpp::Time & time)
{
  if (line.size() < 3 || line[1] != ',') {
    return;
  }
  std::vector<double> vals;
  std::stringstream ss(line.substr(2));
  std::string tok;
  while (std::getline(ss, tok, ',')) {
    try {
      vals.push_back(std::stod(tok));
    } catch (...) {
      return;
    }
  }

  if (line[0] == 'S' && vals.size() == hw_state_pos_.size()) {
    hw_state_pos_ = vals;
    got_state_ = true;
  } else if (line[0] == 'R' && vals.size() == 1 && rt_range_pub_) {
    if (rt_range_pub_->trylock()) {
      auto & m = rt_range_pub_->msg_;
      m.header.stamp = time;
      m.range = vals[0] < 0.0 ? std::numeric_limits<float>::infinity() : static_cast<float>(vals[0]);
      rt_range_pub_->unlockAndPublish();
    }
  }
}

hardware_interface::return_type ArmSerialHardware::read(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  if (fd_ < 0) {
    return hardware_interface::return_type::ERROR;
  }
  char buf[256];
  ssize_t n;
  while ((n = ::read(fd_, buf, sizeof(buf))) > 0) {
    rx_buf_.append(buf, static_cast<size_t>(n));
  }
  if (rx_buf_.size() > 4096) {
    rx_buf_.clear();  // garbage / disconnected
  }
  size_t pos;
  while ((pos = rx_buf_.find('\n')) != std::string::npos) {
    std::string line = rx_buf_.substr(0, pos);
    rx_buf_.erase(0, pos + 1);
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    handle_line(line, time);
  }

  const double dt = period.seconds();
  for (size_t i = 0; i < hw_state_pos_.size(); ++i) {
    hw_state_vel_[i] = dt > 0.0 ? (hw_state_pos_[i] - prev_state_pos_[i]) / dt : 0.0;
    prev_state_pos_[i] = hw_state_pos_[i];
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type ArmSerialHardware::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (fd_ < 0) {
    return hardware_interface::return_type::ERROR;
  }
  std::string out = "J";
  char tmp[32];
  for (double q : hw_cmd_pos_) {
    if (!std::isfinite(q)) {
      return hardware_interface::return_type::OK;  // controller not ready yet
    }
    std::snprintf(tmp, sizeof(tmp), ",%.4f", q);
    out += tmp;
  }
  out += "\n";
  const ssize_t w = ::write(fd_, out.data(), out.size());
  if (w < 0 && errno != EAGAIN) {
    RCLCPP_ERROR_THROTTLE(LOGGER, *rclcpp::Clock::make_shared(), 2000,
      "Serial write failed: %s", std::strerror(errno));
  }
  return hardware_interface::return_type::OK;
}

}  // namespace arm_hardware

PLUGINLIB_EXPORT_CLASS(arm_hardware::ArmSerialHardware, hardware_interface::SystemInterface)
