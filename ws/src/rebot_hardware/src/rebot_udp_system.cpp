#include "rebot_hardware/rebot_udp_system.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cmath>
#include <cstring>
#include <regex>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace rebot_hardware
{
namespace
{
constexpr char kSetpoint[4] = {'R', 'B', 'S', '1'};
constexpr char kSubscribe[4] = {'R', 'B', 'Q', '1'};
constexpr char kState[4] = {'R', 'B', 'T', '1'};
// state header: magic[4] u32 seq f64 time u8 mode u8 flags u8 n  (little endian, packed)
constexpr size_t kStateHdr = 4 + 4 + 8 + 3;
constexpr size_t kSpHdr = 4 + 4 + 8 + 2;
const rclcpp::Logger LOG = rclcpp::get_logger("RebotUdpSystem");

bool resolve(const std::string & host, int port, sockaddr_in & out)
{
  addrinfo hints{};
  hints.ai_family = AF_INET;
  addrinfo * res = nullptr;
  if (getaddrinfo(host.c_str(), nullptr, &hints, &res) != 0 || !res) {return false;}
  out = *reinterpret_cast<sockaddr_in *>(res->ai_addr);
  out.sin_port = htons(static_cast<uint16_t>(port));
  freeaddrinfo(res);
  return true;
}
}  // namespace

hardware_interface::CallbackReturn RebotUdpSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  auto get = [&](const std::string & k, const std::string & d) {
      auto it = info_.hardware_parameters.find(k);
      return it == info_.hardware_parameters.end() ? d : it->second;
    };
  host_ = get("driver_host", "127.0.0.1");
  udp_port_ = std::stoi(get("driver_udp_port", "7701"));
  http_port_ = std::stoi(get("driver_http_port", "7700"));
  state_timeout_s_ = std::stod(get("state_timeout_s", "0.25"));
  connect_timeout_s_ = std::stod(get("connect_timeout_s", "30"));
  n_ = info_.joints.size();
  for (const auto & j : info_.joints) {
    bool has_pos = false;
    for (const auto & c : j.command_interfaces) {
      has_pos |= c.name == hardware_interface::HW_IF_POSITION;
    }
    if (!has_pos) {
      RCLCPP_FATAL(LOG, "joint %s needs a position command interface", j.name.c_str());
      return CallbackReturn::ERROR;
    }
  }
  pos_.assign(n_, 0.0);
  vel_.assign(n_, 0.0);
  eff_.assign(n_, 0.0);
  cmd_pos_.assign(n_, std::nan(""));
  cmd_vel_.assign(n_, std::nan(""));
  return CallbackReturn::SUCCESS;
}

bool RebotUdpSystem::fetch_joint_names(std::vector<std::string> & names, std::string & err)
{
  sockaddr_in a{};
  if (!resolve(host_, http_port_, a)) {err = "cannot resolve " + host_; return false;}
  int s = socket(AF_INET, SOCK_STREAM, 0);
  timeval tv{2, 0};
  setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
  if (connect(s, reinterpret_cast<sockaddr *>(&a), sizeof(a)) != 0) {
    close(s);
    err = "rebot-driver HTTP API not reachable at " + host_ + ":" + std::to_string(http_port_);
    return false;
  }
  std::string req = "GET /info HTTP/1.0\r\nHost: " + host_ + "\r\n\r\n";
  ::send(s, req.data(), req.size(), 0);
  std::string resp;
  char buf[4096];
  ssize_t k;
  while ((k = recv(s, buf, sizeof(buf), 0)) > 0) {resp.append(buf, static_cast<size_t>(k));}
  close(s);
  auto body = resp.find("\"joints\"");
  if (body == std::string::npos) {err = "unexpected /info reply"; return false;}
  std::regex re("\"name\"\\s*:\\s*\"([^\"]+)\"");
  auto end = resp.find(']', body);
  std::string arr = resp.substr(body, end - body);
  for (std::sregex_iterator it(arr.begin(), arr.end(), re), e; it != e; ++it) {
    names.push_back((*it)[1]);
  }
  return true;
}

void RebotUdpSystem::send_subscribe()
{
  ::sendto(sock_, kSubscribe, 4, 0, reinterpret_cast<sockaddr *>(&addr_), sizeof(addr_));
  last_sub_ = steady_.now().seconds();
}

hardware_interface::CallbackReturn RebotUdpSystem::on_configure(const rclcpp_lifecycle::State &)
{
  std::vector<std::string> names;
  std::string err;
  const double t_end = steady_.now().seconds() + connect_timeout_s_;
  while (!fetch_joint_names(names, err)) {
    if (steady_.now().seconds() > t_end) {
      RCLCPP_FATAL(LOG, "%s (waited %.0f s). Start rebot-driver on the host first.", err.c_str(),
        connect_timeout_s_);
      return CallbackReturn::ERROR;
    }
    RCLCPP_WARN_THROTTLE(LOG, steady_, 5000, "%s; waiting for rebot-driver...", err.c_str());
    names.clear();
    usleep(500000);
  }
  if (names.size() != n_) {
    RCLCPP_FATAL(LOG, "driver has %zu joints, URDF ros2_control has %zu", names.size(), n_);
    return CallbackReturn::ERROR;
  }
  for (size_t i = 0; i < n_; ++i) {
    if (names[i] != info_.joints[i].name) {
      RCLCPP_FATAL(LOG, "joint order mismatch at %zu: driver '%s', URDF '%s'", i, names[i].c_str(),
        info_.joints[i].name.c_str());
      return CallbackReturn::ERROR;
    }
  }
  if (!resolve(host_, udp_port_, addr_)) {
    RCLCPP_FATAL(LOG, "cannot resolve driver host %s", host_.c_str());
    return CallbackReturn::ERROR;
  }
  sock_ = socket(AF_INET, SOCK_DGRAM, 0);
  fcntl(sock_, F_SETFL, O_NONBLOCK);
  send_subscribe();
  if (!poll_state(1.0)) {
    RCLCPP_FATAL(LOG, "no state from rebot-driver UDP %s:%d", host_.c_str(), udp_port_);
    close(sock_);
    sock_ = -1;
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(LOG, "connected to rebot-driver at %s (udp %d), %zu joints, driver mode %u", host_.c_str(),
    udp_port_, n_, mode_);
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RebotUdpSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  if (sock_ >= 0) {close(sock_);}
  sock_ = -1;
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type RebotUdpSystem::perform_command_mode_switch(
  const std::vector<std::string> & start_interfaces, const std::vector<std::string> &)
{
  // A controller is about to claim our command interfaces. JTC starts from the command interface
  // value if set, so make that the measured pose: a restarted stream must begin where the arm is.
  if (!start_interfaces.empty()) {
    cmd_pos_ = pos_;
    std::fill(cmd_vel_.begin(), cmd_vel_.end(), 0.0);
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::CallbackReturn RebotUdpSystem::on_error(const rclcpp_lifecycle::State &)
{
  // Lost the driver (restarted, stalled). Return to UNCONFIGURED so the manager can reconnect
  // with set_hardware_component_state; the driver itself is already holding the arm.
  RCLCPP_ERROR(LOG, "lost rebot-driver; hardware back to unconfigured (rebot manager reconnects on enable)");
  if (sock_ >= 0) {close(sock_);}
  sock_ = -1;
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RebotUdpSystem::on_activate(const rclcpp_lifecycle::State &)
{
  if (!poll_state(0.5)) {
    RCLCPP_ERROR(LOG, "no state from rebot-driver");
    return CallbackReturn::ERROR;
  }
  cmd_pos_ = pos_;               // start commanding exactly where the arm is
  std::fill(cmd_vel_.begin(), cmd_vel_.end(), 0.0);
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RebotUdpSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  // Stop streaming: the driver decelerates and holds on its own (never goes limp).
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> RebotUdpSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (size_t i = 0; i < n_; ++i) {
    const auto & nm = info_.joints[i].name;
    out.emplace_back(nm, hardware_interface::HW_IF_POSITION, &pos_[i]);
    out.emplace_back(nm, hardware_interface::HW_IF_VELOCITY, &vel_[i]);
    out.emplace_back(nm, hardware_interface::HW_IF_EFFORT, &eff_[i]);
  }
  return out;
}

std::vector<hardware_interface::CommandInterface> RebotUdpSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  for (size_t i = 0; i < n_; ++i) {
    const auto & nm = info_.joints[i].name;
    out.emplace_back(nm, hardware_interface::HW_IF_POSITION, &cmd_pos_[i]);
    for (const auto & c : info_.joints[i].command_interfaces) {
      if (c.name == hardware_interface::HW_IF_VELOCITY) {
        out.emplace_back(nm, hardware_interface::HW_IF_VELOCITY, &cmd_vel_[i]);
      }
    }
  }
  return out;
}

bool RebotUdpSystem::poll_state(double wait_s)
{
  const double t_end = steady_.now().seconds() + wait_s;
  bool got = false;
  std::vector<uint8_t> buf(64 + 24 * n_);
  do {
    while (true) {
      ssize_t k = ::recv(sock_, buf.data(), buf.size(), 0);
      if (k <= 0) {break;}
      if (static_cast<size_t>(k) < kStateHdr || std::memcmp(buf.data(), kState, 4) != 0) {continue;}
      uint8_t n = buf[kStateHdr - 1];
      if (n != n_ || static_cast<size_t>(k) != kStateHdr + 24 * n_) {continue;}
      mode_ = buf[16];
      flags_ = buf[17];
      for (size_t i = 0; i < n_; ++i) {
        double v[3];
        std::memcpy(v, buf.data() + kStateHdr + 24 * i, 24);
        pos_[i] = v[0];
        vel_[i] = v[1];
        eff_[i] = v[2];
      }
      got = true;
    }
    if (got) {break;}
    if (wait_s > 0) {usleep(1000);}
  } while (steady_.now().seconds() < t_end);
  if (got) {
    last_state_ = steady_.now();
    have_state_ = true;
  }
  return got;
}

hardware_interface::return_type RebotUdpSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (steady_.now().seconds() - last_sub_ > 0.5) {send_subscribe();}
  poll_state(0.0);
  if (!have_state_ || (steady_.now() - last_state_).seconds() > state_timeout_s_) {
    RCLCPP_ERROR(LOG, "lost contact with rebot-driver (no state for %.0f ms); the driver holds the arm",
      have_state_ ? (steady_.now() - last_state_).seconds() * 1000 : -1.0);
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RebotUdpSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  bool have_vel = true;
  for (size_t i = 0; i < n_; ++i) {
    if (!std::isfinite(cmd_pos_[i])) {return hardware_interface::return_type::OK;}  // nothing commanded yet
    have_vel &= std::isfinite(cmd_vel_[i]);
  }
  std::vector<uint8_t> pkt(kSpHdr + 8 * n_ * (have_vel ? 2 : 1));
  std::memcpy(pkt.data(), kSetpoint, 4);
  std::memcpy(pkt.data() + 4, &seq_, 4);
  double t = steady_.now().seconds();
  std::memcpy(pkt.data() + 8, &t, 8);
  pkt[16] = static_cast<uint8_t>(n_);
  pkt[17] = have_vel ? 1 : 0;
  std::memcpy(pkt.data() + kSpHdr, cmd_pos_.data(), 8 * n_);
  if (have_vel) {std::memcpy(pkt.data() + kSpHdr + 8 * n_, cmd_vel_.data(), 8 * n_);}
  ::sendto(sock_, pkt.data(), pkt.size(), 0, reinterpret_cast<sockaddr *>(&addr_), sizeof(addr_));
  ++seq_;
  return hardware_interface::return_type::OK;
}

}  // namespace rebot_hardware

PLUGINLIB_EXPORT_CLASS(rebot_hardware::RebotUdpSystem, hardware_interface::SystemInterface)
