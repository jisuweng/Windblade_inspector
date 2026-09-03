#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fcntl.h>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <sys/ioctl.h>
#include <unistd.h>
#include <vector>

#include <Eigen/Core>

namespace wtb_control {

inline int openTerminalDescriptor() {
  int descriptor = ::open("/dev/tty", O_WRONLY | O_CLOEXEC);
  if (descriptor >= 0 && ::isatty(descriptor)) {
    return descriptor;
  }
  if (descriptor >= 0) {
    ::close(descriptor);
  }

  const std::string parent_stdout =
      "/proc/" + std::to_string(::getppid()) + "/fd/1";
  descriptor = ::open(parent_stdout.c_str(), O_WRONLY | O_CLOEXEC);
  if (descriptor >= 0 && ::isatty(descriptor)) {
    return descriptor;
  }
  if (descriptor >= 0) {
    ::close(descriptor);
  }
  return -1;
}

inline bool terminalVisualizationAvailable(const bool requested) {
  if (!requested) {
    return false;
  }
  const int descriptor = openTerminalDescriptor();
  if (descriptor < 0) {
    return false;
  }
  ::close(descriptor);
  return true;
}

struct DashboardSnapshot {
  bool odom_online{false};
  bool mavros_online{false};
  bool armed{false};
  bool have_mavros_state{false};
  bool have_epoch{false};
  Eigen::Vector3d position{Eigen::Vector3d::Constant(
      std::numeric_limits<double>::quiet_NaN())};
  double yaw{std::numeric_limits<double>::quiet_NaN()};
  Eigen::Vector3d command{Eigen::Vector3d::Zero()};
  double yaw_rate{0.0};
  double error{std::numeric_limits<double>::quiet_NaN()};
  int blade_id{1};
  std::uint32_t epoch{0};
  std::string mode{"--"};
  std::string compatibility_state{"--"};
  std::string mission_state{"--"};
  std::string hub_state{"--"};
  std::string blade_state{"--"};
  std::string blade_segment{"--"};
  std::string fault_reason{"--"};
  std::string phase;
  std::string source{"--"};
  std::string detail;
  std::string output_topic;
};

class TerminalVisualizer {
 public:
  TerminalVisualizer() = default;
  ~TerminalVisualizer() { close(); }

  TerminalVisualizer(const TerminalVisualizer&) = delete;
  TerminalVisualizer& operator=(const TerminalVisualizer&) = delete;

  void initialize(const bool requested) {
    if (!requested || file_descriptor_ >= 0) {
      return;
    }
    file_descriptor_ = openTerminalDescriptor();
  }

  bool enabled() const { return file_descriptor_ >= 0; }

  void render(const DashboardSnapshot& snapshot) {
    if (!enabled()) {
      return;
    }
    const int terminal_columns = columns();
    const std::size_t inner =
        static_cast<std::size_t>(terminal_columns - 2);
    std::vector<std::string> lines;
    auto row = [&lines, inner](const std::string& raw) {
      const std::string content = clip(raw, inner);
      lines.emplace_back("|" + content +
                         std::string(inner - content.size(), ' ') + "|");
    };
    auto separator = [&lines, inner]() {
      lines.emplace_back("+" + std::string(inner, '-') + "+");
    };

    separator();
    row("WTB INSPECTION  /  LIVE STATUS");
    separator();
    row("MISSION: " + snapshot.mission_state +
        "    LEGACY: " + snapshot.compatibility_state +
        "    EPOCH: " +
        (snapshot.have_epoch ? std::to_string(snapshot.epoch) : "--"));
    row("HUB: " + snapshot.hub_state +
        "    BLADE FSM: " + snapshot.blade_state +
        "    SEGMENT: " + snapshot.blade_segment +
        "    BLADE ID: " + std::to_string(snapshot.blade_id));
    row("FAULT: " + snapshot.fault_reason);
    separator();
    row("ODOM: " + std::string(snapshot.odom_online ? "ONLINE" : "WAITING") +
        "    MAVROS: " +
        (snapshot.mavros_online ? "ONLINE" : "WAITING") +
        "    MODE: " + snapshot.mode + "    ARMED: " +
        (snapshot.have_mavros_state
             ? (snapshot.armed ? "YES" : "NO")
             : "--"));
    row("POSITION  X: " + number(snapshot.position.x()) +
        "    Y: " + number(snapshot.position.y()) +
        "    Z: " + number(snapshot.position.z()) +
        "    YAW: " + number(snapshot.yaw));
    row("COMMAND   X: " + number(snapshot.command.x()) +
        "    Y: " + number(snapshot.command.y()) +
        "    Z: " + number(snapshot.command.z()) +
        "    YAW_RATE: " + number(snapshot.yaw_rate));
    separator();
    row("PHASE: " + snapshot.phase + "    CONTROL: " + snapshot.source +
        "    ERROR: " + number(snapshot.error));
    row("DETAIL: " + snapshot.detail);
    separator();
    row("SOLE MOTION OUTPUT: " + snapshot.output_topic);
    row("Ctrl-C to stop; stale inputs force safety HOLD and zero velocity.");
    separator();

    std::ostringstream output;
    output << "\033[H\033[2J";
    for (const std::string& line : lines) {
      output << line << '\n';
    }
    const std::string rendered = output.str();
    if (::write(file_descriptor_, rendered.data(), rendered.size()) < 0) {
      close();
    }
  }

 private:
  void close() {
    if (file_descriptor_ < 0) {
      return;
    }
    const std::string finish = "\033[0m\n";
    (void)::write(file_descriptor_, finish.data(), finish.size());
    ::close(file_descriptor_);
    file_descriptor_ = -1;
  }

  int columns() const {
    struct winsize size {};
    if (file_descriptor_ >= 0 &&
        ::ioctl(file_descriptor_, TIOCGWINSZ, &size) == 0 &&
        size.ws_col > 0) {
      return std::max(88, std::min(148, static_cast<int>(size.ws_col)));
    }
    return 112;
  }

  static std::string number(const double value, const int precision = 3) {
    if (!std::isfinite(value)) {
      return "--";
    }
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(precision) << value;
    return stream.str();
  }

  static std::string clip(const std::string& text, const std::size_t width) {
    if (text.size() <= width) {
      return text;
    }
    if (width <= 3) {
      return text.substr(0, width);
    }
    return text.substr(0, width - 3) + "...";
  }

  int file_descriptor_{-1};
};

}  // namespace wtb_control
