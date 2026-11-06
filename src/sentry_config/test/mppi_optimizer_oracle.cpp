// Exercise the installed optimizer's arithmetic without creating any ROS node,
// costmap, motion loop or noise-generator thread. No malformed navigation stack.
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "nav2_mppi_controller/optimizer.hpp"
#include "rcutils/logging.h"

class OffsetProbe : public mppi::Optimizer
{
public:
  void check(double frequency, double model_dt)
  {
    settings_.shift_control_sequence = false;  // independent cold-start state
    settings_.model_dt = static_cast<float>(model_dt);
    setOffset(frequency);  // linked Nav2 implementation, not a duplicated predicate
  }

  bool shifts() const {return settings_.shift_control_sequence;}
  std::uint32_t model_bits() const
  {
    std::uint32_t bits;
    std::memcpy(&bits, &settings_.model_dt, sizeof(bits));
    return bits;
  }
};

int main()
{
  static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
  rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
  OffsetProbe probe;
  double frequency, model_dt;
  while (std::cin >> frequency >> model_dt) {
    if (!std::isfinite(frequency) || frequency <= 0.0 || !std::isfinite(model_dt) ||
      std::abs(model_dt) > std::numeric_limits<float>::max())
    {
      return 2;  // representation-invalid inputs belong to the parser tests
    }
    bool accepted = true;
    try {
      probe.check(frequency, model_dt);
    } catch (const std::runtime_error &) {
      accepted = false;
    }
    std::cout << accepted << ' ' << probe.shifts() << ' ' << probe.model_bits() << '\n';
  }
  return std::cin.eof() ? 0 : 2;
}
