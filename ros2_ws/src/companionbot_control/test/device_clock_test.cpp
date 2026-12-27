#include "companionbot_control/device_clock.hpp"
#include <stdexcept>
void check(bool result) {if(!result) throw std::runtime_error("device clock assertion");}
int main() {
  companionbot::DeviceClock clock;
  check(!clock.map(10, 10));
  check(!clock.observe(5, 10, 9, 20));
  check(clock.observe(1000000000, 100000, 100100, 1001100000));
  auto mapped = clock.map(100100, 1001100000);
  check(mapped && mapped->monotonic_ns == 1000600000);
  check(mapped->uncertainty_s >= .0005 && mapped->uncertainty_s < .0006);
  check(!clock.map(100100, 4000000000));
  check(!clock.map(150100, 1051100000)); // 50ms * conservative 5% exceeds 2ms.
  check(clock.observe(1000000000,100000,100100,1020000000));
  check(!clock.map(100100,1020000000)); // USB/scheduler latency cannot pass 2ms.
  clock.reset();
  check(!clock.map(100100,1020000000));
}
