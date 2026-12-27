#pragma once
#include <fstream>
#include <limits>
#include <string>
#include <time.h>
namespace companionbot::perception {
inline std::string host_clock_id() {
  std::ifstream boot("/proc/sys/kernel/random/boot_id");std::string id;
  return boot>>id?"linux-boot:"+id:std::string{};
}
inline double host_monotonic_seconds() {
  timespec ts{};
  if(clock_gettime(CLOCK_MONOTONIC,&ts)!=0) return std::numeric_limits<double>::quiet_NaN();
  return static_cast<double>(ts.tv_sec)+ts.tv_nsec*1e-9;
}
}  // namespace companionbot::perception
