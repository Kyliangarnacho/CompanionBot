#pragma once

// Four-timestamp interval mapping. No arrival timestamp is a sensor timestamp.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>

namespace companionbot {
class DeviceClock {
 public:
  struct Mapping {std::int64_t monotonic_ns; double uncertainty_s;};
  void reset() {valid_ = false;}
  // t1/t4: host CLOCK_MONOTONIC before write / after complete ACK decode.
  // t2/t3: MCU receive-dispatch / immediately before ACK encoding, in us.
  // Serial buffering and scheduling enlarge this interval; they never disappear.
  bool observe(std::int64_t t1, std::uint64_t t2_us, std::uint64_t t3_us, std::int64_t t4) {
    if(t1 < 0 || t4 < t1 || t3_us < t2_us || t3_us > UINT64_C(9000000000000000)) return false;
    const auto t2 = static_cast<std::int64_t>(t2_us * 1000);
    const auto t3 = static_cast<std::int64_t>(t3_us * 1000);
    const auto low = t1-t2-1000, high = t4-t3+1000; // device us quantization
    if(high < low) return false;
    // Prefer a fresh sample, never shrink an interval by assuming symmetric USB.
    offset_ns_ = low + (high-low)/2;
    half_width_ns_ = (high-low)/2;
    observed_ns_ = t4;
    observed_device_ns_ = t3;
    valid_ = true;
    return true;
  }
  std::optional<Mapping> map(std::uint64_t device_us, std::int64_t now_ns) const {
    if(!valid_ || now_ns < observed_ns_ || now_ns-observed_ns_ > 2000000000LL ||
      device_us > UINT64_C(9000000000000000)) return std::nullopt;
    // Conservative 5% engineering envelope for the untrimmed internal HSI/PLL,
    // deliberately wider than the G474 HSI16 datasheet tolerance. Never assume
    // a crystal-quality ppm clock. Age covers samples before AND after probe.
    const auto device_ns=static_cast<std::int64_t>(device_us*1000);
    const double age=std::abs(static_cast<double>(device_ns-observed_device_ns_));
    const double uncertainty = (half_width_ns_ + age*.05 + 50000.0)*1e-9;
    if(!std::isfinite(uncertainty) || uncertainty > .002) return std::nullopt;
    return Mapping{static_cast<std::int64_t>(device_us*1000)+offset_ns_, uncertainty};
  }
 private:
  bool valid_ = false;
  std::int64_t offset_ns_{}, half_width_ns_{}, observed_ns_{}, observed_device_ns_{};
};
}  // namespace companionbot
