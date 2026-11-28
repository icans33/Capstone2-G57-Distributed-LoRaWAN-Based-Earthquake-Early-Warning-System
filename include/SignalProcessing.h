#pragma once
#include <stdint.h>

namespace Eews {
struct Accel { float x, y, z; };  // gravitational acceleration, g
struct DetectorConfig {
  float ratioThreshold = 3.0f;
  float minMotionMg = 18.0f;
  uint16_t triggerConsecutive = 3;
  float gravityTimeConstantSec = 1.0f;
};
struct MotionResult {
  float motionMg = 0.0f;        // three-axis high-pass magnitude
  float horizontalMg = 0.0f;    // x/y high-pass magnitude (mount orientation required)
  float staLta = 0.0f;
  float peakHorizontalMg = 0.0f; // last 1s horizontal peak proxy, not certified PGA
  bool warm = false;
  bool triggered = false;
};

class Detector {
 public:
  static constexpr int kStaN = 20;  // 0.2 s @ 100 Hz
  static constexpr int kLtaN = 500; // 5.0 s @ 100 Hz
  explicit Detector(const DetectorConfig& cfg = DetectorConfig());
  MotionResult update(Accel a);
  void reset();
  void setConfig(DetectorConfig c) { cfg_ = c; }
  DetectorConfig config() const { return cfg_; }
 private:
  DetectorConfig cfg_;
  float gx_ = 0, gy_ = 0, gz_ = 0;
  float shortQ_[kStaN] = {0}, longQ_[kLtaN] = {0};
  double shortSum_ = 0, longSum_ = 0;
  uint32_t n_ = 0;
  uint16_t above_ = 0;
  float recentHorizontal_[100] = {0};
};

// USGS Wald et al. empirical PGA/MMI relationship VALID ONLY for MMI V-VIII.
// Input in cm/s^2; returns NaN outside the calibrated range.
float estimatedMmiFromPga(float pgaCms2);
} // namespace Eews
