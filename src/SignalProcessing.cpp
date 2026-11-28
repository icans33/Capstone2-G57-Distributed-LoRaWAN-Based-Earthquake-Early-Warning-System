#include "SignalProcessing.h"
#include <math.h>

namespace Eews {
Detector::Detector(const DetectorConfig& cfg) : cfg_(cfg) {}
void Detector::reset() {
  gx_ = gy_ = gz_ = 0;
  for (int i = 0; i < kStaN; ++i) shortQ_[i] = 0;
  for (int i = 0; i < kLtaN; ++i) longQ_[i] = 0;
  shortSum_ = longSum_ = 0;
  n_ = above_ = 0;
  for (float &v : recentHorizontal_) v = 0;
}
MotionResult Detector::update(Accel a) {
  MotionResult r;
  if (n_ == 0) { gx_ = a.x; gy_ = a.y; gz_ = a.z; }
  // A low-pass gravity estimator removes the static 1 g offset. It also
  // rejects low-frequency seismic motion: this is a demonstrator, not a seismometer.
  float tau = cfg_.gravityTimeConstantSec;
  if (tau < 0.1f) tau = 0.1f;
  const float alpha = 0.01f / (tau + 0.01f);
  gx_ += alpha * (a.x - gx_);
  gy_ += alpha * (a.y - gy_);
  gz_ += alpha * (a.z - gz_);
  const float x = (a.x - gx_) * 1000.0f;
  const float y = (a.y - gy_) * 1000.0f;
  const float z = (a.z - gz_) * 1000.0f;
  const float power = x*x + y*y + z*z;
  r.motionMg = sqrtf(power);
  r.horizontalMg = sqrtf(x*x + y*y);
  recentHorizontal_[n_ % 100] = r.horizontalMg;
  for (float v : recentHorizontal_) if (v > r.peakHorizontalMg) r.peakHorizontalMg = v;

  const int si = n_ % kStaN;
  const int li = n_ % kLtaN;
  shortSum_ += power - shortQ_[si]; shortQ_[si] = power;
  longSum_ += power - longQ_[li]; longQ_[li] = power;
  ++n_;
  r.warm = n_ >= static_cast<uint32_t>(kLtaN);
  const float sta = sqrtf(static_cast<float>(shortSum_ / kStaN));
  const float lta = sqrtf(static_cast<float>(longSum_ / kLtaN));
  r.staLta = lta > 0.1f ? sta / lta : 0;
  if (r.warm && r.staLta >= cfg_.ratioThreshold && sta >= cfg_.minMotionMg && r.motionMg >= cfg_.minMotionMg * 0.65f) {
    if (above_ < 65000) ++above_;
  } else above_ = 0;
  if (above_ == cfg_.triggerConsecutive && r.warm) r.triggered = true;
  return r;
}
float estimatedMmiFromPga(float pgaCms2) {
  if (!(pgaCms2 > 0.0f)) return NAN;
  const float value = 3.66f * log10f(pgaCms2) - 1.66f;
  return (value >= 5.0f && value <= 8.0f) ? value : NAN;
}
} // namespace Eews
