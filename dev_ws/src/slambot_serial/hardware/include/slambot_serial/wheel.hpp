#ifndef SLAMBOT_SERIAL__WHEEL_HPP_
#define SLAMBOT_SERIAL__WHEEL_HPP_

#include <string>
#include <cmath>

struct Wheel
{
  std::string name;
  int enc = 0;
  double pos = 0.0;
  double rads_per_count = 0.0;

  void setup(const std::string & wheel_name, int counts_per_rev)
  {
    name = wheel_name;
    rads_per_count = (2.0 * M_PI) / counts_per_rev;
  }

  double calc_enc_angle() const { return enc * rads_per_count; }
};

#endif  // SLAMBOT_SERIAL__WHEEL_HPP_