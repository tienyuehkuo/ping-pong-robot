#pragma once

namespace ball_physics
{

/// The last moment at which `is_before` holds, if it holds now and no longer after `seconds`.
template<typename Condition>
double time_of_change(double seconds, const Condition & is_before)
{
  double before = 0, after = seconds;
  // Halve the possible time again and again. Thirty times leaves far less than a nanosecond.
  for (int i = 0; i < 30; ++i) {
    const double middle = (before + after) / 2;
    (is_before(middle) ? before : after) = middle;
  }
  return before;
}

}  // namespace ball_physics
