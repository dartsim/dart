#pragma once

#include "dart_nb.hpp"

#include <cmath>

namespace dartnb {

inline void checkArmature(double value)
{
  if (!std::isfinite(value) || value < 0.0)
    throw nb::value_error("armature must be finite and non-negative");
}

} // namespace dartnb
