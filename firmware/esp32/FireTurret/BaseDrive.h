#pragma once

// Logical chassis-forward duties, before motor wiring polarity is applied.
// Forward is a mapping only: automatic forward approach is not enabled.
enum class BaseMotion { Forward, Left, Right };
struct BaseDemand { int left; int right; };
inline BaseDemand baseDemand(BaseMotion motion, int duty) {
  switch(motion) {
    case BaseMotion::Left: return {0,duty};
    case BaseMotion::Right: return {duty,0};
    default: return {duty,duty};
  }
}
