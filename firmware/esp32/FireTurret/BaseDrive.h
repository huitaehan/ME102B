#pragma once

// Logical chassis-forward duties, before motor wiring polarity is applied.
// Left/Right are tank (pivot) turns: both wheels at equal duty, opposite directions.
// Forward is a mapping only: automatic forward approach is not enabled.
enum class BaseMotion { Forward, Left, Right };
struct BaseDemand { int left; int right; };
inline BaseDemand baseDemand(BaseMotion motion, int duty) {
  switch(motion) {
    case BaseMotion::Left: return {-duty,duty};
    case BaseMotion::Right: return {duty,-duty};
    default: return {duty,duty};
  }
}
