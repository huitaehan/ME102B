"""Ideal, drag-free trajectory from a rotating, collinear nozzle.

All lengths are metres; u is nozzle exit speed in m/s, angles are degrees above
horizontal. x_f and x_t share a horizontal origin; y_f, y_0 and y_t share the
vertical datum described in launch_angle. Water-jet calibration is still required.
"""

import math

G = 9.81

class OutOfRange(Exception):
    pass

def miss(beta_deg, x_f, y_f, u, L, x_t, y_t, y_0):
    """Predicted height minus target height at the target's horizontal position."""
    b = math.radians(beta_deg)
    dx = x_f - (x_t + L * math.cos(b))
    t = dx / (u * math.cos(b))
    y = y_0 + y_t + L * math.sin(b) + u * math.sin(b) * t - 0.5 * G * t ** 2
    return y - y_f

def bisect(lo, hi, f, tol=1e-7):
    """Find a bracketed zero without scanning beyond the supplied angle limits."""
    if not (math.isfinite(tol) and tol > 0 and lo <= hi):
        raise ValueError("invalid root bracket/tolerance")
    f_lo, f_hi = f(lo), f(hi)
    if not (math.isfinite(f_lo) and math.isfinite(f_hi)):
        raise ValueError("nonfinite trajectory")
    if f_lo == 0:
        return lo
    if f_hi == 0:
        return hi
    if (f_lo > 0) == (f_hi > 0):
        raise ValueError("root is not bracketed")
    while hi - lo > tol:
        mid = (lo + hi) / 2
        f_mid = f(mid)
        if not math.isfinite(f_mid):
            raise ValueError("nonfinite trajectory")
        if f_mid == 0:
            return mid
        if (f_lo > 0) != (f_mid > 0):
            hi = mid
        else:
            lo, f_lo = mid, f_mid
    return (lo + hi) / 2

def launch_angle(x_f, y_f, u, L, x_t, y_t, y_0, prefer="low", beta_min=-10, beta_max=58, step=0.1):
    """Return the low/high feasible angle within the inclusive mechanical limits.

    Pivot = (x_t, y_0+y_t); nozzle exit = pivot + L*(cos(beta), sin(beta)).
    Require x_f > x_t+L, conservatively keeping the target beyond the entire
    nozzle sweep and guaranteeing positive flight time throughout the interval.
    `step` is retained/validated for compatibility; solving no longer uses a grid.
    """
    values = (x_f, y_f, u, L, x_t, y_t, y_0, beta_min, beta_max, step)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("geometry, speed and angle limits must be finite")
    if u <= 0 or L < 0 or step <= 0 or not -90 < beta_min < beta_max < 90:
        raise ValueError("invalid speed, nozzle length or angle limits")
    if prefer not in ("low", "high"):
        raise ValueError("prefer must be low or high")
    if x_f <= x_t + L:
        raise OutOfRange("fire is too close to the turret")

    def f(beta):
        return miss(beta, x_f, y_f, u, L, x_t, y_t, y_0)

    # Let q=tan(beta), X=x_f-x_t and Y=y_f-y_0-y_t. The height residual is
    # F(q)=X*q - g/(2*u^2)*(X*sqrt(1+q^2)-L)^2 - Y.
    # F''(q)=-g*X/u^2*(X-L/(1+q^2)^(3/2)) < 0 because X>L.
    # Thus there is one maximum and at most two roots. Split at that maximum:
    # unlike a fixed angle scan, this catches a tangent root and arbitrarily
    # close pairs of roots near maximum reach.
    distance = x_f-x_t

    def slope(q):
        return distance * (1 - (G/u**2) * q * (distance-L/math.hypot(1, q)))

    lo_q, hi_q = math.tan(math.radians(beta_min)), math.tan(math.radians(beta_max))
    if slope(lo_q) <= 0:
        peak = beta_min
    elif slope(hi_q) >= 0:
        peak = beta_max
    else:
        for _ in range(80):
            mid_q = (lo_q+hi_q)/2
            if slope(mid_q) > 0:
                lo_q = mid_q
            else:
                hi_q = mid_q
        peak = math.degrees(math.atan((lo_q+hi_q)/2))

    peak_miss = f(peak)
    if not math.isfinite(peak_miss):
        raise ValueError("nonfinite trajectory")
    height_tolerance = 1e-9  # metres; only for endpoint/tangent round-off
    if peak_miss < -height_tolerance:
        raise OutOfRange("no launch angle reaches the fire")
    if abs(peak_miss) <= height_tolerance:
        return peak

    roots = []
    for endpoint in (beta_min, beta_max):
        endpoint_miss = f(endpoint)
        if abs(endpoint_miss) <= height_tolerance:
            roots.append(endpoint)
        elif endpoint_miss < 0:
            roots.append(bisect(min(endpoint, peak), max(endpoint, peak), f))

    if not roots:
        raise OutOfRange("no launch angle reaches the fire")
    if prefer == "low":
        return min(roots)
    return max(roots)
