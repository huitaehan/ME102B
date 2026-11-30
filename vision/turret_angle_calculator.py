"""Calculate nozzle elevation from camera range and explicit mounting measurements.

Run from the repository root:
  python vision/turret_angle_calculator.py --distance-m 1 --bearing-deg 0

Review turret_angle_config.json before use: its current numbers are a provisional
example, not measured rover calibration. Null entries mean unknown measurements,
not zero offsets. Distances/heights are metres; speed is m/s; angles are degrees.
The default result is horizontal if it crosses the configured target height band,
otherwise the lower trajectory above/below horizontal. If that
trajectory is outside mechanical limits, reject it rather than silently choosing
the high lob. This module
does not send serial commands or move actuators. It reuses the reviewed projectile
math core; importing this file does not import camera or inference libraries.

Coordinates: ground-level forward/left axes, up positive. Camera-to-pivot offsets
are measured from the camera origin used by the depth pipeline, in these axes.
An exit offset is angle-dependent: specify the pivot location AND pivot-to-exit
length, rather than treating camera-to-nozzle separation as a fixed distance.
"""

import argparse
from dataclasses import asdict, dataclass, fields
from functools import lru_cache
import importlib.util
import json
import math
from pathlib import Path


class CalibrationRequired(ValueError):
    """A mounting or operating measurement has not been supplied yet."""


class TargetUnreachable(ValueError):
    """No forward trajectory satisfies the supplied geometry/angle limits."""


@dataclass(frozen=True)
class TurretCalibration:
    target_height_m: float | None = None
    camera_height_m: float | None = None
    camera_to_pivot_forward_m: float | None = None
    camera_to_pivot_left_m: float | None = None
    camera_to_pivot_up_m: float | None = None
    pivot_to_nozzle_exit_m: float | None = None
    jet_speed_m_s: float | None = None
    min_elevation_deg: float | None = None
    max_elevation_deg: float | None = None
    target_height_tolerance_m: float = 0.01  # provisional +/-1cm at the target
    sweep_half_span_deg: float = 5.0  # provisional coverage around calculated aim
    sweep_pitch_rate_deg_s: float = 5.0

    def checked_values(self):
        values = asdict(self)
        missing = [name for name, value in values.items() if value is None]
        if missing:
            raise CalibrationRequired('Measurements still needed: ' + ', '.join(missing))
        for name, value in values.items():
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f'{name} must be a finite number')
        if values['target_height_m'] < 0 or values['camera_height_m'] < 0:
            raise ValueError('Target and camera heights must be above the same ground datum')
        if values['camera_height_m'] + values['camera_to_pivot_up_m'] < 0:
            raise ValueError('Calculated pivot height is below ground')
        if values['pivot_to_nozzle_exit_m'] < 0 or values['jet_speed_m_s'] <= 0:
            raise ValueError('Nozzle length must be nonnegative and measured jet speed positive')
        if values['target_height_tolerance_m'] < 0:
            raise ValueError('Target height tolerance must be nonnegative')
        if not 0 < values['sweep_half_span_deg'] <= 10:
            raise ValueError('Sweep half span must be positive and at most 10 degrees')
        if not 1 <= values['sweep_pitch_rate_deg_s'] <= 10:
            raise ValueError('Sweep pitch rate must be between 1 and 10 degrees/second')
        if not -90 < values['min_elevation_deg'] < values['max_elevation_deg'] < 90:
            raise ValueError('Elevation limits must increase and lie strictly between -90 and 90 degrees')
        return values


@dataclass(frozen=True)
class AimSolution:
    elevation_deg: float
    base_yaw_error_deg: float  # positive left; base must align before shooting
    horizontal_distance_from_pivot_m: float
    pivot_height_m: float
    flight_time_s: float


@lru_cache(maxsize=1)
def _projectile_core():
    path = Path(__file__).resolve().parents[1] / 'Calcs and Shooting' / 'Projectile Motion Calculation.py'
    spec = importlib.util.spec_from_file_location('_turret_projectile_core', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _target_in_pivot_frame(horizontal_distance_m, target_bearing_deg, c):
    for name, value in (('horizontal distance', horizontal_distance_m), ('bearing', target_bearing_deg)):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f'{name} must be a finite number')
    if horizontal_distance_m <= 0 or not -180 <= target_bearing_deg <= 180:
        raise ValueError('Range must be positive and bearing between -180 and 180 degrees')
    bearing = math.radians(target_bearing_deg)
    return (horizontal_distance_m*math.cos(bearing)-c['camera_to_pivot_forward_m'],
            horizontal_distance_m*math.sin(bearing)-c['camera_to_pivot_left_m'])


def base_yaw_error_deg(horizontal_distance_m, target_bearing_deg, calibration):
    """Mount-offset-corrected relative base turn; no trajectory solution required."""
    forward, left = _target_in_pivot_frame(
        horizontal_distance_m, target_bearing_deg, calibration.checked_values())
    return math.degrees(math.atan2(left, forward))


def calculate_aim(horizontal_distance_m, target_bearing_deg, calibration, *, arc='low'):
    """Return a candidate aim; recalculate from fresh range after base alignment.

    Range must be horizontal distance, not raw depth Z or slant range. Bearing is
    relative to chassis forward, positive left (matching BaseGuidance). Target
    height is currently a measured constant in calibration. The rigid camera and
    pivot can be laterally offset: base_yaw_error_deg accounts for that offset at
    this pose. This is guidance, not an executed or verified physical turn.

    Assumes a level chassis, known camera pitch/yaw correction upstream, and a
    straight nozzle whose exit direction is collinear with its pivot-to-exit vector.
    The model includes gravity, not air drag, water breakup or pressure transients.
    """
    if arc not in ('low', 'high'):
        raise ValueError('arc must be low or high')
    c = calibration.checked_values()
    forward, left = _target_in_pivot_frame(horizontal_distance_m, target_bearing_deg, c)
    pivot_range = math.hypot(forward, left)
    pivot_height = c['camera_height_m'] + c['camera_to_pivot_up_m']
    core = _projectile_core()
    lower, upper = c['min_elevation_deg'], c['max_elevation_deg']
    # Horizontal first only if the water actually crosses the target's height
    # band. Merely reaching its horizontal distance can still overshoot vertically.
    horizontal_miss = None
    if pivot_range > c['pivot_to_nozzle_exit_m']:
        horizontal_miss = core.miss(0, pivot_range, c['target_height_m'],
                                    c['jet_speed_m_s'], c['pivot_to_nozzle_exit_m'],
                                    0, 0, pivot_height)
    try:
        if (arc == 'low' and lower <= 0 <= upper and horizontal_miss is not None and
                abs(horizontal_miss) <= c['target_height_tolerance_m']):
            angle = 0.0
        else:
            angle = core.launch_angle(
                pivot_range, c['target_height_m'], c['jet_speed_m_s'],
                c['pivot_to_nozzle_exit_m'], 0, 0, pivot_height, prefer=arc,
                beta_min=-89.999999, beta_max=89.999999)
    except core.OutOfRange as exc:
        raise TargetUnreachable(str(exc)) from exc
    # Select the physical branch first, then apply the mechanical envelope.
    # Searching only inside the envelope can silently substitute a high lob
    # when the direct trajectory lies below the minimum elevation.
    tolerance = 1e-6
    if angle < lower-tolerance or angle > upper+tolerance:
        raise TargetUnreachable(
            f'{arc} trajectory requires {angle:.2f} degrees; '
            f'turret limits are {lower:.2f} to {upper:.2f} degrees')
    angle = min(upper, max(lower, angle))
    rad = math.radians(angle)
    flight_time = (pivot_range-c['pivot_to_nozzle_exit_m']*math.cos(rad)) / (
        c['jet_speed_m_s']*math.cos(rad))
    return AimSolution(angle, math.degrees(math.atan2(left, forward)),
                       pivot_range, pivot_height, flight_time)


def load_calibration(path):
    data = json.loads(Path(path).read_text(encoding='utf-8-sig'))
    if not isinstance(data, dict):
        raise ValueError('Calibration must be a JSON object')
    unknown = set(data) - {field.name for field in fields(TurretCalibration)}
    if unknown:
        raise ValueError('Unknown calibration fields: ' + ', '.join(sorted(unknown)))
    return TurretCalibration(**data)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--config', type=Path, default=Path(__file__).with_name('turret_angle_config.json'))
    parser.add_argument('--distance-m', required=True, type=float, help='Camera-to-target horizontal range in metres')
    parser.add_argument('--bearing-deg', required=True, type=float, help='Target bearing from chassis forward; left positive')
    parser.add_argument('--arc', choices=('low', 'high'), default='low')
    args = parser.parse_args()
    try:
        result = calculate_aim(args.distance_m, args.bearing_deg, load_calibration(args.config), arc=args.arc)
    except (OSError, ValueError, ArithmeticError) as exc:
        parser.exit(2, f'No aim calculated: {exc}\n')
    print(json.dumps(asdict(result), indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
