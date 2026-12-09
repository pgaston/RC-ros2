"""Vehicle geometry: the measured dimensions in the URDF xacro properties.

The xacro file is the single source. This reads its top-level
<xacro:property name=... value=...> elements and evaluates the ${...}
expressions among them, so tests can assert every derived value (Steering
controller wheelbase and radii, costmap footprint, turning radius floor,
Arrival tolerance, obstacle band lower edge, the L2 mount, Traversability
limits) against the one place the numbers are typed. No xacro dependency: properties here are plain numbers
and arithmetic over other properties.
"""
import math
import pathlib
import re
import xml.etree.ElementTree as ET
from typing import Dict, List, Tuple

XACRO_NS = 'http://www.ros.org/wiki/xacro'


def _package_root() -> pathlib.Path:
    """The source tree when run from it, else the installed share directory."""
    source = pathlib.Path(__file__).resolve().parents[1]
    if (source / 'description' / 'description.urdf.xacro').exists():
        return source
    from ament_index_python.packages import get_package_share_directory
    return pathlib.Path(get_package_share_directory('rc_hardware_control'))


DEFAULT_XACRO = _package_root() / 'description' / 'description.urdf.xacro'

# nvblox obstacle band, in nvblox's global frame (odom; z is zero where visual
# SLAM started, which is the floor on level ground). nvblox floors each edge to
# a voxel row, takes rows inclusively, and marks a voxel as an obstacle when its
# TSDF distance is within one voxel of a surface. The row touching the floor
# therefore always registers the floor, so the lower edge must fall in row one
# or higher; the row's centre minus one voxel is the lowest object top that
# registers. The upper edge is the spec's 50 cm: above that the camera looks
# over it and the car drives under it.
NVBLOX_VOXEL_SIZE = 0.05
OBSTACLE_BAND_LOWER_EDGE = 0.06
OBSTACLE_BAND_UPPER_EDGE = 0.50

# Traversability (v3, #57): a step the car can climb is at most this fraction of
# the wheel radius. PLACEHOLDER until measured against a step; a wheel can in
# principle mount about its radius, a 2WD car on its own traction much less.
STEP_CLIMB_FRACTION = 0.5

_EXPR = re.compile(r'^\$\{(.*)\}$')
# One element of a URDF xyz/rpy attribute: a ${...} expression, which may hold
# spaces, or a plain token.
_VECTOR_ELEMENT = re.compile(r'\$\{[^}]*\}|\S+')
_SAFE_NAMES = {name: getattr(math, name) for name in ('sqrt', 'atan', 'tan', 'sin', 'cos', 'pi')}


def load_properties(xacro_path: pathlib.Path = DEFAULT_XACRO) -> Dict[str, float]:
    """Every top-level xacro property as a float, expressions evaluated in file order."""
    root = ET.parse(xacro_path).getroot()
    values: Dict[str, float] = {}
    for prop in root.findall(f'{{{XACRO_NS}}}property'):
        name, raw = prop.get('name'), prop.get('value')
        match = _EXPR.match(raw.strip())
        expr = match.group(1) if match else raw
        values[name] = float(eval(expr, {'__builtins__': {}}, {**_SAFE_NAMES, **values}))
    return values


def _evaluate(token: str, props: Dict[str, float]) -> float:
    match = _EXPR.match(token)
    expr = match.group(1) if match else token
    return float(eval(expr, {'__builtins__': {}}, {**_SAFE_NAMES, **props}))


def joint_origin(name: str, props: Dict[str, float],
                 xacro_path: pathlib.Path = DEFAULT_XACRO) -> Tuple[Tuple[float, ...], Tuple[float, ...], str]:
    """(xyz, rpy, parent link) of a joint in the xacro, expressions evaluated."""
    root = ET.parse(xacro_path).getroot()
    for joint in root.findall('joint'):
        if joint.get('name') == name:
            origin = joint.find('origin')
            xyz, rpy = (tuple(_evaluate(t, props) for t in _VECTOR_ELEMENT.findall(origin.get(key, '0 0 0')))
                        for key in ('xyz', 'rpy'))
            return xyz, rpy, joint.find('parent').get('link')
    raise KeyError(f'no joint {name} in {xacro_path}')


def l2_mount(props: Dict[str, float]) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    """(xyz, rpy) of the L2 body frame (unilidar_imu) in base_link, which sits
    at axle height: the measured height above the ground less the wheel radius."""
    return ((props['l2_forward'], 0.0, props['l2_height'] - props['wheel_radius']),
            (0.0, props['l2_pitch'], 0.0))


def max_step_height(props: Dict[str, float]) -> float:
    """Tallest step the car can drive up: what the wheels can climb, and never
    more than the ground clearance, above which the chassis hits it first."""
    return min(props['ground_clearance'], STEP_CLIMB_FRACTION * props['wheel_radius'])


def max_slope(props: Dict[str, float]) -> float:
    """Steepest slope the car climbs, rad: the measured xacro property."""
    return props['max_slope']


def footprint(props: Dict[str, float], padding_m: float = 0.02) -> List[Tuple[float, float]]:
    """Nav2 footprint polygon in base_footprint: the chassis box plus padding
    all round. The box is centred on base_footprint, so the polygon is too."""
    half_length = props['chassis_length'] / 2 + padding_m
    half_width = props['chassis_width'] / 2 + padding_m
    return [
        (half_length, half_width),
        (half_length, -half_width),
        (-half_length, -half_width),
        (-half_length, half_width),
    ]


def minimum_turning_radius_floor(props: Dict[str, float]) -> float:
    """Physical minimum turning radius of base_footprint, which sits midway
    between the axles: the rear axle midpoint turns at wheelbase / tan(lock)."""
    rear_axle_radius = props['wheelbase'] / math.tan(props['steer_max_angle'])
    return math.hypot(rear_axle_radius, props['wheelbase'] / 2)


def arrival_tolerance(props: Dict[str, float]) -> float:
    """Arrival is being within about one car length of the Goal."""
    return props['chassis_length']


def obstacle_band_first_row(lower_edge: float = OBSTACLE_BAND_LOWER_EDGE,
                            voxel: float = NVBLOX_VOXEL_SIZE) -> int:
    """Index of the lowest voxel row nvblox includes; row 0 touches the floor."""
    return math.floor(lower_edge / voxel)


def obstacle_detection_threshold(lower_edge: float = OBSTACLE_BAND_LOWER_EDGE,
                                 voxel: float = NVBLOX_VOXEL_SIZE) -> float:
    """Lowest object top, in metres above the floor, that registers as an obstacle."""
    row_centre = (obstacle_band_first_row(lower_edge, voxel) + 0.5) * voxel
    return row_centre - voxel
