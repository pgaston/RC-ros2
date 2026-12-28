"""The L2's range error, taken out.

This car's L2 reads too far. Against a tape on 2026-12-28 (cloud as the driver
gives it, with the L2's own factory calibration applied):

    true          L2             / 1.10
    0.406 m       0.45 m         0.41-0.42 m    floor to the mounting face
    1.067 m       1.206 m        1.10 m         painted wall
    3.035 m       3.292 m        2.99 m         painted wall

One divisor leaves up to 4 cm. It is interim: three distances, two kinds of
surface. Another L2 needs its own check, and 1.0 turns the correction off.

Distances are from the scan centre, not the cloud's origin on the mounting
face. Bags hold the driver's cloud, uncorrected: whatever reads one corrects it.
Pure numpy, no ROS.
"""
import numpy as np

RAW_CLOUD = '/unilidar/cloud'
CORRECTED_CLOUD = '/unilidar/cloud_corrected'

DIVISOR = 1.10
# In the cloud's frame: a_axis_dist, which the L2 sends with every packet.
SCAN_CENTRE = (0.0, 0.0, 0.0445)


def correct(points, divisor=DIVISOR):
    """points (N, 3) in the cloud's frame, each moved along its ray to its true distance."""
    if divisor <= 0:
        raise ValueError('the range divisor must be positive')
    centre = np.asarray(SCAN_CENTRE)
    return (np.asarray(points, dtype=np.float64) - centre) / divisor + centre


def correct_fields(data, dtype, divisor=DIVISOR):
    """A PointCloud2's data with x, y and z corrected and all else as it was."""
    cloud = np.frombuffer(bytearray(data), dtype=dtype)
    xyz = correct(np.stack([cloud['x'], cloud['y'], cloud['z']], axis=1), divisor)
    cloud['x'], cloud['y'], cloud['z'] = xyz.T
    return cloud.tobytes()
