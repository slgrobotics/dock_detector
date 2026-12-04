import math

from geographiclib.geodesic import Geodesic
import pytest

from dock_detector.nav2_config_merger import merge_nav2
from dock_detector.resolve_gps_docks import geographic_poses, resolve_pose


def test_gps_pose_ignores_saved_xy_and_matches_map_rotation():
    catalogue = {'dock_detector': {'ros__parameters': {
        'coordinate_mode': 'gps',
        'docks': {'bay': {
            'x_map_frame_m': 999.0, 'y_map_frame_m': 999.0,
            'yaw_map_frame_deg': 0.0,
            'latitude': 33.2, 'longitude': -86.3,
            'yaw_true_north_deg': 90.0,
        }},
    }}}
    with pytest.raises(ValueError, match='Resolve GPS dock poses'):
        merge_nav2({}, catalogue)

    def project(latitude, longitude):
        point = Geodesic.WGS84.Inverse(33.2, -86.3, latitude, longitude)
        yaw = math.radians(90 - point['azi1'] + 30)
        return 4 + point['s12'] * math.cos(yaw), 7 + point['s12'] * math.sin(yaw)

    [(entry, fix)] = list(geographic_poses(catalogue))
    assert resolve_pose(project, *fix) == pytest.approx((4, 7, 30))
    with pytest.raises(RuntimeError, match='heading baseline'):
        resolve_pose(lambda *_: (0, 0), *fix)

    x, y, yaw = resolve_pose(project, *fix)
    entry.update(x_map_frame_m=x, y_map_frame_m=y, yaw_map_frame_deg=yaw)
    params = merge_nav2({}, catalogue, gps_resolved=True)['docking_server']['ros__parameters']
    assert params['bay']['id'] == 'bay'
    assert params['bay']['pose'] == pytest.approx([4, 7, math.pi / 6])
