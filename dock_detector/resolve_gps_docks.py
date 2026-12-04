"""Resolve a GPS dock catalogue once the run's GPS-to-map transform is ready."""
import argparse
import math
from pathlib import Path
import time

from geographiclib.geodesic import Geodesic
import rclpy
from robot_localization.srv import FromLL
import yaml

from .catalogue import named_dock_ids


def geographic_poses(catalogue):
    params = catalogue['dock_detector']['ros__parameters']
    if params.get('expected_frame', 'map') != 'map':
        raise ValueError('GPS docking requires the map frame')
    for dock_id in named_dock_ids(params):
        entry = params['docks'][dock_id]
        fix = tuple(float(entry[key])
                    for key in ('latitude', 'longitude', 'yaw_true_north_deg'))
        lat, lon, bearing = fix
        if not (math.isfinite(bearing) and -90 <= lat <= 90 and -180 <= lon <= 180):
            raise ValueError(f'{dock_id}: invalid geographic dock pose')
        yield entry, fix


def resolve_pose(project, latitude, longitude, bearing):
    endpoint = Geodesic.WGS84.Direct(latitude, longitude, bearing, 10.0)
    x, y = project(latitude, longitude)
    end_x, end_y = project(endpoint['lat2'], endpoint['lon2'])
    distance = math.hypot(end_x - x, end_y - y)
    if not 9.5 <= distance <= 10.5:
        raise RuntimeError('/fromLL did not return a valid heading baseline')
    return x, y, math.degrees(math.atan2(end_y - y, end_x - x))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('catalogue', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--namespace', default='/')
    args = parser.parse_args()
    catalogue = yaml.safe_load(args.catalogue.read_text())
    poses = list(geographic_poses(catalogue))

    rclpy.init()
    node = rclpy.create_node('resolve_gps_docks', namespace=args.namespace)
    client = node.create_client(FromLL, 'fromLL')

    def project(lat, lon):
        request = FromLL.Request()
        request.ll_point.latitude = lat
        request.ll_point.longitude = lon
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
        if not future.done():
            client.remove_pending_request(future)
            raise RuntimeError('/fromLL request timed out')
        point = future.result().map_point
        return point.x, point.y

    try:
        while rclpy.ok():
            try:
                if not client.wait_for_service(timeout_sec=2.0):
                    raise RuntimeError('/fromLL service unavailable')
                resolved = [resolve_pose(project, *fix) for _, fix in poses]
            except RuntimeError as error:
                node.get_logger().warning(f'Waiting for GPS dock poses: {error}', throttle_duration_sec=5.0)
                time.sleep(1.0)
                continue
            for (entry, _), (x, y, yaw) in zip(poses, resolved):
                entry.update(x_map_frame_m=x, y_map_frame_m=y, yaw_map_frame_deg=yaw)
            args.output.write_text(yaml.safe_dump(catalogue, sort_keys=False))
            node.get_logger().info(f'Resolved {len(resolved)} GPS dock poses in map')
            return
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
