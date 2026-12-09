#!/usr/bin/env python3

import struct
import numpy as np
import trimesh
import rclpy
import time
from threading import Lock

from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.clock import Clock, ClockType

from collections import deque
from pathlib import Path

from rclpy.node import Node
from rclpy.parameter import Parameter

from gazebo_msgs.msg import LinkStates
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float64

from scipy.spatial import cKDTree
from trimesh.proximity import ProximityQuery


LINKS = [
    'base_link', 'link1', 'link2',
    'link3', 'link4', 'link5', 'link6'
]

EPS = 0.12
MIN_SAMPLES = 10

SELF_DISTANCE = 0.02
SELF_RATIO = 0.90
SELF_RATIO_TOLERANCE = 0.0005
MIN_ROBOT_LINKS = 3

MAX_SYNC_SKEW_NS = 150_000_000

CLOUD_TIMEOUT_SEC = 2.5
WATCHDOG_PERIOD_SEC = 0.25


def decode_cloud(msg):

    offsets = {f.name: f.offset for f in msg.fields}
    endian = '>' if msg.is_bigendian else '<'

    points = []

    for r in range(msg.height):
        for c in range(msg.width):

            base = r * msg.row_step + c * msg.point_step

            p = [
                struct.unpack_from(
                    endian + 'f',
                    msg.data,
                    base + offsets[k]
                )[0]
                for k in ('x', 'y', 'z')
            ]

            if np.all(np.isfinite(p)):
                points.append(p)

    return np.asarray(points, dtype=np.float64).reshape(-1, 3)



def chunked_surface_distances(query, points, chunk_size=512):
    points = np.asarray(points)
    result = np.empty(len(points), dtype=np.float64)

    for start in range(0, len(points), chunk_size):
        end = min(start + chunk_size, len(points))

        _, distances, _ = query.on_surface(points[start:end])
        distances = np.asarray(distances, dtype=np.float64)

        if (
            len(distances) != end - start
            or not np.all(np.isfinite(distances))
        ):
            raise ValueError("Invalid chunked mesh distances")

        result[start:end] = distances

    return result


def cluster_points(points):

    if len(points) == 0:
        return np.empty(0, dtype=int)

    tree = cKDTree(points)

    labels = np.full(len(points), -1, dtype=int)
    visited = np.zeros(len(points), dtype=bool)

    cluster_id = 0

    for i in range(len(points)):

        if visited[i]:
            continue

        visited[i] = True

        neighbors = tree.query_ball_point(points[i], EPS)

        if len(neighbors) < MIN_SAMPLES:
            continue

        labels[i] = cluster_id

        seeds = deque(neighbors)
        queued = set(neighbors)

        while seeds:

            j = seeds.popleft()

            if not visited[j]:

                visited[j] = True

                neighbors_j = tree.query_ball_point(
                    points[j], EPS
                )

                if len(neighbors_j) >= MIN_SAMPLES:

                    for k in neighbors_j:

                        if k not in queued:
                            seeds.append(k)
                            queued.add(k)

            if labels[j] == -1:
                labels[j] = cluster_id

        cluster_id += 1

    return labels




class Stage5RobotSelfFilter(Node):

    def __init__(self):

        super().__init__(
            'stage5_robot_self_filter',
            parameter_overrides=[
                Parameter('use_sim_time', value=True)
            ]
        )

        self.history = deque(maxlen=300)
        self.history_lock = Lock()
        self.watchdog_lock = Lock()

        self.link_group = MutuallyExclusiveCallbackGroup()
        self.cloud_group = MutuallyExclusiveCallbackGroup()
        self.watchdog_group = MutuallyExclusiveCallbackGroup()

        self.meshes = {}
        self.queries = {}

        self.load_meshes()

        self.output_pub = self.create_publisher(
            PointCloud2,
            '/stage5/diagnostic/self_filtered_cloud',
            10
        )

        self.distance_pub = self.create_publisher(
            Float64,
            '/stage5/diagnostic/min_distance',
            10
        )

        self.create_subscription(
            LinkStates,
            '/gazebo/link_states',
            self.link_callback,
            50,
            callback_group=self.link_group
        )

        self.create_subscription(
            PointCloud2,
            '/stage5/input/human_cloud_world',
            self.cloud_callback,
            10,
            callback_group=self.cloud_group
        )

        self.frame_count = 0

        self.last_cloud_rx_wall = time.monotonic()
        self.cloud_watchdog_active = False

        self.watchdog_clock = Clock(
            clock_type=ClockType.STEADY_TIME
        )
        self.watchdog_timer = self.create_timer(
            WATCHDOG_PERIOD_SEC,
            self.cloud_watchdog_callback,
            callback_group=self.watchdog_group,
            clock=self.watchdog_clock
        )

        self.get_logger().info(
            'Stage 5 Robot Self Filter initialized.'
        )

    def load_meshes(self):

        mesh_dir = Path(
            'src/arm_package/meshes'
        )

        for name in LINKS:

            mesh = trimesh.load(
                str(mesh_dir / f'{name}.STL'),
                force='mesh',
                process=False
            )

            self.meshes[name] = mesh
            self.queries[name] = ProximityQuery(mesh)

            self.get_logger().info(
                f'Loaded {name}: {len(mesh.faces)} triangles'
            )

    def link_callback(self, msg):

        now = self.get_clock().now().nanoseconds

        if now > 0:
            with self.history_lock:
                self.history.append((now, msg))

    def publish_invalid_distance(self, reason):

        msg = Float64()
        msg.data = float('nan')
        self.distance_pub.publish(msg)

        self.get_logger().warning(
            f'Distance invalid: {reason}'
        )

    def cloud_watchdog_callback(self):

        with self.watchdog_lock:
            elapsed = (
                time.monotonic() - self.last_cloud_rx_wall
            )

            if elapsed <= CLOUD_TIMEOUT_SEC:
                return

            if self.cloud_watchdog_active:
                return

            self.cloud_watchdog_active = True

        self.publish_invalid_distance(
            f'Fused point cloud timeout: {elapsed:.2f}s'
        )


    def validate_robot_links(self, links):

        if len(links.pose) != len(links.name):
            return False, 'LinkStates name/pose mismatch'

        index = {
            name: i
            for i, name in enumerate(links.name)
        }

        missing = [
            'arm::' + name
            for name in LINKS
            if 'arm::' + name not in index
        ]

        if missing:
            return False, 'Missing links: ' + ', '.join(missing)

        for name in LINKS:

            pose = links.pose[index['arm::' + name]]

            position = np.array([
                pose.position.x,
                pose.position.y,
                pose.position.z
            ])

            quaternion = np.array([
                pose.orientation.w,
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z
            ])

            if not np.all(np.isfinite(position)):
                return False, f'Invalid position: {name}'

            if not np.all(np.isfinite(quaternion)):
                return False, f'Invalid quaternion: {name}'

            if np.linalg.norm(quaternion) < 1e-8:
                return False, f'Zero quaternion: {name}'

        return True, ''

    def robot_distances(self, points, links):

        best = np.full(len(points), np.inf)
        best_link = np.full(len(points), '', dtype=object)

        index = {
            name: i
            for i, name in enumerate(links.name)
        }

        for name in LINKS:

            key = 'arm::' + name

            if key not in index:
                continue

            pose = links.pose[index[key]]

            p = pose.position
            q = pose.orientation

            quaternion = np.array(
                [q.w, q.x, q.y, q.z],
                dtype=np.float64
            )
            quaternion /= np.linalg.norm(quaternion)

            T = trimesh.transformations.quaternion_matrix(
                quaternion
            )

            T[:3, 3] = [p.x, p.y, p.z]

            invT = np.linalg.inv(T)

            local = (
                points @ invT[:3, :3].T
                + invT[:3, 3]
            )

            bounds = self.meshes[name].bounds

            candidate = np.all(
                (local >= bounds[0] - 0.08) &
                (local <= bounds[1] + 0.08),
                axis=1
            )

            ids = np.flatnonzero(candidate)

            if len(ids) == 0:
                continue

            distances = chunked_surface_distances(
                self.queries[name], local[ids]
            )

            update = distances < best[ids]
            selected = ids[update]

            best[selected] = distances[update]
            best_link[selected] = name

        return best, best_link


    def global_min_distance(self, points, links):

        if len(points) == 0:
            return None, '', 0

        index = {
            name: i
            for i, name in enumerate(links.name)
        }

        missing = [
            'arm::' + name
            for name in LINKS
            if 'arm::' + name not in index
        ]

        if missing:
            self.get_logger().warning(
                'Global distance invalid. Missing links: '
                + ', '.join(missing)
            )
            return None, '', 0

        mesh_data = []

        seed_name = None
        seed_invT = None
        seed_point_idx = -1
        seed_lower_bound = np.inf

        # Calculate world-frame AABB lower bounds
        # for every retained point and every robot link.

        for name in LINKS:

            pose = links.pose[index['arm::' + name]]

            p = pose.position
            q = pose.orientation

            position = np.array(
                [p.x, p.y, p.z],
                dtype=np.float64
            )

            quaternion = np.array(
                [q.w, q.x, q.y, q.z],
                dtype=np.float64
            )

            q_norm = np.linalg.norm(quaternion)

            if (
                not np.all(np.isfinite(position))
                or not np.all(np.isfinite(quaternion))
                or q_norm < 1e-8
            ):
                return None, '', 0

            quaternion /= q_norm

            T = trimesh.transformations.quaternion_matrix(
                quaternion
            )

            T[:3, 3] = position

            if not np.all(np.isfinite(T)):
                return None, '', 0

            invT = np.linalg.inv(T)

            bounds = self.meshes[name].bounds

            corners = np.array([
                [x, y, z]
                for x in (bounds[0, 0], bounds[1, 0])
                for y in (bounds[0, 1], bounds[1, 1])
                for z in (bounds[0, 2], bounds[1, 2])
            ], dtype=np.float64)

            world_corners = (
                corners @ T[:3, :3].T
                + T[:3, 3]
            )

            world_min = np.min(
                world_corners,
                axis=0
            )

            world_max = np.max(
                world_corners,
                axis=0
            )

            delta = np.maximum(
                np.maximum(
                    world_min - points,
                    points - world_max
                ),
                0.0
            )

            lower = np.linalg.norm(
                delta,
                axis=1
            )

            if not np.all(np.isfinite(lower)):
                return None, '', 0

            mesh_data.append(
                (name, invT, lower)
            )

            point_idx = int(np.argmin(lower))
            lower_bound = float(lower[point_idx])

            if lower_bound < seed_lower_bound:

                seed_lower_bound = lower_bound
                seed_name = name
                seed_invT = invT
                seed_point_idx = point_idx

        if seed_name is None:
            return None, '', 0

        # Obtain one exact surface distance.
        # This provides an initial upper bound.

        seed_local = (
            points[seed_point_idx:seed_point_idx + 1]
            @ seed_invT[:3, :3].T
            + seed_invT[:3, 3]
        )

        try:
            _, seed_distances, _ = (
                self.queries[seed_name].on_surface(
                    seed_local
                )
            )

        except Exception as exc:

            self.get_logger().warning(
                f'Distance query failed: {exc}'
            )

            return None, '', 0

        if (
            len(seed_distances) != 1
            or not np.isfinite(seed_distances[0])
        ):
            return None, '', 0

        best_distance = float(seed_distances[0])

        if best_distance + 1e-6 < seed_lower_bound:
            return None, '', 0

        best_link = seed_name
        query_count = 1

        # Process links with smaller AABB lower bounds first.

        mesh_data.sort(
            key=lambda item: float(np.min(item[2]))
        )

        # Branch-and-bound:
        # A point whose AABB lower bound is greater than
        # the current exact minimum cannot improve the result.

        for name, invT, lower in mesh_data:

            ids = np.flatnonzero(
                lower < best_distance
            )

            if name == seed_name:
                ids = ids[ids != seed_point_idx]

            if len(ids) == 0:
                continue

            local = (
                points[ids] @ invT[:3, :3].T
                + invT[:3, 3]
            )

            try:
                distances = chunked_surface_distances(
                    self.queries[name], local
                )

            except Exception as exc:

                self.get_logger().warning(
                    f'Distance query failed for {name}: {exc}'
                )

                return None, '', 0

            if (
                len(distances) != len(ids)
                or not np.all(np.isfinite(distances))
            ):
                return None, '', 0

            query_count += len(ids)

            local_idx = int(np.argmin(distances))
            local_min = float(distances[local_idx])

            if local_min < best_distance:

                best_distance = local_min
                best_link = name

        return best_distance, best_link, query_count


    def cloud_callback(self, msg):

        if msg.header.frame_id != 'world':
            self.publish_invalid_distance('Cloud frame is not world')
            return

        stamp = (
            msg.header.stamp.sec * 10**9
            + msg.header.stamp.nanosec
        )

        if stamp <= 0:
            self.publish_invalid_distance('Invalid cloud timestamp')
            return

        with self.history_lock:
            history_snapshot = tuple(self.history)

        if not history_snapshot:
            self.publish_invalid_distance('No LinkStates history')
            return

        link_time, links = min(
            history_snapshot,
            key=lambda item: abs(item[0] - stamp)
        )

        skew = abs(link_time - stamp)

        if skew > MAX_SYNC_SKEW_NS:
            self.publish_invalid_distance(
                f'LinkStates skew {skew/1e6:.1f}ms'
            )
            return

        valid, reason = self.validate_robot_links(links)

        if not valid:
            self.publish_invalid_distance(reason)
            return

        points = decode_cloud(msg)

        if len(points) < MIN_SAMPLES:
            self.publish_invalid_distance(
                f'Insufficient points: {len(points)}'
            )
            return

        labels = cluster_points(points)

        try:
            distances, nearest_links = (
                self.robot_distances(points, links)
            )
        except Exception as exc:
            self.publish_invalid_distance(
                f'Self-filter query failed: {exc}'
            )
            return

        if (
            distances.shape != (len(points),)
            or nearest_links.shape != (len(points),)
            or np.any(np.isnan(distances))
        ):
            self.publish_invalid_distance(
                'Invalid self-filter distance array'
            )
            return

        removed = np.zeros(len(points), dtype=bool)

        reports = []

        for cid in np.unique(labels):

            if cid < 0:
                continue

            ids = np.flatnonzero(labels == cid)

            if len(ids) < MIN_SAMPLES:
                continue

            d = distances[ids]

            near = d <= SELF_DISTANCE

            near_count = int(np.count_nonzero(near))
            ratio = near_count / len(ids)

            finite_cluster = d[np.isfinite(d)]
            cluster_min = (
                float(np.min(finite_cluster))
                if len(finite_cluster)
                else float('nan')
            )

            matched_links = set(
                nearest_links[ids][near]
            )

            matched_links.discard('')

            should_remove = (
                ratio >= (
                    SELF_RATIO - SELF_RATIO_TOLERANCE
                )
                and len(matched_links) >= MIN_ROBOT_LINKS
            )

            if should_remove:

                removed[ids] = True

            reports.append(
                (
                    len(ids),
                    near_count,
                    ratio,
                    len(matched_links),
                    should_remove,
                    cluster_min
                )
            )

        kept = points[~removed]

        output = point_cloud2.create_cloud_xyz32(
            msg.header,
            kept.tolist()
        )

        self.output_pub.publish(output)

        self.frame_count += 1

        nearest_kept, nearest_link, distance_queries = (
            self.global_min_distance(kept, links)
        )

        distance_msg = Float64()

        # NaN explicitly means invalid, never a safe distance.
        distance_msg.data = (
            float(nearest_kept)
            if nearest_kept is not None
            else float('nan')
        )

        # Update watchdog state before publishing valid distance.
        if (
            nearest_kept is not None
            and np.isfinite(nearest_kept)
        ):
            with self.watchdog_lock:
                self.last_cloud_rx_wall = time.monotonic()
                recovered = self.cloud_watchdog_active
                self.cloud_watchdog_active = False

            if recovered:
                self.get_logger().info(
                    'Fused point cloud stream recovered.'
                )

        self.distance_pub.publish(distance_msg)

        nearest_text = (
            f'{nearest_kept:.4f}m'
            if nearest_kept is not None
            else 'INVALID'
        )

        nearest_link_text = (
            nearest_link
            if nearest_kept is not None
            else 'N/A'
        )

        self.get_logger().info(
            f'Frame={self.frame_count} | '
            f'Input={len(points)} | '
            f'Removed={np.count_nonzero(removed)} | '
            f'Output={len(kept)} | '
            f'Retained-cloud-min-distance={nearest_text} | '
            f'Nearest-robot-link={nearest_link_text} | '
            f'Distance-queries={distance_queries} | '
            f'Skew={skew/1e6:.1f}ms'
        )

        for (
            n, near_count, ratio,
            links_count, decision, cluster_min
        ) in reports:

            self.get_logger().info(
                f'Cluster N={n} | '
                f'Near20mm={near_count}/{n} '
                f'({ratio*100:.3f}%) | '
                f'ClusterMin={cluster_min:.4f}m | '
                f'RobotLinks={links_count} | '
                f'Removed={decision}'
            )


def main():

    rclpy.init()

    node = Stage5RobotSelfFilter()

    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)

    try:
        executor.spin()

    except KeyboardInterrupt:
        pass

    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
