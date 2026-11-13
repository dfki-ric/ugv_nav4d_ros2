#!/usr/bin/env python3
"""Import partner/mission goals into the ugv_nav4d waypoint queue.

Goals given in another frame (a mission or partner map frame) are
transformed into the planner frame, validated against the planner's
traversability map and operational zones, and then

  * pushed into the waypoint queue (/ugv_nav4d_ros2/add_waypoint, optionally
    clearing it first via /ugv_nav4d_ros2/clear_waypoints), and/or
  * written as a UGV_NAV4D_MISSION_V2 file (loadable with
    /ugv_nav4d_ros2/load_mission or the panel's "Load mission").

Inputs (server mode, the default):
  /mission_goal_import/goals        geometry_msgs/PoseArray; header.frame_id
                                    is the source frame (empty: source_frame
                                    parameter). Orientation all-zero = no yaw.
  /mission_goal_import/import_file  ugv_nav4d_ros2/srv/MissionFile; filename
                                    of a CSV or YAML goal file.
Output:
  /mission_goal_import/results      std_msgs/String (latched), JSON report
                                    with accepted/rejected goals and reasons.

One-shot mode: --file PATH imports a file and exits (see --help).

Goal files
  CSV : one goal per line: x, y[, z][, yaw][, label]  ('#' comments). An
        optional header row names the columns (x, y, z, yaw, yaw_deg, label)
        so they may be in any order or left empty.
  YAML: a list of goals, or a mapping {frame_id: <frame>, goals: [...]};
        each goal is a mapping {x, y, z?, yaw?, yaw_deg?, label?} or a list
        [x, y, z?, yaw?, label?].
  z is the GROUND height in the source frame; without z the ground height is
  taken from the traversability map. Without a yaw the goal faces the next
  goal (default_yaw_mode 'next') or 0 ('zero').

Validation per goal: finite numbers, transform available, inside the
traversability map (a mapped cell within map_tolerance), outside active
KEEP_OUT zones (level band as in the planner). A goal not on a drivable
(TRAVERSABLE / PARTIALLY_TRAVERSABLE) patch is accepted with a warning (the
planner's goal_snap_radius moves it) unless require_drivable is set.
"""

import argparse
import csv
import io
import json
import math
import os
import sys
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rclpy.utilities import remove_ros_args

from geometry_msgs.msg import PoseArray, PoseStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from ugv_nav4d_ros2.msg import OperationalZoneArray, TravMap
from ugv_nav4d_ros2.srv import MissionFile

PLANNER = '/ugv_nav4d_ros2'
DRIVABLE_TYPES = (1, 8)       # TravGenNode NodeType TRAVERSABLE, PARTIALLY_TRAVERSABLE
KEEP_OUT = 0                  # ForbiddenZone.KEEP_OUT
ZONE_TRAVERSABLE = 6          # ForbiddenZone.TRAVERSABLE (has a fill line)
ZONE_LEVEL_BAND = 2.0         # [m] zone level band, as documented in ForbiddenZone.msg


# ---------------------------------------------------------------------------
# small math helpers (no numpy / tf_transformations dependency)
def quat_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def quat_rotate(q, v):
    qv = (v[0], v[1], v[2], 0.0)
    qc = (-q[0], -q[1], -q[2], q[3])
    r = quat_multiply(quat_multiply(q, qv), qc)
    return r[0], r[1], r[2]


def yaw_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def quat_yaw(q):
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def datum_transform(x, y, z, yaw):
    """Static transform (t, q) of p_target = R(q) * p_source + t for a datum
    (origin and heading of the target frame in the source frame):
    p_target = Rz(-yaw) * (p_source - (x, y, z))."""
    c, s = math.cos(yaw), math.sin(yaw)
    return (-(c * x + s * y), -(-s * x + c * y), -z), yaw_quat(-yaw)


def finite(*values):
    return all(v is not None and math.isfinite(v) for v in values)


def point_in_polygon(x, y, vertices):
    inside = False
    n = len(vertices)
    j = n - 1
    for i in range(n):
        xi, yi = vertices[i].x, vertices[i].y
        xj, yj = vertices[j].x, vertices[j].y
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            inside = not inside
        j = i
    return inside


def cpp_quoted(text):
    """std::quoted() equivalent (the planner reads labels with it)."""
    return '"' + text.replace('\\', '\\\\').replace('"', '\\"') + '"'


# ---------------------------------------------------------------------------
# goal file parsing
class GoalSpec:
    def __init__(self, x, y, z=None, yaw=None, label='', source=''):
        self.x, self.y, self.z, self.yaw = x, y, z, yaw
        self.label = label or ''
        self.source = source


def _num(value):
    if value is None:
        return None
    if isinstance(value, (int, float)):
        return float(value)
    text = str(value).strip()
    if text == '':
        return None
    return float(text)  # raises ValueError for garbage (reported per goal)


def _is_number(text):
    try:
        float(text)
        return True
    except (TypeError, ValueError):
        return False


def parse_csv(text, yaw_in_degrees):
    goals, errors = [], []
    rows = [r for r in csv.reader(io.StringIO(text))]
    header = None
    for line_no, row in enumerate(rows, 1):
        cells = [c.strip() for c in row]
        if not cells or all(c == '' for c in cells) or cells[0].startswith('#'):
            continue
        if header is None and not _is_number(cells[0]) and cells[0] != '':
            header = [c.lower() for c in cells]
            continue
        try:
            if header:
                rec = dict(zip(header, cells))
                yaw = _num(rec.get('yaw'))
                if yaw is not None and yaw_in_degrees:
                    yaw = math.radians(yaw)
                if rec.get('yaw_deg', '') != '':
                    yaw = math.radians(_num(rec['yaw_deg']))
                goals.append(GoalSpec(_num(rec.get('x')), _num(rec.get('y')),
                                      _num(rec.get('z')), yaw, rec.get('label', ''),
                                      f'line {line_no}'))
            else:
                label = ''
                if len(cells) >= 3 and not _is_number(cells[-1]) and cells[-1] != '':
                    label = cells[-1]
                    cells = cells[:-1]
                if len(cells) < 2 or len(cells) > 4:
                    raise ValueError('expected x, y[, z][, yaw][, label]')
                x, y = _num(cells[0]), _num(cells[1])
                z = _num(cells[2]) if len(cells) >= 3 else None
                yaw = _num(cells[3]) if len(cells) >= 4 else None
                if yaw is not None and yaw_in_degrees:
                    yaw = math.radians(yaw)
                goals.append(GoalSpec(x, y, z, yaw, label, f'line {line_no}'))
        except (TypeError, ValueError) as error:
            errors.append({'source': f'line {line_no}', 'reason': f'unparsable: {error}'})
    return goals, errors, None


def parse_yaml(text, yaw_in_degrees):
    import yaml
    data = yaml.safe_load(text)
    frame = None
    if isinstance(data, dict):
        frame = data.get('frame_id') or data.get('frame')
        data = data.get('goals', data.get('waypoints', []))
    if not isinstance(data, list):
        raise ValueError('YAML goal file must be a list or {frame_id, goals: [...]}')
    goals, errors = [], []
    for i, item in enumerate(data, 1):
        try:
            if isinstance(item, dict):
                yaw = _num(item.get('yaw'))
                if yaw is not None and yaw_in_degrees:
                    yaw = math.radians(yaw)
                if item.get('yaw_deg') is not None:
                    yaw = math.radians(_num(item['yaw_deg']))
                goals.append(GoalSpec(_num(item.get('x')), _num(item.get('y')),
                                      _num(item.get('z')), yaw,
                                      str(item.get('label', item.get('name', '')) or ''),
                                      f'goal {i}'))
            elif isinstance(item, (list, tuple)):
                cells = list(item)
                label = ''
                if cells and isinstance(cells[-1], str) and not _is_number(cells[-1]):
                    label = cells.pop()
                if len(cells) < 2 or len(cells) > 4:
                    raise ValueError('expected [x, y, z?, yaw?, label?]')
                yaw = _num(cells[3]) if len(cells) >= 4 else None
                if yaw is not None and yaw_in_degrees:
                    yaw = math.radians(yaw)
                goals.append(GoalSpec(_num(cells[0]), _num(cells[1]),
                                      _num(cells[2]) if len(cells) >= 3 else None,
                                      yaw, label, f'goal {i}'))
            else:
                raise ValueError(f'unsupported entry {item!r}')
        except (TypeError, ValueError) as error:
            errors.append({'source': f'goal {i}', 'reason': f'unparsable: {error}'})
    return goals, errors, frame


def parse_goal_file(path, yaw_in_degrees):
    """Returns (goals, parse_errors, frame_from_file)."""
    with open(path, 'r', encoding='utf-8') as handle:
        text = handle.read()
    ext = os.path.splitext(path)[1].lower()
    if ext in ('.yaml', '.yml'):
        return parse_yaml(text, yaw_in_degrees)
    if ext in ('.csv', '.txt'):
        return parse_csv(text, yaw_in_degrees)
    # unknown extension: YAML if it parses as a structure, else CSV
    try:
        return parse_yaml(text, yaw_in_degrees)
    except Exception:  # noqa: BLE001 -- fall back to CSV on any YAML problem
        return parse_csv(text, yaw_in_degrees)


# ---------------------------------------------------------------------------
class TravIndex:
    """Cell lookup for the published traversability map (XY cells -> patches)."""

    def __init__(self, msg):
        self.frame = msg.header.frame_id or msg.frame_id
        self.resolution = float(msg.resolution) if msg.resolution > 0 else 0.5
        self.cells = {}
        self.origin = None
        self.min_x = self.min_y = math.inf
        self.max_x = self.max_y = -math.inf
        for patch in msg.patches:
            p = patch.position
            if self.origin is None:
                self.origin = (p.x, p.y)
            key = self.key(p.x, p.y)
            self.cells.setdefault(key, []).append((p.z, int(patch.type)))
            self.min_x, self.max_x = min(self.min_x, p.x), max(self.max_x, p.x)
            self.min_y, self.max_y = min(self.min_y, p.y), max(self.max_y, p.y)

    def key(self, x, y):
        return (round((x - self.origin[0]) / self.resolution),
                round((y - self.origin[1]) / self.resolution))

    def patches_near(self, x, y, tolerance):
        """Patches of the goal cell, else of the nearest cell within tolerance."""
        if self.origin is None:
            return []
        kx, ky = self.key(x, y)
        if (kx, ky) in self.cells:
            return self.cells[(kx, ky)]
        reach = int(math.ceil(tolerance / self.resolution))
        best, best_d = [], math.inf
        for dx in range(-reach, reach + 1):
            for dy in range(-reach, reach + 1):
                cell = self.cells.get((kx + dx, ky + dy))
                if cell is None:
                    continue
                d = math.hypot(dx, dy) * self.resolution
                if d <= tolerance and d < best_d:
                    best, best_d = cell, d
        return best


class MissionGoalImport(Node):
    def __init__(self):
        super().__init__('mission_goal_import')
        p = self.declare_parameter
        # Frames / transform
        p('source_frame', 'mission')          # frame of goals without a frame_id
        p('target_frame', '')                 # '' = planner world_frame parameter (fallback 'map')
        p('transform_mode', 'tf')             # tf | static | tf_then_static
        p('static_offset', [0.0, 0.0, 0.0])   # p_target = R(static_yaw) * p_source + offset
        p('static_yaw', 0.0)                  # [rad]
        # Datum of the target frame in the source frame (site file key
        # partner_frame_datum): [x, y, z, yaw], p_target = Rz(-yaw) * (p_source - (x, y, z)).
        # Non-zero: replaces static_offset / static_yaw for the static transform.
        p('datum', [0.0, 0.0, 0.0, 0.0])
        p('tf_timeout', 2.0)                  # [s]
        # Goal semantics
        p('yaw_in_degrees', False)
        p('default_yaw_mode', 'next')         # next | zero
        p('dist_to_ground', -1.0)             # pose z = ground z + this; < 0: planner distToGround
        p('pose_array_use_z', False)          # PoseArray z = ground z (False: z from the map)
        # Validation
        p('require_map', True)                # reject everything while no trav map is known
        p('map_wait_timeout', 5.0)            # [s] wait for the latched trav map per import
        p('map_tolerance', 0.5)               # [m] nearest mapped cell allowed around the goal
        p('level_tolerance', 1.0)             # [m] |given z - patch z| for the same level
        p('require_drivable', False)          # reject goals not on a drivable patch
        p('check_keep_out', True)
        # Output
        p('push_to_queue', True)
        p('clear_queue_first', False)
        p('push_confirm_timeout', 30.0)       # [s] per waypoint (auto plan may replan)
        p('mission_file_out', '')             # '' = no mission file
        p('mission_include_zones', True)      # keep the planner's current zones in the file

        self.cb = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.trav_index = None
        self.trav_lock = threading.Lock()
        self.trav_event = threading.Event()
        self.zones = []
        self.queue_count = None
        self.queue_poses = []
        self.queue_event = threading.Event()
        self.import_lock = threading.Lock()
        self.planner_params = None

        self.create_subscription(TravMap, PLANNER + '/trav_map', self.trav_map_cb, latched,
                                 callback_group=self.cb)
        self.create_subscription(OperationalZoneArray, PLANNER + '/operational_zones',
                                 self.zones_cb, latched, callback_group=self.cb)
        self.create_subscription(PoseArray, PLANNER + '/waypoint_poses', self.queue_cb, latched,
                                 callback_group=self.cb)
        self.create_subscription(PoseArray, '~/goals', self.pose_array_cb, 10,
                                 callback_group=self.cb)
        self.create_service(MissionFile, '~/import_file', self.import_file_cb,
                            callback_group=self.cb)
        self.result_pub = self.create_publisher(String, '~/results', latched)
        self.add_wp_pub = self.create_publisher(PoseStamped, PLANNER + '/add_waypoint', 10)
        self.clear_client = self.create_client(Trigger, PLANNER + '/clear_waypoints',
                                               callback_group=self.cb)
        self.param_client = AsyncParameterClient(self, PLANNER.lstrip('/'))

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    # -- inputs -------------------------------------------------------------
    def trav_map_cb(self, msg):
        index = TravIndex(msg)
        with self.trav_lock:
            self.trav_index = index
        self.trav_event.set()
        self.get_logger().info(
            f'trav map: {len(msg.patches)} patches, {len(index.cells)} cells, '
            f'x [{index.min_x:.1f}, {index.max_x:.1f}] y [{index.min_y:.1f}, {index.max_y:.1f}]')

    def zones_cb(self, msg):
        self.zones = list(msg.zones)

    def queue_cb(self, msg):
        self.queue_count = len(msg.poses)
        self.queue_poses = list(msg.poses)
        self.queue_event.set()

    def pose_array_cb(self, msg):
        goals = []
        for i, pose in enumerate(msg.poses, 1):
            q = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
            norm = math.sqrt(sum(c * c for c in q))
            yaw = quat_yaw(q) if finite(norm) and norm > 1e-6 else None
            z = pose.position.z if self.get_parameter('pose_array_use_z').value else None
            goals.append(GoalSpec(pose.position.x, pose.position.y, z, yaw, '', f'pose {i}'))
        self.run_import(goals, [], msg.header.frame_id or None, 'PoseArray')

    def import_file_cb(self, request, response):
        report = self.import_file(request.filename)
        response.success = report['accepted_count'] > 0 and not report.get('error')
        response.message = report['summary']
        return response

    def import_file(self, path, frame_override=None):
        try:
            goals, errors, file_frame = parse_goal_file(
                path, self.get_parameter('yaw_in_degrees').value)
        except Exception as error:  # noqa: BLE001 -- reported to the caller
            report = self.empty_report(f'file {path}')
            report['error'] = f'cannot read {path}: {error}'
            report['summary'] = report['error']
            self.publish_report(report)
            return report
        return self.run_import(goals, errors, frame_override or file_frame, f'file {path}')

    # -- helpers ------------------------------------------------------------
    def fetch_planner_params(self):
        if self.planner_params is not None:
            return self.planner_params
        params = {'world_frame': 'map', 'distToGround': 0.0}
        if self.param_client.wait_for_services(timeout_sec=2.0):
            future = self.param_client.get_parameters(['world_frame', 'distToGround'])
            deadline = time.monotonic() + 3.0
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.05)
            if future.done() and future.result() is not None and \
                    len(future.result().values) == 2:
                values = future.result().values
                params = {'world_frame': values[0].string_value or 'map',
                          'distToGround': values[1].double_value}
                self.planner_params = params
            else:
                self.get_logger().warn('planner parameters unavailable; assuming '
                                       'world_frame map, distToGround 0')
        else:
            self.get_logger().warn(f'{PLANNER} parameter service not available; assuming '
                                   'world_frame map, distToGround 0')
        return params

    def static_transform(self):
        datum = [float(v) for v in list(self.get_parameter('datum').value) + [0.0] * 4][:4]
        if any(datum):
            return datum_transform(*datum)
        offset = list(self.get_parameter('static_offset').value) + [0.0, 0.0, 0.0]
        yaw = float(self.get_parameter('static_yaw').value)
        return (float(offset[0]), float(offset[1]), float(offset[2])), yaw_quat(yaw)

    def lookup_transform(self, target, source):
        """Returns ((t), (q), how) or (None, None, reason)."""
        if source == target:
            return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), 'identity'
        mode = self.get_parameter('transform_mode').value
        reason = ''
        if mode in ('tf', 'tf_then_static'):
            try:
                tf = self.tf_buffer.lookup_transform(
                    target, source, Time(),
                    timeout=Duration(seconds=float(self.get_parameter('tf_timeout').value)))
                t = tf.transform.translation
                r = tf.transform.rotation
                return (t.x, t.y, t.z), (r.x, r.y, r.z, r.w), f'tf {source}->{target}'
            except TransformException as error:
                reason = f'no TF {source} -> {target}: {error}'
        if mode in ('static', 'tf_then_static'):
            t, q = self.static_transform()
            return t, q, 'static offset/rotation'
        return None, None, reason or f'unknown transform_mode {mode}'

    def active_keep_out(self, x, y, z):
        now = self.get_clock().now()
        for i, zone in enumerate(self.zones, 1):
            if zone.zone_type != KEEP_OUT or len(zone.vertices) < 3:
                continue
            if (zone.expires_at.sec or zone.expires_at.nanosec) and \
                    Time.from_msg(zone.expires_at) <= now:
                continue
            if not point_in_polygon(x, y, zone.vertices):
                continue
            zs = [v.z for v in zone.vertices]
            if z is not None and not all(v == 0.0 for v in zs) and \
                    not (min(zs) - ZONE_LEVEL_BAND <= z <= max(zs) + ZONE_LEVEL_BAND):
                continue  # zone on another level
            return f'zone {i}' + (f' "{zone.label}"' if zone.label else '')
        return None

    def empty_report(self, origin):
        return {'origin': origin, 'accepted': [], 'rejected': [], 'warnings': [],
                'accepted_count': 0, 'rejected_count': 0}

    def publish_report(self, report):
        msg = String()
        msg.data = json.dumps(report)
        self.result_pub.publish(msg)
        log = self.get_logger()
        log.info(report['summary'])
        for item in report['rejected']:
            log.warn(f"REJECTED {item.get('source', '')} {item.get('label', '')}: {item['reason']}")
        for item in report['warnings']:
            log.warn(f"warning {item.get('source', '')}: {item['reason']}")

    # -- core ---------------------------------------------------------------
    def run_import(self, goals, parse_errors, frame, origin):
        with self.import_lock:
            report = self._run_import(goals, parse_errors, frame, origin)
        self.publish_report(report)
        return report

    def _run_import(self, goals, parse_errors, frame, origin):
        report = self.empty_report(origin)
        report['rejected'].extend(parse_errors)
        planner = self.fetch_planner_params()
        target = self.get_parameter('target_frame').value or planner['world_frame']
        source = frame or self.get_parameter('source_frame').value
        dist_to_ground = float(self.get_parameter('dist_to_ground').value)
        if dist_to_ground < 0.0:
            dist_to_ground = planner['distToGround']
        report.update({'source_frame': source, 'target_frame': target,
                       'dist_to_ground': dist_to_ground})

        if self.trav_index is None:
            self.trav_event.wait(float(self.get_parameter('map_wait_timeout').value))
        with self.trav_lock:
            trav = self.trav_index
        require_map = self.get_parameter('require_map').value
        if trav is None:
            msg = f'no trav map received on {PLANNER}/trav_map'
            if require_map:
                for g in goals:
                    report['rejected'].append({'source': g.source, 'label': g.label,
                                               'reason': msg})
                goals = []
            else:
                report['warnings'].append({'source': 'map', 'reason': msg + '; map checks skipped'})
        elif trav.frame and trav.frame != target:
            report['warnings'].append({'source': 'map', 'reason':
                                       f'trav map frame {trav.frame} != target frame {target}'})

        t, q, how = self.lookup_transform(target, source) if goals else (None, None, '')
        report['transform'] = how
        if goals and t is None:
            for g in goals:
                report['rejected'].append({'source': g.source, 'label': g.label, 'reason': how})
            goals = []

        tolerance = float(self.get_parameter('map_tolerance').value)
        level_tol = float(self.get_parameter('level_tolerance').value)
        require_drivable = self.get_parameter('require_drivable').value
        check_keep_out = self.get_parameter('check_keep_out').value
        accepted = []  # dicts with x, y, ground_z, yaw (None = derive), label, source
        previous_z = None
        for g in goals:
            # Non-finite inputs are reported as null (strict JSON has no NaN).
            entry = {'source': g.source, 'label': g.label,
                     'input': {k: (v if v is None or math.isfinite(v) else None)
                               for k, v in (('x', g.x), ('y', g.y), ('z', g.z),
                                            ('yaw', g.yaw))}}
            if not finite(g.x, g.y) or (g.z is not None and not finite(g.z)) or \
                    (g.yaw is not None and not finite(g.yaw)):
                entry['reason'] = 'non-finite or missing x/y/z/yaw'
                report['rejected'].append(entry)
                continue
            px, py, pz = quat_rotate(q, (g.x, g.y, g.z if g.z is not None else 0.0))
            px, py, pz = px + t[0], py + t[1], pz + t[2]
            yaw = None
            if g.yaw is not None:
                yaw = quat_yaw(quat_multiply(q, yaw_quat(g.yaw)))
            ground_z = pz if g.z is not None else None
            drivable = None
            if trav is not None:
                patches = trav.patches_near(px, py, tolerance)
                if not patches:
                    entry['reason'] = (f'outside the traversability map (no mapped cell within '
                                       f'{tolerance} m of ({px:.2f}, {py:.2f}))')
                    report['rejected'].append(entry)
                    continue
                if ground_z is not None:
                    same_level = [p for p in patches if abs(p[0] - ground_z) <= level_tol]
                    if not same_level:
                        nearest = min(patches, key=lambda p: abs(p[0] - ground_z))
                        entry['reason'] = (f'no mapped surface within {level_tol} m of z '
                                           f'{ground_z:.2f} (nearest {nearest[0]:.2f})')
                        report['rejected'].append(entry)
                        continue
                    candidates = same_level
                else:
                    candidates = patches
                drivable_patches = [p for p in candidates if p[1] in DRIVABLE_TYPES]
                drivable = bool(drivable_patches)
                pool = drivable_patches or candidates
                if ground_z is None:
                    ref = previous_z if previous_z is not None else min(p[0] for p in pool)
                    ground_z = min(pool, key=lambda p: abs(p[0] - ref))[0]
                    if len({round(p[0], 1) for p in pool}) > 1:
                        report['warnings'].append({'source': g.source, 'reason':
                                                   'several surface levels; picked z '
                                                   f'{ground_z:.2f}'})
                if not drivable:
                    reason = 'not on a drivable patch'
                    if require_drivable:
                        entry['reason'] = reason
                        report['rejected'].append(entry)
                        continue
                    report['warnings'].append({'source': g.source, 'reason': reason +
                                               ' (accepted; the planner goal_snap_radius '
                                               'may move it)'})
            if ground_z is None:
                ground_z = 0.0
                report['warnings'].append({'source': g.source,
                                           'reason': 'no z given and no map: z = 0'})
            if check_keep_out:
                zone = self.active_keep_out(px, py, ground_z)
                if zone:
                    entry['reason'] = f'inside KEEP_OUT {zone}'
                    report['rejected'].append(entry)
                    continue
            previous_z = ground_z
            accepted.append({'source': g.source, 'label': g.label, 'x': px, 'y': py,
                             'ground_z': ground_z, 'yaw': yaw, 'drivable': drivable})

        # headings for goals without yaw
        mode = self.get_parameter('default_yaw_mode').value
        for i, a in enumerate(accepted):
            if a['yaw'] is not None:
                continue
            yaw = 0.0
            if mode == 'next' and len(accepted) > 1:
                j, k = (i, i + 1) if i + 1 < len(accepted) else (i - 1, i)
                dx = accepted[k]['x'] - accepted[j]['x']
                dy = accepted[k]['y'] - accepted[j]['y']
                if math.hypot(dx, dy) > 1e-3:
                    yaw = math.atan2(dy, dx)
            a['yaw'] = yaw
        for a in accepted:
            a['z'] = a['ground_z'] + dist_to_ground
        report['accepted'] = [dict(a) for a in accepted]
        report['accepted_count'] = len(accepted)
        report['rejected_count'] = len(report['rejected'])

        outputs = []
        if accepted and self.get_parameter('push_to_queue').value:
            outputs.append(self.push_waypoints(accepted, target, report))
        out_file = self.get_parameter('mission_file_out').value
        if accepted and out_file:
            outputs.append(self.write_mission(out_file, accepted, report))
        report['summary'] = (f'{origin}: {len(accepted)} goal(s) accepted, '
                             f'{report["rejected_count"]} rejected ({source} -> {target}, '
                             f'{how or "no transform"})' +
                             ('; ' + '; '.join(o for o in outputs if o) if outputs else ''))
        return report

    def push_waypoints(self, accepted, frame, report):
        if self.get_parameter('clear_queue_first').value:
            if not self.clear_client.wait_for_service(timeout_sec=3.0):
                report['push_error'] = 'clear_waypoints service unavailable; nothing pushed'
                return report['push_error']
            future = self.clear_client.call_async(Trigger.Request())
            deadline = time.monotonic() + 10.0
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.05)
            if not future.done():
                report['push_error'] = 'clear_waypoints timed out; nothing pushed'
                return report['push_error']
            # Wait for the emptied queue snapshot, otherwise the old count
            # would confirm the first waypoints before they arrive.
            deadline = time.monotonic() + 5.0
            while self.queue_count not in (None, 0) and time.monotonic() < deadline:
                self.queue_event.wait(0.1)
                self.queue_event.clear()
            base = 0 if self.queue_count == 0 else None
        else:
            self.queue_event.wait(2.0)
            base = self.queue_count
        # The planner subscription must be matched before publishing, else the
        # first waypoints are lost.
        deadline = time.monotonic() + 5.0
        while self.add_wp_pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            time.sleep(0.05)
        if self.add_wp_pub.get_subscription_count() == 0:
            report['push_error'] = f'no subscriber on {PLANNER}/add_waypoint; nothing pushed'
            return report['push_error']
        timeout = float(self.get_parameter('push_confirm_timeout').value)
        pushed = 0
        for a in accepted:
            msg = PoseStamped()
            msg.header.frame_id = frame
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.position.x = a['x']
            msg.pose.position.y = a['y']
            msg.pose.position.z = a['z']
            qx, qy, qz, qw = yaw_quat(a['yaw'])
            msg.pose.orientation.x, msg.pose.orientation.y = qx, qy
            msg.pose.orientation.z, msg.pose.orientation.w = qz, qw
            self.queue_event.clear()
            self.add_wp_pub.publish(msg)
            pushed += 1
            if base is None:
                time.sleep(0.2)  # no queue feedback: pace instead of confirming
                continue
            # One at a time: the planner's add_waypoint queue is 10 deep and an
            # enabled auto plan replans synchronously on every addition.
            expected = base + pushed
            deadline = time.monotonic() + timeout
            while (self.queue_count is None or self.queue_count < expected) and \
                    time.monotonic() < deadline:
                self.queue_event.wait(0.1)
                self.queue_event.clear()
            if self.queue_count is None or self.queue_count < expected:
                report['push_error'] = (f'planner did not confirm waypoint {expected} within '
                                        f'{timeout} s; stopped after {pushed} published')
                return report['push_error']
            snapped = self.queue_poses[expected - 1].position if \
                len(self.queue_poses) >= expected else None
            if snapped is not None:
                moved = math.hypot(snapped.x - a['x'], snapped.y - a['y'])
                a['queued'] = {'x': snapped.x, 'y': snapped.y, 'z': snapped.z}
                if moved > 0.01:
                    report['warnings'].append({'source': a['source'], 'reason':
                                               f'planner moved it {moved:.2f} m to drivable '
                                               'ground'})
        report['accepted'] = [dict(a) for a in accepted]
        report['pushed'] = pushed
        return f'{pushed} waypoint(s) queued' + (' (queue cleared first)' if
                                                 self.get_parameter('clear_queue_first').value
                                                 else '')

    def write_mission(self, path, accepted, report):
        zones = self.zones if self.get_parameter('mission_include_zones').value else []
        lines = ['UGV_NAV4D_MISSION_V2', f'waypoints {len(accepted)}']
        for a in accepted:
            qx, qy, qz, qw = yaw_quat(a['yaw'])
            lines.append(f"wp {a['x']!r} {a['y']!r} {a['z']!r} {qx!r} {qy!r} {qz!r} {qw!r}")
        lines.append(f'zones {len(zones)}')
        for zone in zones:
            lines.append(f'zone {int(zone.zone_type)} {cpp_quoted(zone.label)} '
                         f'{zone.cost_multiplier!r} {zone.speed_limit!r} '
                         f'{zone.preferred_heading!r} {zone.expires_at.sec} '
                         f'{zone.expires_at.nanosec} {len(zone.vertices)}')
            if zone.zone_type == ZONE_TRAVERSABLE:
                lines.append(f'fill {1 if zone.fill_enabled else 0} {zone.fill_z_offset!r} '
                             f'{zone.fill_roll!r} {zone.fill_pitch!r} {zone.delete_top!r}')
            for v in zone.vertices:
                lines.append(f'v {v.x!r} {v.y!r} {v.z!r}')
        try:
            directory = os.path.dirname(os.path.abspath(path))
            os.makedirs(directory, exist_ok=True)
            with open(path, 'w', encoding='utf-8') as handle:
                handle.write('\n'.join(lines) + '\n')
        except OSError as error:
            report['mission_file_error'] = str(error)
            return f'mission file NOT written: {error}'
        report['mission_file'] = path
        return f'mission file {path} ({len(accepted)} waypoint(s), {len(zones)} zone(s))'


def main(argv=None):
    argv = sys.argv if argv is None else argv
    parser = argparse.ArgumentParser(
        description='Import partner/mission goals (PoseArray, CSV or YAML) into the ugv_nav4d '
                    'waypoint queue and/or a UGV_NAV4D_MISSION_V2 file. Without --file the node '
                    'serves /mission_goal_import/goals (PoseArray) and '
                    '/mission_goal_import/import_file (MissionFile srv). All options are also '
                    'ROS parameters (--ros-args -p name:=value).',
        epilog='CSV: x, y[, z][, yaw][, label] per line or a header row naming x,y,z,yaw,'
               'yaw_deg,label. YAML: list of {x, y, z?, yaw?, yaw_deg?, label?} or '
               '{frame_id: F, goals: [...]}. z = ground height; without z it comes from the '
               'trav map.')
    parser.add_argument('--file', help='import this goal file once and exit')
    parser.add_argument('--frame', help='source frame of the goals (overrides file/parameter)')
    parser.add_argument('--datum', help='x,y,z,yaw of the planner frame origin in the source frame '
                        '(site file partner_frame_datum); implies transform_mode static')
    parser.add_argument('--clear', action='store_true', help='clear the waypoint queue first')
    parser.add_argument('--no-push', action='store_true', help='do not push to the waypoint queue')
    parser.add_argument('--mission-out', help='write a UGV_NAV4D_MISSION_V2 file')
    parser.add_argument('--dry-run', action='store_true',
                        help='validate and report only (no queue push, no mission file)')
    args = parser.parse_args(remove_ros_args(args=argv)[1:])

    rclpy.init(args=argv)
    node = MissionGoalImport()
    overrides = []
    if args.clear:
        overrides.append(Parameter('clear_queue_first', value=True))
    if args.no_push or args.dry_run:
        overrides.append(Parameter('push_to_queue', value=False))
    if args.mission_out and not args.dry_run:
        overrides.append(Parameter('mission_file_out', value=args.mission_out))
    if args.dry_run:
        overrides.append(Parameter('mission_file_out', value=''))
    if args.datum:
        datum = [float(v) for v in args.datum.replace(',', ' ').split()]
        if len(datum) != 4:
            parser.error('--datum needs 4 values: x,y,z,yaw')
        overrides += [Parameter('datum', value=datum), Parameter('transform_mode', value='static')]
    if overrides:
        node.set_parameters(overrides)

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    exit_code = 0
    try:
        if args.file:
            spinner = threading.Thread(target=executor.spin, daemon=True)
            spinner.start()
            report = node.import_file(args.file, args.frame)
            print(json.dumps(report, indent=2))
            if report.get('error') or report['accepted_count'] == 0:
                exit_code = 2
            elif report['rejected_count'] or report.get('push_error') or \
                    report.get('mission_file_error'):
                exit_code = 1
        else:
            if args.frame:
                node.set_parameters([Parameter('source_frame', value=args.frame)])
            node.get_logger().info('mission goal import ready (topic ~/goals, service ~/import_file)')
            executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
