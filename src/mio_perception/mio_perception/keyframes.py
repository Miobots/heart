"""Keyframes (H7.2, HEART_DECISIONS 46): which camera frames the robot keeps, and nothing else.

A frame is kept when something changed — the robot moved or turned, the scene changed, or a long
while passed — and it is not a near-copy of a recent keyframe. A kept frame is written as a JPEG
under `capture_dir` and announced on `/mio/capture` (std_msgs/String, JSON); `mio_gateway` turns it
into `obs.capture` and uploads the picture once the Brain confirms it. Never continuous recording.

The pictures folder has a byte cap: when it is reached the oldest picture is deleted. Its
announcement still reaches the Brain, so the robot forgets what a thing looked like before it
forgets where it was.

An announcement published while the gateway is down is lost (`/mio/capture` is a plain topic). Its
picture is not: the gateway uploads every picture it finds, the Brain answers `404` for one it was
never told about, and after `UPLOAD_404_GIVE_UP` of those the gateway deletes it. So a lost
announcement costs one picture and a few small PUTs, bounded, never a growing folder.

Advisory only (HEART_DECISIONS 18): this publishes captures, never a velocity.
"""

import hashlib
import json
import math
import os
import secrets
import time
from pathlib import Path

import cv2
import numpy as np

CROCKFORD = '0123456789ABCDEFGHJKMNPQRSTVWXYZ'


def ulid(now_ms=None):
    """A ULID: 48 bits of milliseconds then 80 random bits, Crockford base32."""
    value = ((now_ms if now_ms is not None else int(time.time() * 1000)) << 80) | secrets.randbits(80)
    return ''.join(CROCKFORD[(value >> shift) & 31] for shift in range(125, -1, -5))


def dhash(gray):
    """64-bit difference hash of a grayscale image: near-identical frames differ in a few bits."""
    small = cv2.resize(gray, (9, 8), interpolation=cv2.INTER_AREA)
    bits = (small[:, 1:] > small[:, :-1]).flatten()
    return int(''.join('1' if b else '0' for b in bits), 2)


def thumb(gray):
    return cv2.resize(gray, (32, 24), interpolation=cv2.INTER_AREA).astype(np.float32) / 255.0


def nearest_region(regions, x, y, radius):
    """The named place nearest the robot, if one is within `radius` metres.

    ponytail: nearest named point, as regions are points today; outlines when S6.1 draws them.
    """
    best = None
    for name, (rx, ry, *_rest) in regions.items():
        d = math.hypot(rx - x, ry - y)
        if d <= radius and (best is None or d < best[0]):
            best = (d, name)
    return best[1] if best else None


class Keyframer:
    """Decides which frames are kept. No ROS, so it is tested on its own."""

    def __init__(self, min_interval_s=2.0, max_interval_s=30.0, move_m=0.75, turn_rad=0.5,
                 scene_change=0.12, dup_bits=10, recent=20):
        self.min_interval_s, self.max_interval_s = min_interval_s, max_interval_s
        self.move_m, self.turn_rad, self.scene_change = move_m, turn_rad, scene_change
        self.dup_bits, self.recent = dup_bits, recent
        self.last = None  # (t, pose, thumb) of the last kept frame
        self.hashes = []  # of the last `recent` kept frames

    def offer(self, t, pose, gray):
        """True if this frame is a keyframe; remembers it if so."""
        tiny = thumb(gray)
        if self.last is not None:
            t0, (x0, y0, yaw0), tiny0 = self.last
            if t - t0 < self.min_interval_s:
                return False
            turned = abs(math.atan2(math.sin(pose[2] - yaw0), math.cos(pose[2] - yaw0)))
            changed = (math.hypot(pose[0] - x0, pose[1] - y0) >= self.move_m
                       or turned >= self.turn_rad
                       or float(np.mean(np.abs(tiny - tiny0))) >= self.scene_change
                       or t - t0 >= self.max_interval_s)
            if not changed:
                return False
        h = dhash(gray)
        if any(bin(h ^ k).count('1') <= self.dup_bits for k in self.hashes):
            return False  # a near-copy of a recent keyframe: every frame let through is paid for
        self.last = (t, tuple(pose), tiny)
        self.hashes = (self.hashes + [h])[-self.recent:]
        return True


def look_point(grid, x, y, yaw, distance):
    """Where the camera's line of sight ends: `distance` metres ahead, or just short of the first wall.

    `grid` is the map as (cells, resolution, origin_x, origin_y), `cells` a row-major array of
    occupancy (-1 unknown, 0..100). Marching stops at an occupied or unknown cell or the map's edge,
    so from a doorway the camera names the room it sees, never the one behind the wall it faces.
    Without a map, the robot's own position: a wrong room is worse than its own.
    ponytail: the static map, not /scan; a person or a chair in the way is not seen as a wall.
    """
    if grid is None:
        return x, y
    cells, resolution, ox, oy = grid
    step = resolution / 2
    last = (x, y)
    for i in range(1, int(distance / step) + 1):
        px, py = x + i * step * math.cos(yaw), y + i * step * math.sin(yaw)
        col, row = int((px - ox) / resolution), int((py - oy) / resolution)
        if not (0 <= row < cells.shape[0] and 0 <= col < cells.shape[1]) or not 0 <= cells[row, col] < 50:
            break
        last = (px, py)
    return last


def clean_parts(folder):
    """Deletes half-written pictures a crash left behind. Returns how many."""
    parts = list(Path(folder).glob('*.part'))
    for part in parts:
        part.unlink(missing_ok=True)
    return len(parts)


def keep_under(folder, max_bytes):
    """Deletes the oldest pictures until the folder is under `max_bytes`. Returns what it deleted.

    Oldest by name: a capture id is a ULID, so it sorts by shutter time whatever the file times say.
    """
    pictures = sorted(Path(folder).glob('*.jpg'), key=lambda p: p.stem)
    total = sum(p.stat().st_size for p in pictures)
    dropped = []
    while pictures and total > max_bytes:
        oldest = pictures.pop(0)
        total -= oldest.stat().st_size
        oldest.unlink(missing_ok=True)
        dropped.append(oldest.stem)
    return dropped


def save(folder, capture_id, bgr, quality):
    """Writes the JPEG whole and renames it into place, so the gateway never reads half a file."""
    ok, encoded = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        raise RuntimeError('JPEG encoding failed')
    data = encoded.tobytes()
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    tmp = folder / f'{capture_id}.part'
    with open(tmp, 'wb') as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, folder / f'{capture_id}.jpg')
    return {'bytes': len(data), 'mime': 'image/jpeg', 'sha256': hashlib.sha256(data).hexdigest(),
            'width': int(bgr.shape[1]), 'height': int(bgr.shape[0])}


def default_capture_dir():
    base = os.environ.get('XDG_STATE_HOME') or os.path.join(os.path.expanduser('~'), '.local', 'state')
    return os.path.join(base, 'mio', 'captures')  # the gateway's `capture_dir` default too


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from tf2_ros import Buffer, TransformListener

    class Keyframes(Node):
        def __init__(self):
            super().__init__('mio_keyframes')
            p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
            self.folder = p('capture_dir', default_capture_dir())
            # ponytail: a guess until it is measured on the real card (HEART_DECISIONS 46, H7.2).
            self.max_bytes = p('max_bytes', 256 * 1024 * 1024)
            self.quality = p('jpeg_quality', 85)
            self.radius = p('region_radius_m', 3.0)
            self.look_ahead = p('look_ahead_m', 1.5)
            self.every_s = p('look_every_s', 0.5)
            self.keyframer = Keyframer(min_interval_s=p('min_interval_s', 2.0),
                                       max_interval_s=p('max_interval_s', 30.0),
                                       move_m=p('move_m', 0.75), turn_rad=p('turn_rad', 0.5),
                                       scene_change=p('scene_change', 0.12), dup_bits=p('dup_bits', 10))
            self.regions = {}
            regions_file = p('regions_file', '')
            if regions_file:
                try:
                    self.regions = json.loads(Path(regions_file).read_text())
                except (OSError, ValueError) as e:
                    self.get_logger().error(f'no named places: could not read {regions_file}: {e}')
            removed = clean_parts(self.folder) if Path(self.folder).is_dir() else 0
            if removed:
                self.get_logger().info(f'removed {removed} half-written picture(s) from before a crash')
            self.map = None
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGrid, 'map', self.got_map, latched)
            self.tf = Buffer()
            self.listener = TransformListener(self.tf, self)
            self.looked = 0.0
            self.out = self.create_publisher(String, 'mio/capture', 10)
            self.create_subscription(Image, 'camera/image_raw', self.frame, qos_profile_sensor_data)
            self.get_logger().info(f'keeping keyframes in {self.folder} (cap {self.max_bytes} bytes)')

        def got_map(self, msg):
            info = msg.info
            cells = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
            self.map = (cells, info.resolution, info.origin.position.x, info.origin.position.y)

        def pose(self):
            try:
                tf = self.tf.lookup_transform('map', 'base_link', Time())
            except Exception:  # not localised yet: a picture with no place is no use to memory
                return None
            t, q = tf.transform.translation, tf.transform.rotation
            return (t.x, t.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

        def frame(self, msg):
            now = self.get_clock().now().nanoseconds / 1e9
            if now - self.looked < self.every_s or msg.encoding not in ('rgb8', 'bgr8'):
                return
            self.looked = now
            pose = self.pose()
            if pose is None:
                return
            pixels = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
            image = pixels.reshape(msg.height, msg.width, 3)
            bgr = cv2.cvtColor(image, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else image
            if not self.keyframer.offer(now, pose, cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)):
                return
            shutter_ms = int(time.time() * 1000)
            capture_id = ulid(shutter_ms)
            image_info = save(self.folder, capture_id, bgr, self.quality)
            for dropped in keep_under(self.folder, self.max_bytes):
                self.get_logger().warn(f'picture cap reached: dropped {dropped}, its announcement stays')
            shot = {'capture_id': capture_id, 'pose': [round(v, 3) for v in pose],
                    't_wall_ms': shutter_ms, 'image': image_info}
            # The room of what the camera looks at, not of the wheels: from a doorway the robot sees
            # into the next room, but not through the wall it faces.
            ahead = look_point(self.map, pose[0], pose[1], pose[2], self.look_ahead)
            region = nearest_region(self.regions, ahead[0], ahead[1], self.radius)
            if region:
                shot['region_id'] = region
            self.out.publish(String(data=json.dumps(shot)))
            self.get_logger().info(f'kept {capture_id} at ({pose[0]:.2f}, {pose[1]:.2f}) in {region or "no named place"}')

    rclpy.init()
    node = Keyframes()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
