"""The keyframe choice, the dedupe and the byte cap, with no ROS: `python3 -m pytest test/`."""

import numpy as np

import os

from mio_perception.keyframes import (CROCKFORD, Keyframer, clean_parts, keep_under, look_point, nearest_region,
                                        save, ulid)


def scene(seed):
    return np.random.default_rng(seed).integers(0, 255, (480, 640), dtype=np.uint8)


def test_a_keyframe_needs_a_change_and_is_not_a_near_copy():
    k = Keyframer(min_interval_s=2, max_interval_s=30)
    room = scene(1)
    assert k.offer(0.0, (0, 0, 0), room)  # the first frame
    assert not k.offer(1.0, (2, 0, 0), scene(2))  # too soon, whatever changed
    assert not k.offer(5.0, (0.1, 0, 0), room)  # nothing changed
    assert not k.offer(31.0, (0, 0, 0), room)  # time is up, but it is the same picture: dropped
    assert k.offer(32.0, (1.0, 0, 0), scene(3))  # moved, and something new
    assert k.offer(35.0, (1.0, 0, 1.0), scene(4))  # turned


def test_the_oldest_picture_goes_first_when_the_folder_is_full(tmp_path):
    ids = []
    for i in range(3):
        capture_id = ulid(1_000 + i)
        info = save(tmp_path, capture_id, np.dstack([scene(i)] * 3), 85)
        ids.append(capture_id)
    assert info['mime'] == 'image/jpeg' and len(info['sha256']) == 64 and info['width'] == 640
    total = sum(p.stat().st_size for p in tmp_path.glob('*.jpg'))
    assert keep_under(tmp_path, total - 1) == [ids[0]]
    assert sorted(p.stem for p in tmp_path.glob('*.jpg')) == ids[1:]
    assert not list(tmp_path.glob('*.part'))


def test_the_cap_goes_by_capture_id_not_file_time_and_half_written_files_are_cleaned(tmp_path):
    old, new = ulid(1_000), ulid(2_000)
    save(tmp_path, new, np.dstack([scene(1)] * 3), 85)
    save(tmp_path, old, np.dstack([scene(2)] * 3), 85)  # written last, shot first
    os.utime(tmp_path / f'{old}.jpg', (9e9, 9e9))
    assert keep_under(tmp_path, (tmp_path / f'{new}.jpg').stat().st_size) == [old]
    (tmp_path / 'X.part').write_bytes(b'half')
    assert clean_parts(tmp_path) == 1 and not list(tmp_path.glob('*.part'))


def test_the_look_ahead_stops_at_a_wall_and_without_a_map_is_the_robot_itself():
    cells = np.zeros((40, 40), dtype=np.int8)  # 4 m x 4 m at 0.1 m, origin (0, 0)
    cells[:, 25] = 100  # a wall at x = 2.5 m
    grid = (cells, 0.1, 0.0, 0.0)
    x, _ = look_point(grid, 1.0, 2.0, 0.0, 1.5)  # facing the wall, 1.5 m from it
    assert 2.3 <= x < 2.5
    x, y = look_point(grid, 1.0, 2.0, np.pi / 2, 1.5)  # along it: the full distance
    assert abs(x - 1.0) < 1e-9 and abs(y - 3.5) < 1e-9
    assert look_point(None, 1.0, 2.0, 0.0, 1.5) == (1.0, 2.0)


def test_ids_sort_by_time_and_places_are_the_nearest_name():
    assert len(ulid()) == 26 and set(ulid()) <= set(CROCKFORD)
    assert ulid(1_000) < ulid(2_000)
    places = {'living room': [1.5, -4.0, 1.57], 'kitchen': [7.0, -2.5, 0.0]}
    assert nearest_region(places, 1.4, -2.0, 3.0) == 'living room'
    assert nearest_region(places, -8.0, 0.0, 3.0) is None
