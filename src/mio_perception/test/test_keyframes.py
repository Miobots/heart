"""The keyframe choice, the dedupe and the byte cap, with no ROS: `python3 -m pytest test/`."""

import numpy as np

from mio_perception.keyframes import CROCKFORD, Keyframer, keep_under, nearest_region, save, ulid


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


def test_ids_sort_by_time_and_places_are_the_nearest_name():
    assert len(ulid()) == 26 and set(ulid()) <= set(CROCKFORD)
    assert ulid(1_000) < ulid(2_000)
    places = {'living room': [1.5, -4.0, 1.57], 'kitchen': [7.0, -2.5, 0.0]}
    assert nearest_region(places, 1.4, -2.0, 3.0) == 'living room'
    assert nearest_region(places, -8.0, 0.0, 3.0) is None
