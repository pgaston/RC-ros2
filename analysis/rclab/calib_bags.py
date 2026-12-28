"""Copies of calibration bags for tools that read bags themselves, with the L2's range corrected.

direct_visual_lidar_calibration reads the driver's cloud as recorded, about 10% too far
(l2_range.py), which would put the camera that much too far from the L2. The copies hold only
the cloud, one picture topic and its camera_info, so it cannot pick the depth pictures instead.
They are sqlite3 bags, as its Docker image has no mcap plugin.
They are outside l2/, so the lab does not take them for bags and correct them again."""
import pathlib
import shutil

from rc_hardware_control import l2_range

from . import bag as b
from . import db

SOURCE, TARGET = 'l2/calibration/', 'calibration/corrected_bags'


def choose(root, bags):
    """The bags named; or, if none are, those in l2/calibration with the newest one's rig."""
    named = bool(bags)
    if not named:
        bags = [r['bag'] for r in db.query(root, 'SELECT bag FROM bags ORDER BY start_utc') if r['bag'].startswith(SOURCE)]
        if not bags:
            raise SystemExit(f'no bags in {root / SOURCE}: name some, or "lab sync" first')
    rigs = {bag: db.bag_info(root, bag)[2]['id'] for bag in bags}
    newest = rigs[bags[-1]]
    others = [bag for bag in bags if rigs[bag] != newest]
    if others and named:
        raise SystemExit('these bags have different mounts or cameras, and one calibration cannot cover them: '
                         + ', '.join(f'{bag} {rigs[bag]}' for bag in bags))
    for bag in others:
        print(f'  left out {bag}: {rigs[bag]}, not {newest}')
    return [bag for bag in bags if rigs[bag] == newest], newest


def copy(source, target):
    """Writes the copy; returns {topic: messages}."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message, serialize_message
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py.point_cloud2 import dtype_from_fields

    plain = rosbag2_py.ConverterOptions('', '')
    readers, topics = [], {}
    for path in sorted(source.glob('*.mcap')):   # the files, as metadata.yaml is not always there or whole
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'), plain)
        topics.update({t.name: t for t in reader.get_all_topics_and_types()})
        readers.append(reader)
    image = next((t for t in reversed(b.IMAGES) if t in topics), None)   # raw before compressed
    missing = [name for name, there in ((b.CLOUD, b.CLOUD in topics), ('a colour picture', image),
                                        (b.CAMERA_INFO, b.CAMERA_INFO in topics)) if not there]
    if missing:
        raise SystemExit(f'{source} has no {" or ".join(missing)}')
    counts = dict.fromkeys((b.CLOUD, image, b.CAMERA_INFO), 0)
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(target), storage_id='sqlite3'), plain)
    for name in counts:
        writer.create_topic(topics[name])
    for reader in readers:
        while reader.has_next():
            topic, data, stamp = reader.read_next()
            if topic not in counts:
                continue
            if topic == b.CLOUD:
                m = deserialize_message(data, PointCloud2)
                m.data = l2_range.correct_fields(m.data, dtype_from_fields(m.fields, point_step=m.point_step))
                data = serialize_message(m)
            writer.write(topic, data, stamp)
            counts[topic] += 1
    del writer   # closes the file
    empty = [topic for topic, n in counts.items() if not n]
    if empty:
        raise SystemExit(f'{source} has nothing on {", ".join(empty)}')
    return counts


def run(root, bags):
    """Replaces calibration/corrected_bags, once every copy is made."""
    bags, rig_id = choose(root, bags)
    target = root / TARGET
    new = target.with_name(target.name + '.new')
    shutil.rmtree(new, ignore_errors=True)
    new.mkdir(parents=True)
    try:
        for bag in bags:
            counts = copy(root / bag, new / pathlib.PurePath(bag).name)
            print(f'  {bag}: ' + ', '.join(f'{n} {topic}' for topic, n in counts.items()), flush=True)
    except BaseException:
        shutil.rmtree(new, ignore_errors=True)
        raise
    if target.exists():
        shutil.rmtree(target)
    new.rename(target)
    print(f'{len(bags)} bags of {rig_id} in {target}, distances divided by {l2_range.DIVISOR}')
