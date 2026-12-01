#!/usr/bin/env python3
"""Copy a bag without some TF edges (default map->odom) and without EasyNav's own outputs.

For replaying a navigation bag through a localizer: the bag's /tf carries the map->odom that the
localizer published on the robot, which would clash with the one under test.
--restamp: header stamps (and /tf) = time the NX received the message. The L1 stamps come from the
robot's clock, 0.1-4.5 s off the NX clock and drifting; this shows what a synced clock would give.

  python3 scripts/validation/strip_tf.py bags/<bag> bags/<bag>_replay
"""
import argparse

import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from builtin_interfaces.msg import Time
from rosidl_runtime_py.utilities import get_message
from tf2_msgs.msg import TFMessage

# Inputs of the localizer + what is useful to see in RViz. Not: /cmd_vel, /easynav_*, paths
KEEP = ['/odom', '/Odometry', '/scan', '/tf', '/tf_static', '/goal_pose']


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('src')
    p.add_argument('dst')
    p.add_argument('--drop', nargs='*', default=['map>odom'], help='parent>child edges to drop')
    p.add_argument('--topics', nargs='*', default=KEEP)
    p.add_argument('--restamp', action='store_true', help='stamps = receive time (NX clock)')
    a = p.parse_args()
    drop = {tuple(e.split('>')) for e in a.drop}

    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=a.src, storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=a.dst, storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {}
    for t in r.get_all_topics_and_types():
        if t.name in a.topics:
            w.create_topic(t)
            types[t.name] = get_message(t.type)
    r.set_filter(rosbag2_py.StorageFilter(topics=a.topics))

    n_drop = 0
    while r.has_next():
        topic, data, stamp = r.read_next()
        rx = Time(sec=stamp // 10**9, nanosec=stamp % 10**9)
        if topic == '/tf':
            msg = deserialize_message(data, TFMessage)
            keep = [tf for tf in msg.transforms
                    if (tf.header.frame_id, tf.child_frame_id) not in drop]
            n_drop += len(msg.transforms) - len(keep)
            if not keep:
                continue
            msg.transforms = keep
            if a.restamp:
                for tf in keep:
                    tf.header.stamp = rx
            data = serialize_message(msg)
        elif a.restamp and topic != '/tf_static':
            msg = deserialize_message(data, types[topic])
            if hasattr(msg, 'header'):
                msg.header.stamp = rx
                data = serialize_message(msg)
        w.write(topic, data, stamp)
    print(f'{a.dst}: dropped {n_drop} transforms {sorted(drop)}')


if __name__ == '__main__':
    main()
