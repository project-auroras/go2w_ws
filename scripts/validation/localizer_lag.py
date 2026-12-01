#!/usr/bin/env python3
"""How far the localizer's map frame lags FAST-LIO: map->odom yaw against the turn rate.

With FAST-LIO as the only source, map->odom should stay constant. If it moves while the robot
turns and comes back when it stops, the localizer lags: lag ~= slope of map->odom yaw vs wz.

  python3 scripts/validation/localizer_lag.py <bag> [--plot out.png]
"""
import argparse
import math

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('bag')
    p.add_argument('--plot')
    a = p.parse_args()

    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    # robot_pose: FusionLocalizer publishes it on /global_odometry/filtered, go2w_odom_localizer
    # on /<node>/<plugin>/robot_pose
    pose_topics = [n for n in types if n == '/global_odometry/filtered' or n.endswith('/robot_pose')]
    r.set_filter(rosbag2_py.StorageFilter(topics=['/odom', '/tf'] + pose_topics))
    odom, m2o, filt = [], [], []
    while r.has_next():
        topic, data, rx = r.read_next()
        rx *= 1e-9
        msg = deserialize_message(data, get_message(types[topic]))
        if topic in pose_topics:
            filt.append((stamp(msg.header), yaw(msg.pose.pose.orientation), rx))
        elif topic == '/odom':
            odom.append((stamp(msg.header), yaw(msg.pose.pose.orientation),
                         msg.twist.twist.angular.z, rx))
        else:
            for tf in msg.transforms:
                if tf.header.frame_id == 'map' and tf.child_frame_id == 'odom':
                    m2o.append((stamp(tf.header), yaw(tf.transform.rotation)))
    if not m2o and not filt:
        raise SystemExit('neither map->odom in /tf nor a robot_pose topic')
    if not m2o:
        m2o = [(0.0, 0.0), (1e12, 0.0)]  # localizer without map->odom (e.g. a filter in odom)
    o = np.array(sorted(odom))
    m = np.array(sorted(m2o))
    t, yw, wz = o[:, 0], np.unwrap(o[:, 1]), o[:, 2]
    yint = yw[0] + np.concatenate([[0.0], np.cumsum(wz[1:] * np.diff(t))])
    my = np.degrees(np.unwrap(m[:, 1]))
    inside = (t >= m[0, 0]) & (t <= m[-1, 0])
    myi = np.interp(t, m[:, 0], my)

    # lag: least squares of map->odom yaw (minus its mean) against wz, over the overlap
    x, y = wz[inside], np.radians(myi[inside])
    lag = np.polyfit(x, y, 1)[0]
    turning = np.abs(wz) > 0.3
    print(f'/odom {len(o)} msgs {t[-1] - t[0]:.0f} s, turned {math.degrees(np.abs(np.diff(yw)).sum()):.0f} deg; '
          f'twist integral vs pose yaw: max {math.degrees(np.abs(yint - yw).max()):.1f} deg')
    print(f'map->odom {len(m)} msgs: yaw first {my[0]:.1f} last {my[-1]:.1f} '
          f'p2p {np.ptp(my):.1f} deg; std while not turning {myi[inside & ~turning].std():.2f} deg')
    print(f'lag (map->odom yaw vs wz) = {-lag * 1e3:.0f} ms  '
          f'(+ = localizer behind FAST-LIO; {abs(math.degrees(lag)) * 0.6:.1f} deg at 0.6 rad/s)')

    if filt:
        # robot_pose itself: filter yaw minus FAST-LIO yaw at the same stamp (constant offset off)
        f = np.array(sorted(filt))
        ok = (f[:, 0] >= t[0]) & (f[:, 0] <= t[-1])
        f = f[ok]
        e = np.degrees(np.unwrap(f[:, 1]) - np.interp(f[:, 0], t, yw))
        e -= e[0]
        wzf = np.interp(f[:, 0], t, wz)
        lag_f = np.polyfit(wzf, np.radians(e), 1)[0]
        print(f'robot_pose ({pose_topics[0]}) vs /odom at the same stamp: '
              f'yaw error p95 {np.percentile(np.abs(e), 95):.1f} max {np.abs(e).max():.1f} '
              f'end {e[-1]:+.1f} deg; lag {-lag_f * 1e3:.0f} ms')
        # At the time of use: robot_pose against where FAST-LIO says the robot is when EasyNav
        # receives it (its own stamp ignored). Bag receive times are wall clock; replay stamps are
        # the clock of the bag: offset from /odom (rx - stamp, its minimum = no delay)
        off = np.min(o[:, 3] - o[:, 0])
        tu = f[:, 2] - off
        ok = (tu >= t[0]) & (tu <= t[-1])
        eu = np.degrees(np.unwrap(f[ok, 1]) - np.interp(tu[ok], t, yw))
        eu -= np.median(eu)
        print(f'robot_pose at the time of use (vs FAST-LIO at reception): '
              f'yaw error p95 {np.percentile(np.abs(eu), 95):.1f} max {np.abs(eu).max():.1f} deg '
              f'(valid with --restamp: needs /odom stamps = reception times)')

    if a.plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 1, figsize=(12, 6), sharex=True)
        ax[0].plot(m[:, 0] - t[0], my, 'r')
        ax[0].set_ylabel('map->odom yaw (deg)')
        ax[0].grid()
        ax[1].plot(t - t[0], np.degrees(wz))
        ax[1].set_ylabel('wz (deg/s)')
        ax[1].set_xlabel('t (s)')
        ax[1].grid()
        plt.tight_layout()
        plt.savefig(a.plot, dpi=80)
        print(a.plot)


if __name__ == '__main__':
    main()
