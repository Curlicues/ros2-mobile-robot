"""Offline comparison of feature motion against a calibrated floor plane."""
import argparse
from bisect import bisect_left, bisect_right
from collections import Counter, deque
import csv
from math import atan2, cos, sin
from pathlib import Path

import cv2
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py as bag
from sensor_msgs.msg import CompressedImage

from .floor_observer import locate


def floor_projection():
    """Fit the existing tape calibration in base coordinates (metres)."""
    pixels, ground = [], []
    for row, distance in [(120, .60), (132, .40), (140, .30), (158, .20)]:
        for slope, intercept, side in [(-119/35, 119*154/35, .135),
                                       (99/41, 220-99*121/41, -.135)]:
            # Side line x=slope*y+intercept, cross stripe y=row+.023*(x-160).
            x = (slope*(row-.023*160) + intercept)/(1-.023*slope)
            pixels.append((x, row+.023*(x-160)))
            ground.append((distance+.105, side))
    return cv2.findHomography(np.array(ground), np.array(pixels))[0]


def pose_matrix(pose):
    x, y, yaw = pose
    return np.array([[cos(yaw), -sin(yaw), x], [sin(yaw), cos(yaw), y], [0, 0, 1]])


def interpolate(stamps, poses, t):
    j = bisect_left(stamps, t)
    if j < len(stamps) and stamps[j] == t:
        return poses[j]
    if j == 0 or j == len(stamps) or stamps[j]-stamps[j-1] > .2:
        return None
    a, b = poses[j-1], poses[j]
    f = (t-stamps[j-1])/(stamps[j]-stamps[j-1])
    delta = b-a
    delta[2] = atan2(sin(delta[2]), cos(delta[2]))
    return a + f*delta


def evaluate(gray, old, warp, contour):
    """Track only candidate pixels. Require texture, parallax and agreement."""
    mask = np.zeros_like(gray)
    cv2.drawContours(mask, [contour], -1, 255, -1)
    pts = cv2.goodFeaturesToTrack(gray, 60, .01, 4, mask=cv2.erode(mask, np.ones((3, 3), 'B')))
    if pts is None or len(pts) < 4:
        return 'unknown_texture'
    opts = {'winSize': (17, 17), 'maxLevel': 3}
    back, ok, _ = cv2.calcOpticalFlowPyrLK(gray, old, pts, None, **opts)
    again, valid, _ = cv2.calcOpticalFlowPyrLK(old, gray, back, None, **opts)
    predicted = cv2.perspectiveTransform(pts, warp)
    keep = (ok.ravel() > 0) & (valid.ravel() > 0)
    keep &= np.linalg.norm((again-pts)[:, 0], axis=1) <= 1
    keep &= np.linalg.norm((predicted-pts)[:, 0], axis=1) >= 3
    if sum(keep) < 4:
        return 'unknown_tracks'
    residual = np.linalg.norm((predicted-back)[keep, 0], axis=1)
    if np.mean(residual <= 2) >= .8:
        return 'consistent'
    if np.mean(residual >= 4) >= .8:
        return 'inconsistent'
    return 'unknown_mixed'


def messages(path, topics):
    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(path), storage_id='mcap'),
                bag.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(bag.StorageFilter(topics=list(topics)))
    while reader.has_next():
        topic, data, ns = reader.read_next()
        yield topic, deserialize_message(data, topics[topic]), ns/1e9


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec/1e9


def analyze(path, writer):
    odom, commands = {}, {}
    for topic, msg, t in messages(path, {'/odom': Odometry, '/cmd_vel': Twist}):
        if topic == '/cmd_vel':
            commands[t] = msg.linear.x
        else:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            odom[stamp(msg)] = np.array([p.x, p.y, atan2(2*(q.w*q.z+q.x*q.y),
                                                         1-2*(q.y*q.y+q.z*q.z))])
    if not odom or not commands:
        print(path.name, 'insufficient data: requires /odom and /cmd_vel')
        return
    ostamps, ctimes = sorted(odom), sorted(commands)
    poses = [odom[t] for t in ostamps]
    history = deque()
    proj = floor_projection()
    inverse = np.linalg.inv(proj)
    last = -float('inf')
    counts = Counter()
    for _, msg, t in messages(path, {'/camera/image_raw/compressed': CompressedImage}):
        if t-last < .18:
            continue
        last = t
        image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if image is None or image.shape[:2] != (240, 320):
            raise ValueError('Expected calibrated 320x240 camera frames')
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        time = stamp(msg)
        pose = interpolate(ostamps, poses, time)
        while history and time-history[0][0] > 1:
            history.popleft()
        pair = None
        if pose is not None:
            for prev_time, prev_pose, prev_gray in reversed(history):
                if prev_time < time and np.linalg.norm(prev_pose[:2]-pose[:2]) >= .03:
                    pair = prev_gray, proj @ np.linalg.solve(
                        pose_matrix(prev_pose), pose_matrix(pose)) @ inverse
                    break
            history.append((time, pose, gray))
        j = bisect_right(ctimes, t)-1
        if j < 0 or t-ctimes[j] > .5 or commands[ctimes[j]] <= .005:
            continue
        contours, scales = [], []
        locate(image, speed_scales=scales, hit_contours=contours)
        results = [evaluate(gray, *pair, c) if pair else 'unknown_motion'
                   for c, scale in zip(contours, scales) if scale == 0]
        if not results:
            state = 'no_stop'
        elif all(v == 'consistent' for v in results):
            state = 'consistent'
        elif 'inconsistent' in results:
            state = 'inconsistent'
        else:
            state = 'unknown'
        counts[state] += 1
        if writer:
            writer.writerow([path.name, f'{t:.6f}', state, ' '.join(results)])
    print(path.name, dict(counts) if counts else 'no eligible forward camera frames')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags', nargs='+', type=Path)
    parser.add_argument('--csv', type=Path)
    args = parser.parse_args()
    if args.csv:
        with args.csv.open('x', newline='') as output:
            writer = csv.writer(output)
            writer.writerow(['bag', 'record_time_s', 'state', 'candidate_evidence'])
            for path in args.bags:
                analyze(path, writer)
    else:
        for path in args.bags:
            analyze(path, None)
