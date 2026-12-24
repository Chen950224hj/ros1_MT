#!/usr/bin/env python3
import rospy
import sys
import math
from std_msgs.msg import Float64
from object_msgs.msg import DynamicObjectArray, DynamicObject
from geometry_msgs.msg import Vector3, Polygon, Point32


def load_traj(filename):
    traj = []
    with open(filename, 'r') as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            parts = line.replace(' ', '').split(',')
            if len(parts) >= 5:
                x = float(parts[0])
                y = float(parts[1])
                z = float(parts[2])
                heading = float(parts[3])
                speed = float(parts[4])
                traj.append((x, y, z, heading, speed))
    return traj


def compute_speed(traj, i, dt):
    if i + 1 < len(traj):
        x0, y0, _, _, _ = traj[i]
        x1, y1, _, _, _ = traj[i + 1]
        dist = math.sqrt((x1 - x0) ** 2 + (y1 - y0) ** 2)
        return dist / dt
    return 0.0


def compute_speed_reverse(traj, i, dt):
    if i > 0:
        x0, y0, _, _, _ = traj[i - 1]
        x1, y1, _, _, _ = traj[i]
        dist = math.sqrt((x1 - x0) ** 2 + (y1 - y0) ** 2)
        return dist / dt
    return 0.0


def wrap_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def build_dynamic_object(traj, i, dt, reverse, speed_scale):
    x, y, z, heading, file_speed = traj[i]

    if reverse:
        heading = wrap_angle(heading + math.pi)
        speed = file_speed if abs(file_speed) > 1e-3 else compute_speed_reverse(traj, i, dt)
        speed = -abs(speed) * speed_scale
    else:
        speed = file_speed if abs(file_speed) > 1e-3 else compute_speed(traj, i, dt)
        speed = abs(speed) * speed_scale

    half_l = 3.5
    half_w = 1.25
    cos_h = math.cos(heading)
    sin_h = math.sin(heading)
    corners = [
        (-half_l, -half_w),
        (half_l, -half_w),
        (half_l, half_w),
        (-half_l, half_w),
    ]

    obj = DynamicObject()
    obj.id = "d-car"
    obj.semantic.type = 1
    obj.shape.type = 2
    obj.shape.dimensions = Vector3(half_l * 2.0, half_w * 2.0, 3.0)

    obj.state.pose_covariance.pose.position.x = x
    obj.state.pose_covariance.pose.position.y = y
    obj.state.pose_covariance.pose.position.z = z
    obj.state.pose_covariance.pose.orientation.z = math.sin(heading * 0.5)
    obj.state.pose_covariance.pose.orientation.w = math.cos(heading * 0.5)

    obj.state.twist_covariance.twist.linear.x = speed

    footprint = Polygon()
    for dx, dy in corners:
        p = Point32()
        p.x = cos_h * dx - sin_h * dy
        p.y = sin_h * dx + cos_h * dy
        p.z = 0.0
        footprint.points.append(p)
    obj.shape.footprint = footprint

    return obj, speed


def main():
    rospy.init_node('fake_perception_publisher')

    traj_file = rospy.get_param('~traj_file', '')
    if not traj_file:
        rospy.logerr("Must set ~traj_file parameter")
        sys.exit(1)

    dt = rospy.get_param('~dt', 0.1)
    loop = rospy.get_param('~loop', True)
    reverse = rospy.get_param('~reverse', False)

    speed_scale = rospy.get_param('~speed_scale', 1.0)

    traj = load_traj(traj_file)
    if not traj:
        rospy.logerr("No trajectory points loaded from %s", traj_file)
        sys.exit(1)
    rospy.loginfo("Loaded %d trajectory points from %s, reverse=%s",
                  len(traj), traj_file, reverse)

    pub = rospy.Publisher('/global_obstacles', DynamicObjectArray, queue_size=10)

    def on_speed_scale(msg):
        nonlocal speed_scale
        speed_scale = msg.data
        rospy.loginfo("[speed_scale] updated to %.2f", speed_scale)

    rospy.Subscriber('/fake_perception/speed_scale', Float64, on_speed_scale)

    rate = rospy.Rate(1.0 / dt)
    indices = list(reversed(range(len(traj)))) if reverse else list(range(len(traj)))

    while not rospy.is_shutdown():
        for i in indices:
            if rospy.is_shutdown():
                return

            obj, speed = build_dynamic_object(traj, i, dt, reverse, speed_scale)

            msg = DynamicObjectArray()
            msg.header.stamp = rospy.Time.now()
            msg.header.frame_id = "map"
            msg.objects.append(obj)

            pub.publish(msg)

            rospy.loginfo_throttle(
                2.0,
                "[fake_perception] #%d/%d  pos(%.2f, %.2f)  heading=%.3f  speed=%.2f m/s  scale=%.1f",
                i, len(traj), traj[i][0], traj[i][1], traj[i][3], speed, speed_scale,
            )
            rate.sleep()

        if not loop:
            rospy.loginfo("Trajectory finished (loop disabled)")
            break
        rospy.loginfo("Trajectory finished, looping from start")


if __name__ == '__main__':
    main()