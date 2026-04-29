#!/usr/bin/env python3
import rospy
import math
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from tf.transformations import euler_from_quaternion


class GoToPoint:

    FORWARD_SPEED = 0.6
    TURN_SPEED    = 1.2
    YAW_TOL       = 0.08
    GOAL_TOL      = 0.5
    OBS_DIST      = 0.50

    def __init__(self):
        self.left_dist       = 999999.9
        self.leftfront_dist  = 999999.9
        self.front_dist      = 999999.9
        self.rightfront_dist = 999999.9
        self.right_dist      = 999999.9

        self.current_x   = 0.0
        self.current_y   = 0.0
        self.current_yaw = 0.0

        self.goal_x = 0.0
        self.goal_y = 0.0
        self.active = False

        self.pub = rospy.Publisher(
            '/group11Bot/cmd_vel', Twist, queue_size=1)
        rospy.Subscriber(
            '/group11Bot/odom', Odometry, self._odom_cb)
        rospy.Subscriber(
            '/group11Bot/laser/scan', LaserScan, self._laser_cb)
        self.rate = rospy.Rate(20)
        rospy.loginfo('[GTP] Ready')

    def _odom_cb(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        _, _, self.current_yaw = euler_from_quaternion(
            [q.x, q.y, q.z, q.w])

    def _laser_cb(self, msg):
        n = len(msg.ranges)

        def safe(i):
            r = msg.ranges[i % n]
            if math.isinf(r) or math.isnan(r):
                return 999999.9
            if r < msg.range_min:
                return 999999.9
            return r

        self.front_dist      = min(safe(0), safe(1), safe(n-1))
        self.leftfront_dist  = safe(int(n * 315 / 360))
        self.rightfront_dist = safe(int(n * 45  / 360))
        self.left_dist       = safe(int(n * 270 / 360))
        self.right_dist      = safe(int(n * 90  / 360))

    def set_goal(self, x, y):
        self.goal_x = x
        self.goal_y = y

    def _dist(self):
        return math.hypot(
            self.goal_x - self.current_x,
            self.goal_y - self.current_y)

    def _yaw_err(self):
        d = math.atan2(
            self.goal_y - self.current_y,
            self.goal_x - self.current_x
        ) - self.current_yaw
        while d >  math.pi: d -= 2 * math.pi
        while d < -math.pi: d += 2 * math.pi
        return d

    def _stop(self):
        self.pub.publish(Twist())

    def go_to_point(self, gx=None, gy=None):
        if gx is not None:
            self.set_goal(gx, gy)

        self.active = True
        rospy.loginfo('[GTP] Going to (%.2f, %.2f)',
                      self.goal_x, self.goal_y)

        while not rospy.is_shutdown() and self.active:

            d   = self._dist()
            ye  = self._yaw_err()
            obs = min(self.front_dist,
                      self.leftfront_dist,
                      self.rightfront_dist)

            if d < self.GOAL_TOL:
                self._stop()
                rospy.loginfo('[GTP] GOAL REACHED d=%.2f', d)
                return True

            if obs < self.OBS_DIST:
                self._stop()
                rospy.loginfo('[GTP] OBSTACLE obs=%.2f', obs)
                return False

            twist = Twist()
            if abs(ye) > self.YAW_TOL:
                twist.linear.x  = 0.05
                twist.angular.z = math.copysign(
                    self.TURN_SPEED, ye)
            else:
                twist.linear.x  = min(
                    self.FORWARD_SPEED,
                    max(0.2, d * 0.5))
                twist.angular.z = 2.0 * ye

            self.pub.publish(twist)
            self.rate.sleep()

        self._stop()
        return False

    def stop(self):
        self.active = False
        self._stop()