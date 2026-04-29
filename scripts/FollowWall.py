#!/usr/bin/env python3
import rospy
import math
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion


class FollowWall:

    FWD_SPEED  = 0.5
    TURN_FAST  = 1.0
    TURN_SLOW  = 0.15
    WALL_DETECT = 0.55
    WALL_CLOSE  = 0.25
    MLINE_TOL  = 0.20
    CLOSER_EPS = 0.20
    MIN_TRAVEL = 1.50

    def __init__(self):
        self.left_dist       = 999999.9
        self.leftfront_dist  = 999999.9
        self.front_dist      = 999999.9
        self.rightfront_dist = 999999.9
        self.right_dist      = 999999.9

        self.current_x   = 0.0
        self.current_y   = 0.0
        self.current_yaw = 0.0

        self.goal_x   = 0.0
        self.goal_y   = 0.0
        self.hit_x    = 0.0
        self.hit_y    = 0.0
        self.hit_dist = 0.0
        self.slope_m  = 0.0
        self.intcpt_b = 0.0

        self.active = False

        self.pub = rospy.Publisher(
            '/group11Bot/cmd_vel', Twist, queue_size=1)
        rospy.Subscriber(
            '/group11Bot/laser/scan', LaserScan, self._laser_cb)
        rospy.Subscriber(
            '/group11Bot/odom', Odometry, self._odom_cb)
        self.rate = rospy.Rate(20)
        rospy.loginfo('[FW] Ready')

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

    def _odom_cb(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        _, _, self.current_yaw = euler_from_quaternion(
            [q.x, q.y, q.z, q.w])

    def set_goal(self, x, y):
        self.goal_x = x
        self.goal_y = y

    def set_mline(self, slope, intercept, hx, hy, hdist):
        self.slope_m  = slope
        self.intcpt_b = intercept
        self.hit_x    = hx
        self.hit_y    = hy
        self.hit_dist = hdist

    def _dist_goal(self):
        return math.hypot(
            self.goal_x - self.current_x,
            self.goal_y - self.current_y)

    def _dist_mline(self):
        return abs(
            self.slope_m * self.current_x
            - self.current_y
            + self.intcpt_b
        ) / math.sqrt(self.slope_m ** 2 + 1.0)

    def _dist_from_hit(self):
        return math.hypot(
            self.current_x - self.hit_x,
            self.current_y - self.hit_y)

    def _should_leave(self):
        if self._dist_from_hit() < self.MIN_TRAVEL:
            return False
        if self._dist_mline() > self.MLINE_TOL:
            return False
        diff = self.hit_dist - self._dist_goal()
        if diff < self.CLOSER_EPS:
            return False
        rospy.loginfo(
            '[FW] LEAVE: d_line=%.3f hit_d=%.2f '
            'now_d=%.2f diff=%.2f',
            self._dist_mline(),
            self.hit_dist,
            self._dist_goal(),
            diff)
        return True

    def _stop(self):
        self.pub.publish(Twist())

    def follow_wall(self):
        self.active = True
        start = rospy.Time.now().to_sec()
        rospy.loginfo(
            '[FW] Start hit=(%.2f,%.2f) '
            'hit_d=%.2f m=%.3f b=%.3f',
            self.hit_x, self.hit_y,
            self.hit_dist,
            self.slope_m, self.intcpt_b)

        while not rospy.is_shutdown() and self.active:

            t = rospy.Time.now().to_sec() - start

            if self._should_leave():
                self._stop()
                return True

            if t > 120.0:
                rospy.logwarn('[FW] Timeout 120s -> GTG')
                self._stop()
                return True

            rospy.loginfo_throttle(
                5.0,
                '[FW] t=%.0fs d_line=%.3f '
                'd_hit=%.2f d_goal=%.2f',
                t,
                self._dist_mline(),
                self._dist_from_hit(),
                self._dist_goal())

            msg = Twist()
            d  = self.WALL_DETECT
            dc = self.WALL_CLOSE
            lf = self.leftfront_dist
            f  = self.front_dist
            rf = self.rightfront_dist

            if lf > d and f > d and rf > d:
                msg.linear.x  = self.FWD_SPEED
                msg.angular.z = -self.TURN_SLOW

            elif lf > d and f < d and rf > d:
                msg.angular.z = self.TURN_FAST

            elif lf > d and f > d and rf < d:
                if self.right_dist < dc:
                    msg.linear.x  = self.FWD_SPEED
                    msg.angular.z = self.TURN_FAST
                else:
                    msg.linear.x = self.FWD_SPEED

            elif lf < d and f > d and rf > d:
                msg.linear.x  = self.FWD_SPEED
                msg.angular.z = -self.TURN_SLOW

            elif lf > d and f < d and rf < d:
                msg.angular.z = self.TURN_FAST

            elif lf < d and f < d and rf > d:
                msg.angular.z = self.TURN_FAST

            elif lf < d and f < d and rf < d:
                msg.angular.z = self.TURN_FAST

            elif lf < d and f > d and rf < d:
                msg.linear.x  = self.FWD_SPEED
                msg.angular.z = -self.TURN_SLOW

            else:
                msg.linear.x = self.FWD_SPEED

            self.pub.publish(msg)
            self.rate.sleep()

        self._stop()
        return False

    def stop(self):
        self.active = False
        self._stop()