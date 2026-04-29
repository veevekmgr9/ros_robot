#!/usr/bin/env python3
import sys
import os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import rospy
import math
import threading
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, Point
from sensor_msgs.msg import LaserScan
from tf.transformations import euler_from_quaternion
from com760cw2_group11.msg import BugStatus
from com760cw2_group11.srv import TriggerBug, TriggerBugResponse
from GoToPoint import GoToPoint
from FollowWall import FollowWall

# Road network intersections
ROADS = [
    (-4.5, -4.5), (-4.5,  6.0),
    ( 4.5, -4.5), ( 4.5,  6.0),
    ( 0.0, -4.5), ( 0.0,  6.0),
    (-4.5,  0.0), ( 4.5,  0.0),
]

# Delivery approach points
DEST = {
    'warehouse': (-9.0, -6.0),
    'block_a'  : (-9.0,  8.0),
    'block_b'  : ( 0.0,  8.0),
    'block_e'  : ( 0.0, -1.0),
    'block_h'  : ( 9.0, -6.0),
}


def nearest_road(x, y):
    return min(ROADS,
               key=lambda p: math.hypot(p[0]-x, p[1]-y))


def build_waypoints(sx, sy, gx, gy):
    rs = nearest_road(sx, sy)
    rg = nearest_road(gx, gy)
    dd = math.hypot(gx-sx, gy-sy)
    dv = (math.hypot(rs[0]-sx, rs[1]-sy) +
          math.hypot(gx-rs[0], gy-rs[1]))
    wps = []
    if dv < dd * 1.6:
        wps.append(rs)
        if rg != rs:
            wps.append(rg)
    wps.append((gx, gy))
    return wps


class Bug2:

    def __init__(self):
        rospy.init_node('bug2_node', anonymous=False)

        self.x   = 0.0
        self.y   = 0.0
        self.yaw = 0.0

        self.gx = 0.0
        self.gy = 0.0

        self.mode    = 'idle'
        self.running = False

        self.has_pkg  = False
        self.del_stat = 'idle'

        self.m = 0.0
        self.b = 0.0

        self.hx   = 0.0
        self.hy   = 0.0
        self.hdst = 0.0

        self.wf_count = 0
        self.path_len = 0.0
        self._px      = None
        self._py      = None
        self.min_obs  = 999999.9

        self.gtp = GoToPoint()
        self.fw  = FollowWall()

        self.vel_pub  = rospy.Publisher(
            '/group11Bot/cmd_vel', Twist, queue_size=1)
        self.stat_pub = rospy.Publisher(
            '/group11Bot/bug_status', BugStatus, queue_size=1)

        rospy.Subscriber(
            '/group11Bot/odom', Odometry, self._odom_cb)
        rospy.Subscriber(
            '/group11Bot/laser/scan', LaserScan, self._laser_cb)

        rospy.Service(
            '/group11Bot/trigger_bug',
            TriggerBug, self._svc_cb)

        rospy.Timer(rospy.Duration(0.1), self._pub_status)

        rospy.loginfo('[Bug2] Ready.')
        rospy.loginfo('[Bug2] Commands: go_to_warehouse | '
                      'deliver_a | deliver_b | '
                      'deliver_e | deliver_h | stop')

    def _odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        _, _, self.yaw = euler_from_quaternion(
            [q.x, q.y, q.z, q.w])
        if self._px is not None:
            self.path_len += math.hypot(
                self.x - self._px,
                self.y - self._py)
        self._px = self.x
        self._py = self.y

    def _laser_cb(self, msg):
        v = [r for r in msg.ranges
             if not math.isinf(r) and
             not math.isnan(r) and
             r > msg.range_min]
        self.min_obs = min(v) if v else 999999.9

    def _svc_cb(self, req):
        cmd = req.command.strip().lower()
        rospy.loginfo('[Bug2] cmd="%s"', cmd)

        if cmd == 'stop':
            self.mode    = 'idle'
            self.running = False
            self.gtp.stop()
            self.fw.stop()
            self.vel_pub.publish(Twist())
            return TriggerBugResponse(True, 'Stopped')

        if cmd == 'set_goal':
            self.gx = req.goal_x
            self.gy = req.goal_y
            return TriggerBugResponse(
                True,
                'Goal=(%.2f,%.2f)' % (self.gx, self.gy))

        if self.running:
            return TriggerBugResponse(
                False, 'Busy: ' + self.mode)

        if cmd == 'go_to_warehouse':
            dx, dy = DEST['warehouse']
            self.gx = dx
            self.gy = dy
            self.del_stat = 'going_warehouse'
            self.running  = True
            threading.Thread(
                target=self._pickup_mission,
                daemon=True).start()
            return TriggerBugResponse(
                True,
                'Going WAREHOUSE (%.1f,%.1f)' % (dx, dy))

        elif cmd in ('deliver_a', 'deliver_b',
                     'deliver_e', 'deliver_h'):
            if not self.has_pkg:
                return TriggerBugResponse(
                    False,
                    'No package! go_to_warehouse first.')
            key = cmd.replace('deliver_', 'block_')
            dx, dy = DEST[key]
            self.gx = dx
            self.gy = dy
            self.del_stat = 'delivering'
            self.running  = True
            threading.Thread(
                target=self._dropoff_mission,
                args=(key,),
                daemon=True).start()
            return TriggerBugResponse(
                True,
                'Delivering %s (%.1f,%.1f)' % (key, dx, dy))

        elif cmd == 'go_to_goal':
            self.running = True
            threading.Thread(
                target=self._run_nav,
                daemon=True).start()
            return TriggerBugResponse(True, 'Navigating...')

        return TriggerBugResponse(
            False, 'Unknown: ' + req.command)

    def _pickup_mission(self):
        rospy.loginfo('[Bug2] MISSION: WAREHOUSE')
        ok = self._navigate_wp(self.gx, self.gy)
        if ok:
            rospy.loginfo('[Bug2] AT WAREHOUSE - loading...')
            self._spin(2.5)
            self.has_pkg  = True
            self.del_stat = 'loaded'
            rospy.loginfo(
                '[Bug2] LOADED! Use deliver_a/b/e/h')
        else:
            self.del_stat = 'failed'
        self.running = False

    def _dropoff_mission(self, key):
        rospy.loginfo('[Bug2] MISSION: deliver %s', key)
        ok = self._navigate_wp(self.gx, self.gy)
        if ok:
            rospy.loginfo(
                '[Bug2] AT %s - dropping...', key)
            self._spin(2.5)
            self.has_pkg  = False
            self.del_stat = 'delivered'
            rospy.loginfo(
                '[Bug2] DELIVERED %s path=%.1fm wf=%d',
                key.upper(),
                self.path_len,
                self.wf_count)
        else:
            self.del_stat = 'failed'
        self.running = False

    def _run_nav(self):
        self._navigate_wp(self.gx, self.gy)
        self.running = False

    def _spin(self, secs):
        msg = Twist()
        msg.angular.z = 1.5
        end = rospy.Time.now() + rospy.Duration(secs)
        while rospy.Time.now() < end:
            self.vel_pub.publish(msg)
            rospy.sleep(0.05)
        self.vel_pub.publish(Twist())
        rospy.sleep(0.5)

    def _navigate_wp(self, gx, gy):
        wps = build_waypoints(self.x, self.y, gx, gy)
        rospy.loginfo(
            '[Bug2] Route: %s',
            ' -> '.join(
                ['(%.1f,%.1f)' % w for w in wps]))

        for i, (wpx, wpy) in enumerate(wps):
            is_final = (i == len(wps) - 1)
            name = 'GOAL' if is_final else 'WP%d' % (i+1)
            rospy.loginfo(
                '[Bug2] [%s] -> (%.1f, %.1f)',
                name, wpx, wpy)
            self.gx = wpx
            self.gy = wpy
            ok = self._navigate()
            if ok:
                rospy.loginfo(
                    '[Bug2] [%s] REACHED '
                    'pos=(%.2f,%.2f)',
                    name, self.x, self.y)
                if is_final:
                    return True
            else:
                rospy.logwarn(
                    '[Bug2] [%s] FAILED', name)
                return False
        return False

    def _navigate(self):
        self.mode = 'gtg'
        self._set_mline(
            self.x, self.y, self.gx, self.gy)

        while not rospy.is_shutdown() and self.running:

            if self.mode == 'gtg':
                rospy.loginfo(
                    '[Bug2] GTG d=%.2f', self._dg())
                ok = self.gtp.go_to_point(
                    self.gx, self.gy)

                if ok:
                    rospy.loginfo('[Bug2] GOAL REACHED!')
                    self.mode = 'idle'
                    return True

                self.hx   = self.x
                self.hy   = self.y
                self.hdst = self._dg()
                self.wf_count += 1

                rospy.loginfo(
                    '[Bug2] HIT (%.2f,%.2f) '
                    'd=%.2f WF#%d',
                    self.hx, self.hy,
                    self.hdst, self.wf_count)

                self._set_mline(
                    self.hx, self.hy,
                    self.gx, self.gy)
                self._turn(1.2, 0.8)
                self.mode = 'fw'

            elif self.mode == 'fw':
                rospy.loginfo(
                    '[Bug2] FW #%d', self.wf_count)
                self.fw.set_goal(self.gx, self.gy)
                self.fw.set_mline(
                    self.m, self.b,
                    self.hx, self.hy, self.hdst)
                ok = self.fw.follow_wall()

                if ok:
                    rospy.loginfo(
                        '[Bug2] Left wall -> GTG')
                    self._set_mline(
                        self.x, self.y,
                        self.gx, self.gy)
                    self.gtp.active = False
                    self.mode = 'gtg'
                else:
                    self.mode = 'idle'
                    return False

            elif self.mode == 'idle':
                return False

        self.vel_pub.publish(Twist())
        return False

    def _dg(self):
        return math.hypot(
            self.gx - self.x,
            self.gy - self.y)

    def _set_mline(self, x1, y1, x2, y2):
        dx = (x2 - x1)
        if abs(dx) < 1e-4:
            dx = 1e-4 if x2 >= x1 else -1e-4
        self.m = (y2 - y1) / dx
        self.b = y1 - self.m * x1
        rospy.loginfo(
            '[Bug2] M-line (%.2f,%.2f)->'
            '(%.2f,%.2f) m=%.3f b=%.3f',
            x1, y1, x2, y2, self.m, self.b)

    def _turn(self, speed, duration):
        msg = Twist()
        msg.angular.z = speed
        end = rospy.Time.now() + rospy.Duration(duration)
        while rospy.Time.now() < end:
            self.vel_pub.publish(msg)
            rospy.sleep(0.05)
        self.vel_pub.publish(Twist())

    def _pub_status(self, _=None):
        s = BugStatus()
        s.header.stamp    = rospy.Time.now()
        s.header.frame_id = 'odom'
        s.state = (self.mode + ' | ' + self.del_stat +
                   (' [PKG]' if self.has_pkg else ''))
        s.dist_to_goal      = self._dg()
        s.min_obstacle_dist = (
            self.min_obs
            if self.min_obs != 999999.9
            else -1.0)
        s.wall_follow_count = self.wf_count
        s.path_length       = self.path_len
        p = Point()
        p.x = self.x
        p.y = self.y
        s.robot_position = p
        dn = math.sqrt(self.m ** 2 + 1.0)
        s.dist_to_mline = (
            abs(self.m * self.x - self.y + self.b) / dn
            if dn > 1e-6 else 0.0)
        self.stat_pub.publish(s)


if __name__ == '__main__':
    try:
        Bug2()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass