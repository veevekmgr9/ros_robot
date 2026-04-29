#!/usr/bin/env python3

import rospy
import math
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion
from std_msgs.msg import String
from com760cw2_group11.srv import StartBug2, StartBug2Response

class Bug2DeliveryRobot:
    def __init__(self):
        rospy.init_node("bug2_delivery_robot_node")

        # Publishers
        self.cmd_pub = rospy.Publisher("/group11Bot/cmd_vel", Twist, queue_size=10)
        self.status_pub = rospy.Publisher("/group11Bot/status", String, queue_size=10)

        # Subscribers
        rospy.Subscriber("/group11Bot/laser/scan", LaserScan, self.scan_cb)
        rospy.Subscriber("/odom", Odometry, self.odom_cb)

        # Service
        self.service = rospy.Service("/group11Bot/start_bug2", StartBug2, self.start_cb)

        # Robot state
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.front = 10.0
        self.left = 10.0
        self.right = 10.0

        # Goal
        self.goal_x = 0.0
        self.goal_y = 0.0
        self.start_x = 0.0
        self.start_y = 0.0

        # Bug2 states
        self.active = False
        self.state = "IDLE"  # IDLE, GO_TO_GOAL, FOLLOW_WALL, DONE
        self.hit_x = None
        self.hit_y = None

        self.rate = rospy.Rate(10)

    # Odometry callback
    def odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        _, _, self.yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])

    # Laser scan callback
    def scan_cb(self, msg):
        ranges = [r if not math.isinf(r) else msg.range_max for r in msg.ranges]
        n = len(ranges)

        def sector(a_deg, b_deg):
            ia = int((a_deg + 180) / 360.0 * n)
            ib = int((b_deg + 180) / 360.0 * n)
            return min(ranges[max(0, ia):min(n, ib)] or [msg.range_max])

        self.front = sector(-20, 20)
        self.left = sector(60, 110)
        self.right = sector(-110, -60)

    # Service callback to start Bug2 to a goal
    def start_cb(self, req):
        self.goal_x = req.target_x
        self.goal_y = req.target_y
        self.start_x = self.x
        self.start_y = self.y
        self.hit_x = None
        self.hit_y = None
        self.active = True
        self.state = "GO_TO_GOAL"
        rospy.loginfo(f"Bug2 started towards ({self.goal_x}, {self.goal_y})")
        return StartBug2Response(True, "Bug2 delivery navigation started.")

    # Normalize angles to [-pi, pi]
    def normalize(self, angle):
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle

    # Distance to goal
    def distance_to_goal(self):
        return math.hypot(self.goal_x - self.x, self.goal_y - self.y)

    # Distance from current position to M-line
    def distance_to_mline(self):
        x1, y1, x2, y2 = self.start_x, self.start_y, self.goal_x, self.goal_y
        den = math.hypot(x2 - x1, y2 - y1)
        if den < 0.001:
            return 0.0
        return abs((y2 - y1) * self.x - (x2 - x1) * self.y + x2*y1 - y2*x1) / den

    # Go to goal (Bug2)
    def go_to_goal(self):
        cmd = Twist()
        desired = math.atan2(self.goal_y - self.y, self.goal_x - self.x)
        err = self.normalize(desired - self.yaw)
        cmd.angular.z = max(min(1.2 * err, 0.8), -0.8)
        cmd.linear.x = 0.25 if abs(err) < 0.35 else 0.05
        return cmd

    # Follow wall (right-hand)
    def follow_wall(self):
        cmd = Twist()
        desired_dist = 0.55
        cmd.linear.x = 0.16
        if self.front < 0.45:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.65
        else:
            error = desired_dist - self.right
            cmd.angular.z = max(min(error, 0.55), -0.55)
        return cmd

    # Stop robot
    def stop_robot(self):
        self.cmd_pub.publish(Twist())

    # Main loop
    def spin(self):
        while not rospy.is_shutdown():
            if not self.active:
                self.status_pub.publish("IDLE")
                self.stop_robot()
            elif self.distance_to_goal() < 0.25:
                rospy.loginfo("Delivery goal reached.")
                self.state = "DONE"
                self.active = False
                self.status_pub.publish("DELIVERED")
                self.stop_robot()
            elif self.state == "GO_TO_GOAL":
                self.status_pub.publish("MOVING")
                if self.front < 0.55:
                    self.hit_x, self.hit_y = self.x, self.y
                    self.state = "FOLLOW_WALL"
                    rospy.loginfo("Obstacle detected. Switching to wall following.")
                self.cmd_pub.publish(self.go_to_goal())
            elif self.state == "FOLLOW_WALL":
                hit_dist = math.hypot(self.x - self.hit_x, self.y - self.hit_y) if self.hit_x else 1.0
                if self.distance_to_mline() < 0.12 and hit_dist > 0.7:
                    rospy.loginfo("M-line reached again. Switching to goal movement.")
                    self.state = "GO_TO_GOAL"
                self.status_pub.publish("MOVING")
                self.cmd_pub.publish(self.follow_wall())
            elif self.state == "DONE":
                self.stop_robot()
                self.status_pub.publish("DELIVERED")
            self.rate.sleep()


if __name__ == "__main__":
    robot = Bug2DeliveryRobot()
    robot.spin()
