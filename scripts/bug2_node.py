#!/usr/bin/env python3
import rospy
import math
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion
from com760cw2_group11.srv import StartBug2, StartBug2Response # FIXED: Correct service name

class Bug2Algorithm:
    def __init__(self):
        rospy.init_node('bug2_controller')
        
        # Publishers and Subscribers using your URDF's custom topics
        self.cmd_pub = rospy.Publisher('/group11Bot/cmd_vel', Twist, queue_size=10)
        rospy.Subscriber('/group11Bot/laser/scan', LaserScan, self.laser_callback)
        rospy.Subscriber('/odom', Odometry, self.odom_callback)
        
        # Service Server
        self.srv = rospy.Service('StartBug2', StartBug2, self.handle_trigger_bug) # FIXED: Correct service name

        # Robot State variables
        self.active = False
        self.state = 'GO_TO_GOAL' # States: GO_TO_GOAL, FOLLOW_WALL
        self.position = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        self.goal = {'x': 0.0, 'y': 0.0}
        self.start_pos = {'x': 0.0, 'y': 0.0}
        self.regions = {'front': 10.0, 'right': 10.0, 'left': 10.0}
        
        self.hit_point = {'x': 0.0, 'y': 0.0}
        self.distance_to_goal_at_hit = 0.0

    def handle_trigger_bug(self, req):
        """Callback for the custom service to start the algorithm"""
        if req.start:
            self.goal['x'] = req.target_x
            self.goal['y'] = req.target_y
            self.start_pos['x'] = self.position['x']
            self.start_pos['y'] = self.position['y']
            self.active = True
            self.state = 'GO_TO_GOAL'
            return StartBug2Response(True, f"Bug 2 started. Navigating to ({req.target_x}, {req.target_y})") # FIXED: Correct response name
        return StartBug2Response(False, "Bug 2 deactivated.") # FIXED: Correct response name

    def odom_callback(self, msg):
        """Update robot's current position and orientation"""
        self.position['x'] = msg.pose.pose.position.x
        self.position['y'] = msg.pose.pose.position.y
        orientation_q = msg.pose.pose.orientation
        orientation_list = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
        (roll, pitch, yaw) = euler_from_quaternion(orientation_list)
        self.position['yaw'] = yaw

    def laser_callback(self, msg):
        """Process LIDAR data into manageable regions"""
        # Note: Your URDF defines 360 samples from -3.14 to 3.14
        ranges = msg.ranges
        self.regions = {
            'right':  min(min(ranges[45:135]), 10),
            'front':  min(min(ranges[135:225]), 10),
            'left':   min(min(ranges[225:315]), 10)
        }

    def calc_distance(self, p1, p2):
        return math.sqrt((p1['x'] - p2['x'])**2 + (p1['y'] - p2['y'])**2)

    def distance_to_m_line(self):
        """Calculates perpendicular distance from current pos to the M-line"""
        num = abs((self.goal['y'] - self.start_pos['y']) * self.position['x'] - 
                  (self.goal['x'] - self.start_pos['x']) * self.position['y'] + 
                  self.goal['x'] * self.start_pos['y'] - self.goal['y'] * self.start_pos['x'])
        den = self.calc_distance(self.start_pos, self.goal)
        if den == 0: return 0
        return num / den

    def go_to_goal(self):
        """Move towards the goal, switch to wall following if obstacle detected"""
        msg = Twist()
        dist_to_goal = self.calc_distance(self.position, self.goal)

        if dist_to_goal < 0.3:
            self.active = False
            rospy.loginfo("Goal Reached!")
            return msg # Stop

        # Obstacle detected in front
        if self.regions['front'] < 0.6:
            self.state = 'FOLLOW_WALL'
            self.hit_point = {'x': self.position['x'], 'y': self.position['y']}
            self.distance_to_goal_at_hit = dist_to_goal
            rospy.loginfo("Obstacle detected! Switching to FOLLOW_WALL")
            return msg # Stop and prepare to follow wall

        # Calculate angle to goal
        desired_yaw = math.atan2(self.goal['y'] - self.position['y'], self.goal['x'] - self.position['x'])
        err_yaw = desired_yaw - self.position['yaw']
        
        # Normalize angle
        err_yaw = math.atan2(math.sin(err_yaw), math.cos(err_yaw))

        # Proportional control for steering
        if abs(err_yaw) > 0.1:
            msg.angular.z = 0.5 if err_yaw > 0 else -0.5
        else:
            msg.linear.x = 0.3
        return msg

    def follow_wall(self):
        """Simple wall following logic, looking for the M-line"""
        msg = Twist()
        
        # Check if we are back on the M-line AND closer to the goal
        dist_to_m_line = self.distance_to_m_line()
        dist_to_goal = self.calc_distance(self.position, self.goal)
        
        # We need to be slightly away from the hit point to prevent immediate triggering
        dist_from_hit = self.calc_distance(self.position, self.hit_point)

        if dist_to_m_line < 0.1 and dist_to_goal < self.distance_to_goal_at_hit and dist_from_hit > 0.3:
            self.state = 'GO_TO_GOAL'
            rospy.loginfo("Found M-Line closer to goal! Switching to GO_TO_GOAL")
            return msg

        # Basic left-wall following logic
        if self.regions['front'] < 0.6:
            # Turn right if obstacle is directly ahead
            msg.angular.z = -0.5
        elif self.regions['left'] < 0.6:
            # Move forward if wall is on the left
            msg.linear.x = 0.3
        else:
            # Turn left to find the wall again if we lost it
            msg.linear.x = 0.1
            msg.angular.z = 0.3

        return msg

    def run(self):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            if self.active:
                if self.state == 'GO_TO_GOAL':
                    twist_msg = self.go_to_goal()
                elif self.state == 'FOLLOW_WALL':
                    twist_msg = self.follow_wall()
                
                self.cmd_pub.publish(twist_msg)
            rate.sleep()

if __name__ == '__main__':
    try:
        bug = Bug2Algorithm()
        bug.run()
    except rospy.ROSInterruptException:
        pass