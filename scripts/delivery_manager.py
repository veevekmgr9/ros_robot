#!/usr/bin/env python3
import rospy
from com760cw2_group11.srv import StartBug2
from std_msgs.msg import String

class DeliveryManager:
    def __init__(self):
        rospy.init_node('delivery_manager')
        self.delivery_points = [(2.0,1.0), (4.0,3.0), (1.0,4.0)]
        self.status_sub = rospy.Subscriber('/group11Bot/status', String, self.status_cb)
        self.current = 0
        self.send_next_goal()

    def status_cb(self, msg):
        if msg.data == 'DELIVERED':
            self.current += 1
            self.send_next_goal()

    def send_next_goal(self):
        if self.current >= len(self.delivery_points):
            rospy.loginfo("All deliveries completed.")
            return
        rospy.wait_for_service('/group11Bot/start_bug2')
        try:
            goal_x, goal_y = self.delivery_points[self.current]
            start_delivery = rospy.ServiceProxy('/group11Bot/start_bug2', StartBug2)
            resp = start_delivery(goal_x, goal_y)
            rospy.loginfo(resp.message)
        except rospy.ServiceException as e:
            rospy.logerr(f"Service call failed: {e}")

if __name__ == "__main__":
    DeliveryManager()
    rospy.spin()
