#!/usr/bin/env python3
"""
Usage:
  rosrun com760cw2_group11 bug2_server.py go_to_warehouse
  rosrun com760cw2_group11 bug2_server.py deliver_a
  rosrun com760cw2_group11 bug2_server.py deliver_b
  rosrun com760cw2_group11 bug2_server.py deliver_e
  rosrun com760cw2_group11 bug2_server.py deliver_h
  rosrun com760cw2_group11 bug2_server.py stop
  rosrun com760cw2_group11 bug2_server.py set_goal 8.0 -10.0
"""
import sys
import rospy
from com760cw2_group11.srv import TriggerBug


def call(cmd, gx=0.0, gy=0.0):
    rospy.wait_for_service(
        '/group11Bot/trigger_bug', timeout=15.0)
    try:
        prx  = rospy.ServiceProxy(
            '/group11Bot/trigger_bug', TriggerBug)
        resp = prx(command=cmd, goal_x=gx, goal_y=gy)
        rospy.loginfo(
            '[client] %s -> %s "%s"',
            cmd, resp.success, resp.message)
        return resp.success
    except rospy.ServiceException as e:
        rospy.logerr('[client] %s', e)
        return False


if __name__ == '__main__':
    rospy.init_node('bug2_client', anonymous=True)

    if len(sys.argv) < 2:
        print('Commands:')
        print('  go_to_warehouse')
        print('  deliver_a | deliver_b')
        print('  deliver_e | deliver_h')
        print('  stop')
        print('  set_goal <x> <y>')
        sys.exit(0)

    cmd = sys.argv[1].lower()

    if cmd == 'set_goal':
        gx = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
        gy = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
        if call('set_goal', gx, gy):
            rospy.sleep(0.3)
            call('go_to_goal')
    else:
        call(cmd)

    rospy.loginfo(
        'Monitor: rostopic echo /group11Bot/bug_status')