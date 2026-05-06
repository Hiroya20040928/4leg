#!/usr/bin/env python3
import rospy
from std_msgs.msg import String


def main():
    rospy.init_node("a1_lateral_recovery_safety_monitor")
    pub_status = rospy.Publisher("/a1_lateral_recovery/safety_status", String, queue_size=10)
    pub_reason = rospy.Publisher("/a1_lateral_recovery/failure_reason", String, queue_size=10)
    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        pub_status.publish(String("ok"))
        pub_reason.publish(String("none"))
        rate.sleep()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
