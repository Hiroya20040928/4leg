#!/usr/bin/env python3
import rospy
from std_msgs.msg import Float64, String


def main():
    rospy.init_node("a1_lateral_recovery_controller")
    dry_run = rospy.get_param("/a1_lateral_recovery/dry_run", True)
    controller_type = rospy.get_param("/a1_lateral_recovery/controller_type", "conditional")
    if not dry_run:
        rospy.logwarn("dry_run=false requested, but this package has no hardware sender.")
    pub_type = rospy.Publisher("/a1_lateral_recovery/controller_type", String, queue_size=10, latch=True)
    pub_alpha = rospy.Publisher("/a1_lateral_recovery/lateralization_alpha", Float64, queue_size=10)
    rate = rospy.Rate(20)
    alpha = 0.0 if controller_type == "symmetric" else (1.0 if controller_type == "always_asymmetric" else 0.5)
    while not rospy.is_shutdown():
        pub_type.publish(String(controller_type))
        pub_alpha.publish(Float64(alpha))
        rate.sleep()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
