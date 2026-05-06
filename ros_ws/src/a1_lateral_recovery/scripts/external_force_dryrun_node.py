#!/usr/bin/env python3
import rospy
from std_msgs.msg import Float64, String


def main():
    rospy.init_node("a1_lateral_recovery_external_force_dryrun")
    dry_run = rospy.get_param("/a1_lateral_recovery/dry_run", True)
    pub_impulse = rospy.Publisher("/a1_lateral_recovery/estimated_impulse", Float64, queue_size=10)
    pub_debug = rospy.Publisher("/a1_lateral_recovery/debug_state", String, queue_size=10)
    rate = rospy.Rate(5)
    while not rospy.is_shutdown():
        pub_impulse.publish(Float64(0.0))
        pub_debug.publish(String("external_force_interface=dry_run_only" if dry_run else "simulation_force_interface_requested"))
        rate.sleep()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
