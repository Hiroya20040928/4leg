#!/usr/bin/env python3
import rospy
from std_msgs.msg import Float64, String


def main():
    rospy.init_node("a1_lateral_recovery_phase_estimator")
    pub_phase = rospy.Publisher("/a1_lateral_recovery/estimated_phase", Float64, queue_size=10)
    pub_event = rospy.Publisher("/a1_lateral_recovery/phase_event", String, queue_size=10)
    freq = rospy.get_param("~nominal_trot_frequency", 2.0)
    start = rospy.Time.now()
    rate = rospy.Rate(50)
    last_half = -1
    while not rospy.is_shutdown():
        t = (rospy.Time.now() - start).to_sec()
        sigma = (t * freq) % 1.0
        pub_phase.publish(Float64(sigma))
        half = int(sigma >= 0.5)
        if half != last_half:
            pub_event.publish(String("diagonal_pair_switch"))
            last_half = half
        rate.sleep()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
