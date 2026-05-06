#!/usr/bin/env python3
import rospy
from std_msgs.msg import Float64


class MarginGateNode:
    def __init__(self):
        self.phase = 0.0
        self.estimated_impulse = 0.0
        self.jmax_default = rospy.get_param("~jmax_default", 5.0)
        self.eps_model_default = rospy.get_param("~eps_model_default", 0.7)
        self.delta_on = rospy.get_param("~delta_on", 0.6)
        self.delta_off = rospy.get_param("~delta_off", 0.84)
        self.pub_m = rospy.Publisher("/a1_lateral_recovery/capture_margin", Float64, queue_size=10)
        self.pub_r = rospy.Publisher("/a1_lateral_recovery/robust_margin", Float64, queue_size=10)
        self.pub_alpha = rospy.Publisher("/a1_lateral_recovery/lateralization_alpha", Float64, queue_size=10)
        rospy.Subscriber("/a1_lateral_recovery/estimated_phase", Float64, self.on_phase)
        rospy.Subscriber("/a1_lateral_recovery/estimated_impulse", Float64, self.on_impulse)

    def on_phase(self, msg):
        self.phase = msg.data

    def on_impulse(self, msg):
        self.estimated_impulse = msg.data

    def spin(self):
        rate = rospy.Rate(20)
        while not rospy.is_shutdown():
            m_cap = self.jmax_default - abs(self.estimated_impulse)
            m_rob = m_cap - self.eps_model_default
            if m_rob <= self.delta_on:
                alpha = 1.0
            elif m_rob >= self.delta_off:
                alpha = 0.0
            else:
                alpha = (self.delta_off - m_rob) / (self.delta_off - self.delta_on)
            self.pub_m.publish(Float64(m_cap))
            self.pub_r.publish(Float64(m_rob))
            self.pub_alpha.publish(Float64(max(0.0, min(1.0, alpha))))
            rate.sleep()


def main():
    rospy.init_node("a1_lateral_recovery_margin_gate")
    MarginGateNode().spin()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
