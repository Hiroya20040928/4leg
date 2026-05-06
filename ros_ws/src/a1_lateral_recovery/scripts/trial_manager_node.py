#!/usr/bin/env python3
import csv
import os
from datetime import datetime

import rospy
from std_msgs.msg import String


def main():
    rospy.init_node("a1_lateral_recovery_trial_manager")
    log_dir = rospy.get_param("/a1_lateral_recovery/log_dir", "results/stage_b_quick")
    os.makedirs(log_dir, exist_ok=True)
    log_path = os.path.join(log_dir, "dryrun_status.csv")
    pub_status = rospy.Publisher("/a1_lateral_recovery/trial_status", String, queue_size=10)
    with open(log_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=["timestamp", "trial_status", "notes"])
        writer.writeheader()
        writer.writerow(
            {
                "timestamp": datetime.utcnow().isoformat(),
                "trial_status": "dry_run_ready",
                "notes": "simulation-only; no hardware communication",
            }
        )
    rate = rospy.Rate(2)
    while not rospy.is_shutdown():
        pub_status.publish(String("dry_run_ready"))
        rate.sleep()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
