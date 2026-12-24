#!/usr/bin/env python3
"""Write /dvl_local_pose (DVL odometry in the body frame of TURTLMap, published by turtlmap_node) to a text file:
stamp x y z qw qx qy qz, the same columns as the trajectory file of the save_graph service."""
import sys

import rospy
from geometry_msgs.msg import PoseStamped


def main():
    rospy.init_node("record_dvl_odometry")
    with open(sys.argv[1], "w") as out:
        def callback(msg):
            p, q = msg.pose.position, msg.pose.orientation
            values = (p.x, p.y, p.z, q.w, q.x, q.y, q.z)
            out.write("%.6f " % msg.header.stamp.to_sec() + " ".join("%.9f" % v for v in values) + "\n")
            out.flush()

        rospy.Subscriber("dvl_local_pose", PoseStamped, callback, queue_size=1000)
        rospy.spin()


if __name__ == "__main__":
    main()
