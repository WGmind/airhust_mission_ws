#!/usr/bin/env python3
"""二维码识别节点（骨架）"""
import rospy
from mission_msgs.msg import QrResult


def main():
    rospy.init_node("qr_node")
    pub = rospy.Publisher("/qr_result", QrResult, queue_size=10)
    rate = rospy.Rate(2)
    rospy.loginfo("qr_node ready（骨架，等待实现）")

    while not rospy.is_shutdown():
        # TODO: 订阅相机 / 仿真图片，解码二维码，发布 /qr_result
        rate.sleep()


if __name__ == "__main__":
    main()
