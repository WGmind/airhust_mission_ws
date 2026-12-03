#!/usr/bin/env python3
import rospy
import struct
from sensor_msgs.msg import PointCloud2, PointField

def make_cloud():
    msg = PointCloud2()
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id = "world"
    msg.height = 1
    # 造 100 个点，x∈[9,11], y∈[-5,-4], z∈[0.8,1.6]，模拟环
    points = []
    for i in range(100):
        x = 10.0
        y = -5.0 + i * 0.01
        z = 0.8 + i * 0.008
        points.append(struct.pack('fff', x, y, z))
    msg.width = len(points)
    msg.fields = [
        PointField('x', 0, PointField.FLOAT32, 1),
        PointField('y', 4, PointField.FLOAT32, 1),
        PointField('z', 8, PointField.FLOAT32, 1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * msg.width
    msg.is_dense = True
    msg.data = b''.join(points)
    return msg

rospy.init_node('fake_cloud')
pub = rospy.Publisher('/cloud_registered', PointCloud2, queue_size=1, latch=True)
pub.publish(make_cloud())
rospy.loginfo("published fake cloud")
rospy.spin()
