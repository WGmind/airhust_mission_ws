#!/usr/bin/env python3
# 把 Gazebo 世界系接到 mavros 的 map 系上。
#
# 为什么需要它：
#   雷达插件发布的 laser_livox 父帧写成了 iris::iris::livox_mid360::link，
#   这个父帧实际上就是 Gazebo 的世界原点，而 mavros 的 map 系原点在飞机出生点。
#   两者之间没有变换，导致 TF 树断裂，lookupTransform("map","laser_livox") 永远失败。
#
# 出生点在 mission.launch 里由 x/y/z 参数给出，这里用同名私有参数读进来。
import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped

rospy.init_node('map_to_gazebo_world')

spawn_x = rospy.get_param('~spawn_x', -9.5)
spawn_y = rospy.get_param('~spawn_y', -4.0)
spawn_z = rospy.get_param('~spawn_z', 0.1)

t = TransformStamped()
t.header.stamp = rospy.Time.now()
t.header.frame_id = 'map'
t.child_frame_id = 'iris::iris::livox_mid360::link'

# 雷达插件发布的消息帧是 laser_livox（传感器名），而 Gazebo 只给了
# 上面这个 link 的名字。补一条 link -> laser_livox 的单位变换，
# 否则 perception_node 的 lookupTransform("map", "laser_livox") 永远是断的。

t.transform.translation.x = -spawn_x
t.transform.translation.y = -spawn_y
t.transform.translation.z = -spawn_z
t.transform.rotation.w = 1.0

t_laser = TransformStamped()
t_laser.header.stamp = t.header.stamp
t_laser.header.frame_id = t.child_frame_id
t_laser.child_frame_id = 'laser_livox'
t_laser.transform.rotation.w = 1.0

broadcaster = tf2_ros.StaticTransformBroadcaster()
broadcaster.sendTransform([t, t_laser])
rospy.loginfo('static TF map -> gazebo world: (%.2f, %.2f, %.2f)',
              -spawn_x, -spawn_y, -spawn_z)
rospy.spin()
