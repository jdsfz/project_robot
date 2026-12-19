import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
rclpy.init()
n = Node('image_relay', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
pub = n.create_publisher(Image, '/camera/image_relay', qos_profile_sensor_data)
n.create_subscription(Image, '/camera/image_raw', pub.publish, qos_profile_sensor_data)
rclpy.spin(n)
