from px4_msgs.msg import VehicleCommand, OffboardControlMode
node.create_subscription(VehicleCommand, topic, record, qos)
publisher = node.create_publisher(VehicleCommand, topic, qos)
publisher.publish(VehicleCommand())
