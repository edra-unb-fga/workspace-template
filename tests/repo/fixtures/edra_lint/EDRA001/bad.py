from px4_msgs.msg import VehicleStatus, OffboardControlMode
node.create_subscription(VehicleStatus, topic, record, qos)
publisher = node.create_publisher(VehicleStatus, topic, qos)
publisher.publish(VehicleStatus())
