from px4_msgs.msg import VehicleStatus as Status
from px4_flight_adapter.topics import VEHICLE_STATUS_TOPIC
node.create_subscription(Status, VEHICLE_STATUS_TOPIC, record, qos)
