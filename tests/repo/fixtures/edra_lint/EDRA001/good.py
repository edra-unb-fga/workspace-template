from px4_msgs.msg import VehicleCommand as Command
from px4_flight_adapter.topics import VEHICLE_COMMAND_TOPIC
node.create_subscription(Command, VEHICLE_COMMAND_TOPIC, record, qos)
