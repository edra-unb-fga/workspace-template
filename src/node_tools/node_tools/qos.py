"""Core endpoint profiles. An integer means reliable, volatile, keep the last N."""

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

# /flight and /mission. A verifier wants the latest sample, a pose history needs every update.
FLIGHT = 10
FLIGHT_HISTORY = 50
VERIFY = 1
MISSION_STATE_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
TF = 100
STATIC_TF = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)

# The adapter must not evict an order to land or cancel. A backlog delays ticks and stops the
# heartbeat, so PX4 lands. The sender still has its own queue for answers (docs/flight-node.md).
ORDERS = QoSProfile(history=HistoryPolicy.KEEP_ALL)
TO_PX4 = 10
FROM_PX4 = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
SENSOR = qos_profile_sensor_data  # cameras, detection relay and telemetry probes

# /camera, /perception, /diagnostics and /targets
OBSERVATIONS = 10
MAP_INPUT = 50
# Create only after discovery so BEST_AVAILABLE negotiates reliable with the bridge and
# still accepts a best-effort hardware driver. Evaluation buffers images through Python pauses.
CAMERA_INFO_QOS = QoSProfile(depth=128, reliability=ReliabilityPolicy.BEST_AVAILABLE)
CAMERA_IMAGE_EVAL_QOS = QoSProfile(depth=32, reliability=ReliabilityPolicy.BEST_EFFORT)

# Recording and measurements
RECORD = 100
BENCHMARK = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
