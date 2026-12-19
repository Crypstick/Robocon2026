"""ODrive settings for the four drive motors: the single place to change them.

odrive_setup.py writes these to the ODrives (and calibrates them); esp32_controller_armSeqTest.py reads the spinout
thresholds and current limits from here to draw them on the motor power plots.

ODRIVE_CONFIG is pasted straight from the ODrive GUI's "odrivetool" config export (the `odrv = odrv0` line and the
node_id line may stay; node ids come from NODE_BY_SERIAL / the ODrive's current id instead). NODE_CONFIG adds or
overrides lines for one ODrive, in the same format. A value of None in NODE_CONFIG would be invalid; to leave a
setting as it is on the ODrive, leave its line out.
"""

ODRIVE_CONFIG = """
odrv = odrv0
odrv.config.dc_bus_overvoltage_trip_level = 18
odrv.config.dc_bus_undervoltage_trip_level = 12
odrv.config.dc_max_positive_current = 100
odrv.config.dc_max_negative_current = -5
odrv.config.brake_resistor0.enable = True
odrv.config.brake_resistor0.resistance = 2
odrv.axis0.config.motor.motor_type = MotorType.PMSM_CURRENT_CONTROL
odrv.axis0.config.motor.pole_pairs = 7
odrv.axis0.config.motor.torque_constant = 0.030629629629629628
odrv.axis0.config.motor.current_soft_max = 65
odrv.axis0.config.motor.current_hard_max = 85
odrv.axis0.config.motor.calibration_current = 20
odrv.axis0.config.motor.resistance_calib_max_voltage = 1.5
odrv.axis0.config.calibration_lockin.current = 33
odrv.axis0.motor.motor_thermistor.config.enabled = False
odrv.axis0.controller.config.control_mode = ControlMode.VELOCITY_CONTROL
odrv.axis0.controller.config.input_mode = InputMode.PASSTHROUGH
odrv.axis0.controller.config.vel_limit = 40
odrv.axis0.controller.config.vel_limit_tolerance = 1.25
odrv.axis0.config.torque_soft_min = -math.inf
odrv.axis0.config.torque_soft_max = math.inf
odrv.can.config.protocol = Protocol.SIMPLE
odrv.can.config.baud_rate = 250000
odrv.axis0.config.can.node_id = 3
odrv.axis0.config.can.heartbeat_msg_rate_ms = 100
odrv.axis0.config.can.encoder_msg_rate_ms = 10
odrv.axis0.config.can.iq_msg_rate_ms = 0
odrv.axis0.config.can.torques_msg_rate_ms = 0
odrv.axis0.config.can.error_msg_rate_ms = 0
odrv.axis0.config.can.temperature_msg_rate_ms = 1000
odrv.axis0.config.can.bus_voltage_msg_rate_ms = 1000
odrv.axis0.config.enable_watchdog = True
odrv.axis0.config.watchdog_timeout = 1
odrv.axis0.config.load_encoder = EncoderId.RS485_ENCODER0
odrv.axis0.config.commutation_encoder = EncoderId.RS485_ENCODER0
odrv.rs485_encoder_group0.config.mode = Rs485EncoderMode.CUI_AMT21_EVENT_DRIVEN
odrv.config.enable_uart_a = False
"""

# Per-ODrive lines (same format), keyed by CAN node id. Spinout thresholds in watts, e.g.
#   odrv.axis0.controller.config.spinout_electrical_power_threshold = 100
#   odrv.axis0.controller.config.spinout_mechanical_power_threshold = -100
# `odrive_setup.py --report` prints each ODrive's current values in this format, ready to paste.
NODE_CONFIG = {
    1: """
""",
    2: """
""",
    3: """
""",
    4: """
""",
}

NODE_NAMES = {1: "TRodrv1", 2: "TLodrv2", 3: "BLodrv3", 4: "BRodrv4"}

# Serial number (as odrive_setup.py prints it) -> CAN node id. Only needed for a new or erased ODrive, whose node id
# is not set yet; an ODrive not listed here keeps the node id it already has.
NODE_BY_SERIAL = {
}

NODE_ID_PATH = "axis0.config.can.node_id"
SPINOUT_ELECTRICAL_POWER_THRESHOLD_PATH = "axis0.controller.config.spinout_electrical_power_threshold"
SPINOUT_MECHANICAL_POWER_THRESHOLD_PATH = "axis0.controller.config.spinout_mechanical_power_threshold"
CURRENT_SOFT_MAX_PATH = "axis0.config.motor.current_soft_max"
CURRENT_HARD_MAX_PATH = "axis0.config.motor.current_hard_max"


def config_lines(text):
    """[(path, value source)] from odrivetool-style lines; skips blanks, comments and `odrv = odrv0`."""
    lines = []
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line or "=" not in line:
            continue
        path, value = (part.strip() for part in line.split("=", 1))
        if not path.startswith("odrv."):
            continue
        lines.append((path[len("odrv."):], value))
    return lines


def node_config(node):
    """{path: value source} for one ODrive: ODRIVE_CONFIG with NODE_CONFIG[node] on top, node_id excluded."""
    settings = dict(config_lines(ODRIVE_CONFIG))
    settings.update(config_lines(NODE_CONFIG.get(node, "")))
    settings.pop(NODE_ID_PATH, None)
    return settings


def node_number(node, path):
    """A numeric setting of one ODrive as configured here, or None when this file leaves it to the ODrive."""
    source = node_config(node).get(path)
    if source is None:
        return None
    return float(source.replace("math.inf", "inf"))
