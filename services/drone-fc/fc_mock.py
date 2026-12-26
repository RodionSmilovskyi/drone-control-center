import logging

class FCMock:
    """Mock provider for the flight controller that logs RC commands instead of sending them."""
    def __init__(self):
        logging.info("FCMock initialized.")

    def send_rc(self, rc_commands: list):
        """Mock sending RC commands."""
        # Optional: Add debug logging if needed, but keep it quiet for 100Hz loop
        pass

    def send_sensors(self, altitude_m: float, raw_dx: float, raw_dy: float, opflow_healthy: bool = True):
        """No-op mock sensor forwarding for WSL mode."""
        pass

    def read_battery(self) -> float:
        """Returns a simulated healthy 4S pack voltage for WSL mode."""
        return 15.8
