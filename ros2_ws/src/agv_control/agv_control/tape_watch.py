"""Debounce the MTS160's tape_detected flag for logging (no ROS)."""


class TapeWatch:
    """Report a change between tape and no tape once it has lasted `hold` messages.

    A weak signal near the tape's edge can flip tape_detected many times a second; this
    only decides what gets logged, never how the robot steers.
    """

    def __init__(self, hold=10):
        self.hold = hold
        self.state = None          # last reported state; None before the first report
        self.count = 0             # messages in a row that disagree with it

    def update(self, detected):
        """Return the new state (True/False) when a change is confirmed, otherwise None."""
        detected = bool(detected)
        if detected == self.state:
            self.count = 0
            return None
        self.count += 1
        if self.count < self.hold:
            return None
        self.state = detected
        self.count = 0
        return detected
