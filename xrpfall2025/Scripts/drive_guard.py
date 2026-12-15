"""Drive authorization for accepted XRP readings. Caller holds latest_fused_lock."""

# Both sensors send a heartbeat every 100 ms even when parked.
MAX_AGE_S = 0.25


class DriveGuard:
    def __init__(self):
        self.ip = None
        self.reset()

    def reset(self):
        # Keep the last address so stop packets still reach it.
        self.seen = {}

    def record(self, ip, kind, received):
        if ip != self.ip:
            self.reset()
            self.ip = ip
        self.seen[kind] = received

    def fresh(self, now):
        return all(kind in self.seen and 0 <= now - self.seen[kind] < MAX_AGE_S
                   for kind in ("ENC", "IMU"))

    def packet(self, data, now):
        # Godot sends throttle, steering and sequence number in that order.
        if len(data) != 8 or data[::2] != bytes((0x55, 1, 2, 3)) or data[1] != 6:
            return None
        if self.fresh(now):
            return data
        # Preserve the sequence number for latency acknowledgements.
        return bytes((0x55, 6, 1, 127, 2, 127, 3, data[7]))
