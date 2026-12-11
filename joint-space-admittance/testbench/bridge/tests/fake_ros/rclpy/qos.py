import enum


class ReliabilityPolicy(enum.IntEnum):
    RELIABLE = 1
    BEST_EFFORT = 2


class QoSProfile:
    def __init__(self, depth=10, reliability=ReliabilityPolicy.RELIABLE):
        self.depth, self.reliability = depth, reliability
