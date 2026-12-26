"""User-facing speed gears and robot-body directions."""
SPEED_OPTIONS_MM_S = (.5, 1, 2, 5, 10, 20, 30, 50)
SPEED_ERROR = "速度必须为 " + "、".join(f"{speed:g}" for speed in SPEED_OPTIONS_MM_S) + " mm/s"
DIRECTIONS = {"x+": (1, 0, 0), "x-": (-1, 0, 0), "y+": (0, 1, 0),
              "y-": (0, -1, 0), "z+": (0, 0, 1), "z-": (0, 0, -1)}
