"""ROS-time encoding; transport belongs to RollingSender."""

def ros_time(nanoseconds):
    seconds, nanos = divmod(int(nanoseconds), 1_000_000_000)
    return {"sec": seconds, "nanosec": nanos}
