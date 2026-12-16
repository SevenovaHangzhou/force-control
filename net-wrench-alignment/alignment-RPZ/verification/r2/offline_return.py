"""Isolated process only. Stub ROS and approach imports, keep the real Rolling curve and stream."""
from pathlib import Path
import runpy
import sys
from types import ModuleType

for module, names in {
    "admittance_pipeline.core": "array model_digest positive",
    "admittance_pipeline.contracts": "validate from_message",
    "admittance_pipeline.dual_tracking": "DualTrackingSource",
    "admittance_pipeline.tracking": "TrackingSource",
    "admittance_pipeline.stream_node": "StreamNode",
    "robot_cartesian_motion.motion": "Command Outcome",
    "diagnostic_msgs.msg": "DiagnosticArray",
    "rclpy": "",
    "rclpy.signals": "SignalHandlerOptions",
    "std_msgs.msg": "String",
    "std_srvs.srv": "SetBool Trigger",
}.items():
    stub = ModuleType(module)
    for name in names.split():
        setattr(stub, name, object)
    sys.modules[module] = stub

sys.modules["admittance_pipeline.core"].positive = lambda v, key: float(v)
runpy.run_path(str(Path(__file__).with_name("test_return_to_p.py")), run_name="__main__")
