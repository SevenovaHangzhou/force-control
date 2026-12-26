"""ROS graph and fresh sample preflight. Never spawns a compensator."""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'python-overlay'))
from admittance_pipeline.net_input import ROOT, DIAG, check_graph, check_wrench, qualify


def discover(side, alignment):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import WrenchStamped
    from diagnostic_msgs.msg import DiagnosticArray
    from std_msgs.msg import Bool
    rclpy.init(args=[])
    node = rclpy.create_node(side + '_net_discovery')
    seen = {}
    def collect(key):
        def callback(msg):
            seen[key] = (msg, time.monotonic())
        return callback
    try:
        base = ROOT + '/' + side
        node.create_subscription(DiagnosticArray, DIAG, collect('diag'), 4)
        node.create_subscription(WrenchStamped, base+'/external_wrench', collect('force'), qos_profile_sensor_data)
        # This is the RPZ-specific preflight.  Static physical RPZ admission
        # keeps source validity hard, while coverage is an advisory diagnostic.
        flag_names = ('source_valid',)
        for name in ('source_valid','coverage_supported'):
            node.create_subscription(Bool, base+'/'+name, collect(name), 1)
        deadline = time.monotonic()+5
        error = 'NO_FRESH_R6'
        while time.monotonic()<deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if len(seen)!=4:
                continue
            try:
                check_graph(node,side)
                count = sum(ns.rstrip('/')+'/'+key == alignment for key,ns in node.get_node_names_and_namespaces())
                if sys.argv[2:] == ['--composed']:
                    if count != 1:
                        raise ValueError('EXPECTED_ONE_COMPOSED_ALIGNMENT')
                elif count:
                    raise SystemExit('Alignment already exists')
                now = node.get_clock().now().nanoseconds
                qualify(side,seen['diag'][0],now,static_rpz_closed_loop=True)
                check_wrench(side,seen['force'][0],now)
                if all(seen[n][0].data and time.monotonic()-seen[n][1] < .35
                       for n in flag_names):
                    print('reuse')
                    return
                error = 'R6_FLAGS_INVALID'
            except (KeyError,ValueError) as exc:
                error = str(exc)
        raise SystemExit(error)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
