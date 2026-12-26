"""Run the installed detector against localhost ROS parameters and a synthetic ring."""
import os
from pathlib import Path
import signal
import subprocess
import tempfile

import yaml

from la77_net_wrench.contact import RUNNING
from test_ros_contact import ContactGraph


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '199' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Only run on the isolated ROS 2 loopback test domain 199')
    graph = ContactGraph('test_off_start_hold_renew_and_stop')
    try:
        graph.setUp()
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / 'synthetic.yaml'
            cfg = yaml.safe_load((Path(__file__).resolve().parents[1]/'contact.yaml').read_text())
            graph.forces['right'] = (0.,0.,-11.)
            path.write_text(yaml.safe_dump(cfg))
            binary = Path(os.environ['LA77_BUILD_ROOT'])/'install/la77_net_wrench/lib/la77_net_wrench/contact_detector'
            task = subprocess.Popen([str(binary),'--ros-args','--params-file',str(path)])
            try:
                graph.fx.spin(.7)
                graph.assertIsNone(task.poll())
                graph.assertFalse(graph.server.leases.entries)
                graph.set_motion(**{RUNNING:True})
                graph.fx.spin(1.2)
                graph.assertGreater(graph.values['right'].count(True),5)
                graph.check_status(False, True)
                graph.assertEqual(graph.server.active,{'left','right'})
            finally:
                if task.poll() is None:
                    task.send_signal(signal.SIGTERM)
                graph.fx.spin(.75)
                graph.assertEqual(task.wait(timeout=2),0)
            graph.assertFalse(graph.values['right'][-1])
            graph.check_status(None, None)
            graph.assertFalse(graph.server.leases.entries)
            print('Installed executable, YAML, remote parameters, repeated true, SIGTERM cleanup OK')
    finally:
        graph.doCleanups()


if __name__ == '__main__':
    main()
