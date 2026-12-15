"""Read-only readiness snapshot for the return shadow. Never enables motion."""
import json
import time
from pathlib import Path

import rclpy
from std_msgs.msg import String
from .model import check_model
from .node import check_cpu


def main():
    check_cpu()
    check_model(Path.home()/'Robot_sev/runtime/generated/advantech_full-real/robot_description.xml')
    rclpy.init()
    node = rclpy.create_node('return_observer_check')
    samples = []
    status = '/la77_cartesian_shadow/status'
    node.create_subscription(String, status, lambda m: samples.append(json.loads(m.data)), 2)
    try:
        deadline = time.monotonic()+6
        while len(samples)<4 and time.monotonic()<deadline:
            rclpy.spin_once(node, timeout_sec=.2)
        if len(samples)<4:
            raise SystemExit('Missing fresh shadow status')
        sources = {status:'la77_cartesian_shadow','/la77_net_wrench/diagnostics':'la77_net_wrench'}
        for arm in ('left','right'):
            for key in ('source_valid','coverage_supported','external_wrench'):
                sources[f'/la77_net_wrench/{arm}/{key}']='la77_net_wrench'
        for topic, expected in sources.items():
            pubs = node.get_publishers_info_by_topic(topic)
            if len(pubs)!=1 or (pubs[0].node_name,pubs[0].node_namespace)!=(expected,'/'):
                raise SystemExit('Unexpected source: '+topic)
        for sample in samples:
            if sample.get('profile')!='return_100' or sample.get('shadow_only') is not True:
                raise SystemExit('Unexpected shadow profile')
        print(json.dumps(samples[-1],indent=2))
        for arm in ('left','right'):
            rows=[x['arms'][arm] for x in samples]
            if not all(r['state']=='STANDBY' and r['ready'] for r in rows):
                raise SystemExit('Standby conditions not met: '+arm)
            if not all(b['received']>a['received'] for a,b in zip(rows,rows[1:])):
                raise SystemExit('Stalled input: '+arm)
        check_cpu()
        print('SHADOW_STANDBY_ONLY. No motion authorization.')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main()
