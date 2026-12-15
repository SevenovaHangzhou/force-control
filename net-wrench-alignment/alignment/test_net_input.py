import unittest
from types import SimpleNamespace as Obj
from render_a10 import RT, yaml
from admittance_pipeline.net_input import (
    SERIAL, ROOT, TTL_NS, check_graph, qualify, check_profile, check_wrench)

NOW = 10000 * 10**9
HEADER = Obj(stamp=Obj(sec=10000, nanosec=0))


def row(side, **override):
    values = dict(tool_version='A10', model_kind='physical', automatic_tare='False',
                  source_valid='True', coverage_supported='True', bias_owner='r6',
                  calibration_id='fixture', writer_pid='129', mass_kg='3.0',
                  runtime_model_sha256='a'*64, session_zero=str(NOW-500))
    values.update(override)
    return Obj(name=ROOT+'/'+side, hardware_id=SERIAL[side], level=b'\x00',
               values=[Obj(key=k,value=v) for k,v in values.items()])


class Contract(unittest.TestCase):
    def test_two_arms_any_order(self):
        msg = Obj(header=HEADER,status=[row('right'),row('left')])
        for side in SERIAL:
            self.assertEqual(qualify(side,msg,NOW,'a'*64,'fixture')[0],NOW-500)
        with self.assertRaises(ValueError):
            qualify('left',msg,NOW,'f'*64)

    def test_bad_diagnostics(self):
        for override in (dict(tool_version='B8'),dict(source_valid='False'),
                         dict(bias_owner='local'),dict(coverage_supported='False'),
                         dict(session_zero=str(NOW-TTL_NS)),dict(session_zero=str(NOW+1))):
            with self.assertRaises(ValueError):
                qualify('right',Obj(header=HEADER,status=[row('right',**override)]),NOW)
        bad = row('right')
        bad.hardware_id = SERIAL['left']
        for rows in ([bad],[row('left')],[row('right'),row('right')]):
            with self.assertRaises(ValueError):
                qualify('right',Obj(header=HEADER,status=rows),NOW)

    def test_unique_source(self):
        from admittance_pipeline.net_input import topics
        for count in (1,0,2):
            graph = Obj(get_node_names_and_namespaces=lambda:[(ROOT[1:],'/')],
                get_publishers_info_by_topic=lambda key: [Obj(node_name=ROOT[1:],
                    node_namespace='/',topic_type=topics('left')[key])]*count)
            if count == 1:
                check_graph(graph,'left')
            else:
                with self.assertRaises(ValueError):
                    check_graph(graph,'left')

    def test_stamp_and_frame(self):
        vec = Obj(x=0,y=0,z=0)
        msg = Obj(header=Obj(stamp=HEADER.stamp,frame_id='right_ft_sensor_link'),
                  wrench=Obj(force=vec,torque=vec))
        self.assertEqual(check_wrench('right',msg,NOW), NOW)
        for side, t in [('left',NOW),('right',NOW+31_000_000)]:
            with self.assertRaises(ValueError):
                check_wrench(side,msg,t)

    def test_all_profiles(self):
        paths = list(RT.glob('*-r2-*.yaml'))
        self.assertEqual(len(paths),20)
        for p in paths:
            side = p.name.split('-')[0]
            cfg = yaml.safe_load(p.read_text(encoding='utf8'))['/**']['ros__parameters']
            check_profile(side,cfg)
            cfg['tare']['validate_only'] = False
            with self.assertRaises(ValueError):
                check_profile(side,cfg)
            cfg['tare']['validate_only'] = True
            cfg['cup_frame'] = 'rpz_right_b8_cup'
            with self.assertRaises(ValueError):
                check_profile(side,cfg)


if __name__ == '__main__':
    unittest.main()
