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
    def test_v1_no_lease_no_algorithm_dependency(self):
        keys = ('net_valid', 'zero_valid', 'data_fresh', 'tool_model_matched',
                'pose_verified', 'algorithm_qualified', 'closed_loop_eligible')
        values = dict.fromkeys(keys, 'True')
        values.update(contract_version='la77.net.v1', startup_state='READY',
                      zero_ttl_ns=str(TTL_NS), max_sample_age_ns='30000000',
                      source_stamp_ns=str(NOW-100), active_leases='0', observation_only='False',
                      model_kind='validated-fixture', bias_owner='internal', automatic_tare='True')
        def attempt(**kw):
            return qualify('left', Obj(header=HEADER, status=[row('left', **(values | kw))]),
                           NOW, 'a'*64, 'fixture')
        self.assertEqual(attempt()[0], NOW-500)
        for kind,owner in (("D","D_force_reference"),("physical","r6")):
            for side in SERIAL:
                live = values | dict(model_kind=kind,bias_owner=owner,observation_only='False')
                msg = Obj(header=HEADER,status=[row(side,**live)])
                self.assertEqual(qualify(side,msg,NOW,'a'*64,'fixture')[0],NOW-500)
        for key in keys:
            with self.assertRaises(ValueError):
                attempt(**{key:'False'})
        for bad in [dict(contract_version='bad'),dict(coverage_supported='False'),
                    dict(source_valid='False'),dict(automatic_tare='True',zero_valid='False'),dict(observation_only='True'),
                    dict(session_zero=str(NOW-TTL_NS)),dict(source_stamp_ns=str(NOW+1)),
                    dict(startup_state='ZEROING'),dict(zero_ttl_ns=str(TTL_NS+1)),
                    dict(calibration_id='x'),dict(runtime_model_sha256='b'*64),
                    dict(session_zero=str(NOW-50000000),source_stamp_ns=str(NOW-31000000)),
                    dict(model_kind='D',algorithm_qualified='False',active_leases='1')]:
            with self.assertRaises(ValueError):
                attempt(**bad)
        for key in keys:
            old = values.pop(key)
            with self.assertRaises(ValueError):
                attempt()
            values[key] = old

    def test_static_only_requires_explicit_test_admission(self):
        values = dict(contract_version='la77.net.v1', startup_state='READY',
                      zero_ttl_ns=str(TTL_NS), max_sample_age_ns='30000000',
                      source_stamp_ns=str(NOW-100), observation_only='True',
                      model_kind='physical', bias_owner='r6', automatic_tare='True',
                      static_only='True', net_valid='True', zero_valid='True',
                      data_fresh='True', tool_model_matched='True', pose_verified='False',
                      coverage_supported='False',
                      algorithm_qualified='False', closed_loop_eligible='False')
        msg = Obj(header=HEADER, status=[row('left', **values)])
        with self.assertRaises(ValueError):
            qualify('left', msg, NOW, 'a'*64, 'fixture')
        self.assertEqual(
            qualify('left', msg, NOW, 'a'*64, 'fixture',
                    static_rpz_closed_loop=True)[0],
            NOW-500)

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

    def test_feedback_contract(self):
        import sys
        sys.path.insert(0, str(RT))
        from rpz_feedback import valid_feedback
        rows = {'ethercat_master': {'link_up': 1},
                'ethercat_domain': {'process_data_age_ms': 0}}
        for s, ring in [('left',18), ('right',26)]:
            rows['ethercat_slave_'+str(ring)] = {'al_state':8}
            rows[s+'_wrist_force_sensor'] = {'status_code_raw':0, 'sample_counter_raw':42}
            for j in range(1,8):
                rows[s+'_joint'+str(j)] = {'position':1., 'velocity':0.}
        def msg():
            return Obj(header=HEADER, joint_names=list(rows),interface_values=[
                Obj(interface_names=list(r),values=list(r.values())) for r in rows.values()])
        self.assertTrue(valid_feedback(msg(),NOW))
        self.assertFalse(valid_feedback(msg(),NOW+30_000_001))
        self.assertFalse(valid_feedback(msg(),NOW-1))
        for name,k,value in [('left_joint1','position',float('inf')),
                              ('right_joint7','velocity',float('nan')),
                              ('ethercat_slave_26','al_state',4),
                              ('ethercat_master','link_up',0),
                              ('left_wrist_force_sensor','status_code_raw',1),
                              ('right_wrist_force_sensor','sample_counter_raw',.5)]:
            old=rows[name][k]
            rows[name][k]=value
            self.assertFalse(valid_feedback(msg(),NOW))
            rows[name][k]=old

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
