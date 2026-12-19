"""Operator sequence. Protocol dependencies are injected for offline fault tests."""
import json


def require(value, message):
    if not value:
        raise RuntimeError(message)


def route(at_tcp, full, near):
    if at_tcp:
        return 'at_tcp'
    require(full != near, '当前姿态不属于已核对的移入起点，禁止自动直连 TCP')
    return 'enter30' if full else 'align10'


def service_decision(processes, nodes, endpoints, ready):
    if max(processes, nodes, endpoints) > 1:
        raise RuntimeError('检测到多个笛卡尔服务，取消本次任务')
    if processes == nodes == endpoints == 1 and ready:
        return 'reuse'
    if not any((processes, nodes, endpoints, ready)):
        return 'absent'
    return 'partial'


def verify_output(run):
    def read(file):
        return json.loads((run / file).read_text())
    for phase in ('raw', 'scan'):
        require(not (run / phase / 'failure.json').exists() and
                read(phase+'/completed.json').get('completed') is True, phase+' 未成功结束')
    require(not read('scan/completed.json').get('diagnostic_only', True), '扫描标记不是正式采集')
    report = read('raw/live-report.json')
    require(report['ring_gaps'] == report['invalid_cycles'] == 0 and
            report['producer_sessions'] == [read('raw/source.json')['source_session']],
            '采集有丢帧、无效周期或生产者变化')
    require(len(report['windows']) == 512, '双臂窗口数量错误')
    for arm in ['left','right']:
        records = [r for r in report['windows'] if r['side']==arm]
        plan = read('plan/'+arm+'-plan.json')['targets']
        require(len(plan)==256 and len({v['source_pose_id'] for v in plan})==240 and
                [str(v['id']) for v in plan]==[str(v['pose_id']) for v in records] and
                all(v['data_valid'] and (run/'raw'/v['data_file']).is_file() for v in records),
                arm+' 采样窗口缺失、乱序或无效')


def run_chain(hw, mode, log):
    require(mode in ('all','check'), '不支持的模式')
    def step(label, action, *args):
        hw.check_cancel()
        log('开始', label)
        result = action(*args)
        hw.check_cancel()
        log('完成', label)
        return result
    try:
        initial = step('采集起点与双腕检查', hw.prepare)
        path = step('移入路径与扫描预验算', hw.plan, initial)
        if mode == 'check':
            log('预检结束', '未启动服务，未发送运动')
            return
        step('整轮现场确认', hw.confirm, path)
        step('笛卡尔服务启动或复用', hw.ensure_server)
        step('确认起点未变', hw.recheck, initial)
        if path != 'at_tcp':
            step('移入扫描起点', hw.enter, initial, path)
        else:
            log('跳过移入', '已在扫描基准姿态')
        with hw.scan_session():
            run = step('重新采集到位快照', hw.new_scan, initial, path)
            step('实测 TCP 与 255 段路径检查', hw.generate, run)
            step('复核笛卡尔服务与起点', hw.recheck, run)
            with hw.record(run):
                step('原始数据就绪', hw.wait_ready, run)
                step('双臂扫描与录制', hw.execute, run)
                step('录制收尾', hw.finish_recording)
        step('确认双臂各 256 个有效窗口', verify_output, run)
        log('扫描录制完成', str(run))
        step('离线分析', hw.analyze, run)
        return run
    except BaseException as exc:
        log('中止', repr(exc))
        raise
