"""Bounded exit evidence. Classification never proves an IK workspace boundary."""
from collections import Counter, deque
from copy import deepcopy
import json
import logging
import math
from logging.handlers import RotatingFileHandler
from pathlib import Path
import time
import uuid


def classify(event):
    code = str(event.get('code') or '')
    detail = event.get('details') if isinstance(event.get('details'), dict) else {}
    if code == 'completed':
        return 'completed', '正常完成', False
    if code in ('operator_stop', 'released', 'input_cancelled'):
        return 'operator', '操作员停止', False
    if code == 'mink_infeasible' or code == 'distance_unreachable':
        return 'solver', 'Mink 求解不可行或目标未收敛；不能据此确认工作空间边界', True
    if code.startswith('real_collision') or code in ('collision_uncertain', 'collision_curve'):
        return 'collision', '碰撞距离约束或碰撞检查未通过', True
    if code in ('joint_limit', 'rolling_dynamics', 'rolling_stopping_envelope', 'rolling_seam'):
        return 'limits', '关节位置、动态限制或轨迹接缝检查未通过', True
    if code in ('rolling_rejected', 'rolling_interrupted'):
        if detail.get('quantity'):
            return 'limits', 'Rolling 拒绝轨迹：具体超限见下方详情', True
        return 'rolling', 'Rolling 中断或拒绝；需结合控制器返回码确认', True
    if code in ('primary_disconnected', 'primary_timeout', 'ConnectionError', 'ConnectionResetError', 'TimeoutError'):
        return 'connection', '末端控制连接中断或请求超时', True
    if code == 'rolling_stale':
        return 'rolling_feedback', 'Rolling 状态超时；尚不能确认是网络断连还是控制进程异常', True
    if code in ('rolling_late', 'jog_late'):
        return 'deadline', '未来轨迹未及时补充，接缝提前量不足', True
    if code in ('authority_lost', 'authority_stale', 'lease_required', 'epoch_expired', 'input_timeout'):
        return 'input' if code in ('epoch_expired', 'input_timeout') else 'authority', '输入保活或节点控制权失效', True
    if code in ('browser_blur', 'browser_hidden', 'browser_disconnected', 'input_feedback_timeout'):
        return 'browser', '页面失焦、进入后台、关闭或页面连接异常', True
    if code.startswith('rolling_'):
        return 'rolling', 'Rolling 会话或发布异常', True
    return 'other', '控制请求或运行异常', True


def stop_code(reason):
    for text, code in (('失焦', 'browser_blur'), ('后台', 'browser_hidden'),
                       ('关闭', 'browser_disconnected'), ('连接中断', 'browser_disconnected'),
                       ('反馈超时', 'input_feedback_timeout'), ('保活', 'input_timeout')):
        if text in reason:
            return code
    return 'operator_stop'


def json_evidence(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {str(k): json_evidence(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_evidence(v) for v in value]
    if value is None or isinstance(value, (str, int, float, bool)):
        return value
    return str(value)


class ExitMonitor:
    def __init__(self, path=None, capacity=100):
        self.events = deque(maxlen=capacity)
        self.counts = Counter()
        self.session = uuid.uuid4().hex[:12]
        self.sequence = 0
        self.log_error = ''
        self.handler = None
        if path is not None:
            path = Path(path).expanduser()
            try:
                path.parent.mkdir(parents=True, exist_ok=True)
                self.handler = RotatingFileHandler(path, maxBytes=1024*1024, backupCount=3, encoding='utf-8')
                self.handler.setFormatter(logging.Formatter('%(message)s'))
            except OSError as exc:
                self.log_error = type(exc).__name__ + ': ' + str(exc)

    def write(self, event):
        """Exit events only; never called in an IK worker or the RT controller."""
        try:
            if self.handler:
                # Let I/O errors reach this monitor instead of stderr-only handleError.
                if self.handler.shouldRollover(logging.makeLogRecord({'msg': json.dumps(event, ensure_ascii=False)})):
                    self.handler.doRollover()
                self.handler.stream.write(json.dumps(event, ensure_ascii=False, allow_nan=False) + '\n')
                self.handler.stream.flush()
        except (OSError, ValueError) as exc:
            self.log_error = type(exc).__name__ + ': ' + str(exc)

    def record(self, event):
        self.sequence += 1
        event = json_evidence(event)
        event.setdefault('ts', time.time())
        event['id'] = f'{self.session}-{self.sequence}'
        event['category'], event['summary'], event['abnormal'] = classify(event)
        self.counts['total'] += 1
        self.counts['abnormal'] += event['abnormal']
        self.events.append(event)
        self.write(event)
        return event

    def enrich(self, event):
        event['category'], event['summary'], event['abnormal'] = classify(event)
        self.write({**event, 'update': True})

    def snapshot(self, *, limit=None, compact=False):
        events = list(reversed(self.events))[:limit]
        if compact:
            fields = {'id', 'ts', 'category', 'summary', 'abnormal', 'source', 'stage', 'code', 'message', 'details'}
            events = [{k: v for k, v in e.items() if k in fields} for e in events]
        return {'session': self.session, 'capacity': self.events.maxlen,
                'counts': dict(self.counts), 'persistent': self.handler is not None,
                'log_error': self.log_error, 'display_limit': limit or self.events.maxlen, 'events': deepcopy(events)}

    def close(self):
        handler, self.handler = self.handler, None
        if handler:
            handler.close()
