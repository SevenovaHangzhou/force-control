"""Web gateway regressions using in-memory actions. No ROS graph or motor transport."""
import asyncio
import json
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest

from server import Authority, Gateway, RosProxy


def gateway():
    g = Gateway.__new__(Gateway)
    g.auth, g.selected, g.motion, g.sockets = Authority(), 'left', None, set()
    g.yomk = NS(command=lambda *_: None)
    calls, finish = [], asyncio.Event()

    async def move(body):
        calls.append(body)
        await finish.wait()
        return {'success': True}

    g.proxy = NS(busy=False, frame='base', move=move)
    epoch = g.auth.acquire('client')

    def submit(kind='move_pose', arm='left'):
        return g.command('client', {'epoch': epoch, 'type': kind, 'arm': arm, 'xyz': [.1, .2, .3]})

    return g, calls, finish, submit


def test_reservation_precedes_action_dispatch_and_locks_arm():
    async def run():
        g, calls, finish, submit = gateway()
        with pytest.raises(RuntimeError, match='不一致'):
            await submit(arm='right')
        assert (await submit())['accepted'] and g.busy
        with pytest.raises(RuntimeError, match='已有目标'):
            await submit()
        with pytest.raises(RuntimeError, match='切换'):
            await submit('select_arm', 'right')
        await asyncio.sleep(0)
        assert [x['arm'] for x in calls] == ['left']
        finish.set()
        await asyncio.sleep(0)
        assert not g.busy
        await submit('select_arm', 'right')
        await submit(arm='right')
        await asyncio.sleep(0)
        assert [x['arm'] for x in calls] == ['left', 'right']
    asyncio.run(run())


@pytest.mark.parametrize('kind', ['stop', 'release'])
def test_cancel_between_acceptance_and_dispatch_never_starts_action(kind):
    async def run():
        g, calls, _, submit = gateway()
        await submit()
        await submit(kind)
        await asyncio.sleep(0)
        assert not calls and not g.busy
    asyncio.run(run())


def test_relative_target_uses_selected_arm_fresh_pose_only():
    proxy = RosProxy.__new__(RosProxy)
    stamp = 1234567890
    proxy.node = NS(get_clock=lambda: NS(now=lambda: NS(nanoseconds=stamp)))
    def fk(q):
        pose = np.eye(4)
        pose[1, 3] = q[0]
        return pose
    proxy.chains = {side: NS(names=[side], fk=fk) for side in ('left', 'right')}
    proxy.joint_sample = (time.monotonic(), stamp, {'left': .4, 'right': -.2})
    xyz, rpy = proxy.relative_target('right', 'y', 1)
    assert xyz == pytest.approx([0., -.195, 0.]) and rpy == pytest.approx([0., 0., 0.])
    assert proxy.relative_target('left', 'x', -1)[0] == pytest.approx([-.005, .4, 0.])
    with pytest.raises(ValueError):
        proxy.relative_target('right', 'z', True)
    stamp += 201_000_000
    with pytest.raises(RuntimeError, match='新鲜'):
        proxy.relative_target('left', 'x', 1)


def test_stop_during_handshake_cancels_only_the_accepted_handle_and_clears_busy():
    async def run():
        loop = asyncio.get_running_loop()
        proxy = RosProxy.__new__(RosProxy)
        proxy.loop, proxy.settings, proxy.busy, proxy.goal_handle = loop, None, False, None
        accepted = loop.create_future()
        proxy.action = NS(server_is_ready=lambda: True, send_goal_async=lambda *a, **kw: accepted)
        cancelled = []
        def resolved(value):
            future = loop.create_future()
            future.set_result(value)
            return future
        value = NS(success=False, message='cancelled', stopped=True, error_code='cancelled',
                   position_error_m=float('nan'), orientation_error_deg=float('nan'))
        task = asyncio.create_task(proxy.move({'arm': 'left', 'xyz': [.1, .2, .3],
                                               'rpy': [0., 0., 0.], 'frame_id': 'base'}))
        await asyncio.sleep(0)
        await proxy.stop()
        accepted.set_result(NS(accepted=True, cancel_goal_async=lambda: resolved(cancelled.append(True)),
                               get_result_async=lambda: resolved(NS(result=value))))
        response = await task
        assert cancelled == [True] and response['position_error_m'] is None
        json.dumps(response, allow_nan=False)
        assert not proxy.busy and proxy.goal_handle is None
        accepted = loop.create_future()
        accepted.set_exception(RuntimeError('test-transport'))
        with pytest.raises(RuntimeError, match='test-transport'):
            await proxy.move({'arm': 'right', 'xyz': [0.]*3, 'rpy': [0.]*3, 'frame_id': 'base'})
        assert not proxy.busy and proxy.goal_handle is None
    asyncio.run(run())
