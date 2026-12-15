"""Start one continuous search/seating session and report the measured ROS timestamps."""
import argparse
import json
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from robot_rt_control_interfaces.msg import RollingJointControlState
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

HOLD_TIMEOUT_S = 3.0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--side', choices=('left','right'), default='right')
    parser.add_argument('--expect-no-box', action='store_true')
    parser.add_argument('--topic-control', action='store_true')
    parser.add_argument('--record-after-valve', action='store_true',
                        help='In measurement mode, retain the bag for 3 s after valve readback')
    args = parser.parse_args()
    if args.record_after_valve and (not args.topic_control or args.expect_no_box):
        parser.error('--record-after-valve requires --topic-control and a box trial')
    side = args.side
    rpz = f'/rpz_direct/{side}/alignment'
    bus = f'/motion/rpz/{side}'
    rclpy.init()
    node = rclpy.create_node(f'{side}_rpz_continuous_trial')
    status = {}
    stamps = {}
    rolling = None
    peak_search = float('-inf')
    peak_axial = float('-inf')
    attempted = False
    task_id = None
    terminal_reason = None
    suction_detail = None
    contact_seen = False
    opened_at = None
    public_result = node.create_publisher(String, '/motion/rpz/result', 10)
    end_reason = None
    stream = {}
    result_pub = node.create_publisher(String, bus+'/result', 10)
    status_pub = node.create_publisher(String, bus+'/status', 10)

    def stamp():
        return node.get_clock().now().nanoseconds

    def publish_result(state, reason):
        if args.topic_control and task_id:
            msg = String(data=json.dumps(dict(task_id=task_id, side=side, stamp_ns=stamp(),
                session=status.get('session'), status=state, reason=reason, **(suction_detail or {}))))
            result_pub.publish(msg)
            public_result.publish(msg)

    def fresh_request(message):
        try:
            data = json.loads(message.data)
            if (isinstance(data, dict) and type(data.get('stamp_ns')) is int
                    and 0 <= stamp()-data['stamp_ns'] <= 1_000_000_000
                    and isinstance(data.get('task_id'),str) and 0 < len(data['task_id']) <= 128):
                return data
        except (TypeError, ValueError):
            pass
        return {}

    def on_valve_response(message):
        nonlocal opened_at
        data = fresh_request(message)
        if (data.get('task_id') == task_id and data.get('output') == f'{side}_valve'
                and data.get('enabled') is True and data.get('accepted') is True
                and opened_at is None):
            opened_at = time.monotonic()

    def on_ready(message):
        nonlocal task_id
        data = fresh_request(message)
        if task_id is None and status.get('phase') == 'IDLE' and data.get(f'{side}_ready') is True:
            if data.get('return_to_p', False) is not False:
                node.get_logger().error('RETURN_MODE_MISMATCH: use the persistent return-to-P executor')
                rejection = String(data=json.dumps(dict(task_id=data['task_id'], side=side,
                    stamp_ns=stamp(), status='REJECTED', reason='RETURN_MODE_MISMATCH',
                    returned_to_p=False, handoff_ready=False)))
                result_pub.publish(rejection)
                public_result.publish(rejection)
                return
            task_id = data['task_id']

    def on_end(message):
        nonlocal end_reason
        data = fresh_request(message)
        if not task_id or data.get('task_id') != task_id or end_reason is not None or 'start' not in stamps:
            return
        reason = data.get('reason', 'OPERATOR_ENDED')
        source = int(status.get('source_stamp_ns', '0'))
        if reason == 'VACUUM_CONFIRMED' and not (
                status.get('valve_notified') == 'true' and status.get('phase') in ('ALIGNING','ALIGNED_CANDIDATE')
                and 0 <= stamp()-source <= 100_000_000):
            return
        if reason in ('VACUUM_CONFIRMED','OPERATOR_ENDED'):
            end_reason = reason
            stamps['end_requested'] = stamp()
            publish_result('STOP_PENDING', reason)

    def on_suction(message):
        nonlocal end_reason, suction_detail
        if not task_id or end_reason is not None or 'start' not in stamps or status.get('phase') == 'FAULT':
            return
        event = fresh_request(message)
        if (event.get('task_id') != task_id or event.get('side') != side
                or stamp() - event['stamp_ns'] > 500_000_000):
            return
        if not contact_seen:
            publish_result('REJECTED', 'SUCTION_BEFORE_CONTACT')
            return
        suction_detail = {key: status.get(key) for key in (
            'cup_unfiltered_axial_force_n', 'cup_unfiltered_moment_roll_nm',
            'cup_unfiltered_moment_pitch_nm', 'cumulative_forward_m', 'cumulative_angle_rad')}
        for key in ('seated_reported', 'in_window'):
            suction_detail[key] = status.get(key) == 'true'
        suction_detail['valve_not_notified'] = status.get('valve_notified') != 'true'
        end_reason = 'ENDED_BY_SUCTION'
        stamps['end_requested'] = stamp()
        publish_result('STOP_PENDING', end_reason)

    def read_stream(message):
        data = json.loads(message.data)
        if 'input_enabled' in data:
            stream.update(data, received=time.monotonic())

    def receive(message):
        nonlocal peak_search, peak_axial, contact_seen
        if not message.status:
            return
        status.clear()
        status.update({entry.key: entry.value for entry in message.status[0].values})
        adjusted = status.get('cup_unfiltered_axial_force_n')
        if adjusted is not None and status.get('tare_ready') == 'true':
            peak_axial = max(peak_axial, float(adjusted))
        phase = status.get('phase')
        if 'start' in stamps and status.get('contact_reported') == 'true':
            contact_seen = True
        if args.topic_control:
            view = {key: status.get(key) for key in ('phase','reason','session','seat_mean_force_n',
                                                     'held_mean_min_n','held_mean_max_n')}
            for key in ('in_window','in_entry_window','in_hold_window','valve_notified','tare_ready','output_valid'):
                view[key] = status.get(key) == 'true'
            view['source_stamp_ns'] = int(status.get('source_stamp_ns','0'))
            status_pub.publish(String(data=json.dumps(dict(task_id=task_id, stamp_ns=stamp(), **view))))
        if phase == 'SEARCHING' and 'start' in stamps:
            stamps.setdefault('tare_ready', stamp())
            peak_search = max(peak_search, float(status.get('filtered_axial_force_n',
                status.get('forward_force_n', '-inf'))))
        if phase == 'ALIGNING' and 'tare_ready' in stamps:
            stamps.setdefault('contact', stamp())
        if phase == 'ALIGNED_CANDIDATE' and status.get('seated_reported') == 'true':
            stamps.setdefault('seated', stamp())
        if phase == 'FAULT' and 'start' in stamps:
            stamps.setdefault('fault', stamp())

    def read_rolling(message):
        nonlocal rolling
        rolling = (message.state, time.monotonic())

    def wait(predicate, seconds):
        deadline = time.monotonic() + seconds
        while not predicate():
            if time.monotonic() >= deadline:
                raise RuntimeError('RPZ_WAIT_TIMEOUT')
            rclpy.spin_once(node, timeout_sec=.02)

    def call(client, req, deadline=None):
        service_wait = 3 if deadline is None else max(0, min(3, deadline-time.monotonic()))
        if not client.wait_for_service(timeout_sec=service_wait):
            raise RuntimeError('RPZ_SERVICE_UNAVAILABLE')
        reply = client.call_async(req)
        wait(reply.done, 4 if deadline is None else max(0, deadline-time.monotonic()))
        result = reply.result()
        if result is None or not result.success:
            raise RuntimeError(result.message if result else 'NO_REPLY')

    node.create_subscription(DiagnosticArray, rpz+'/status', receive, 10)
    node.create_subscription(RollingJointControlState, '/rt/arms/rolling/state',
                             read_rolling, qos_profile_sensor_data)
    node.create_subscription(String, '/cartesian_admittance_stream/status', read_stream, 10)
    if args.topic_control:
        node.create_subscription(String, bus+'/precontact_reached', on_ready, 10)
        node.create_subscription(String, bus+'/end', on_end, 10)
        node.create_subscription(String, '/motion/rpz/suction_confirmed', on_suction, 10)
        if args.record_after_valve:
            node.create_subscription(String, f'/rpz_direct/{side}/vacuum_response', on_valve_response, 10)
    start = node.create_client(Trigger, rpz+'/start')
    stop = node.create_client(Trigger, rpz+'/stop')
    bridge = node.create_client(SetBool, '/rpz_stream_adapter/set_input_enabled')
    def holding():
        return bool(rolling and rolling[0] == RollingJointControlState.HOLDING
                    and time.monotonic() - rolling[1] < .25)

    try:
        wait(lambda: status.get('phase') == 'IDLE' and status.get('reason') == ''
             and status.get('pose_synchronized') == 'true', 25)
        wait(holding, 3)
        if node.count_publishers('/rt/arms/rolling/target_batch') != 1:
            raise RuntimeError('ROLLING_PUBLISHER_COUNT')
        if args.topic_control:
            wait(lambda: task_id is not None, 120)
        stamps['start'] = stamp()
        call(start, Trigger.Request())
        wait(lambda: status.get('phase') == 'FAULT' or
             (status.get('phase') == 'SEARCHING' and status.get('output_valid') == 'true'), 4)
        if status.get('phase') == 'FAULT':
            raise RuntimeError(status.get('reason'))
        initial_generation = stream.get('input_generation', -1)
        attempted = True
        call(bridge, SetBool.Request(data=True))
        wait(lambda: status.get('phase') in ('FAULT', 'ALIGNED_CANDIDATE')
             or end_reason is not None or (stream.get('input_generation', -1) > initial_generation
                 and bool(stream.get('input_error'))), 120)
        stop_started = time.monotonic()
        if end_reason is not None and status.get('phase') != 'FAULT':
            deadline = stop_started + HOLD_TIMEOUT_S
            try:
                call(bridge, SetBool.Request(data=False), deadline)
                call(stop, Trigger.Request(), deadline)
            except RuntimeError as exc:
                if time.monotonic() >= deadline:
                    raise RuntimeError('ROLLING_HOLD_TIMEOUT') from exc
                raise
            attempted = False
            terminal_reason = end_reason
        elif status.get('phase') not in ('FAULT', 'ALIGNED_CANDIDATE'):
            raise RuntimeError(stream['input_error'])
        code = status.get('reason')
        if status.get('phase') == 'FAULT' and (not args.expect_no_box or code != 'BOX_NOT_FOUND'):
            raise RuntimeError(code)
        if args.expect_no_box and code != 'BOX_NOT_FOUND':
            raise RuntimeError('UNEXPECTED_CONTACT_IN_NO_BOX_TRIAL')
        def stopped():
            return (holding() and rolling[1] >= stop_started
                    and stream.get('received',0) >= stop_started
                    and stream.get('active_arm','unknown') is None
                    and stream.get('input_enabled') is False)
        try:
            wait(stopped, max(0.0, HOLD_TIMEOUT_S - (time.monotonic()-stop_started)))
        except RuntimeError as exc:
            raise RuntimeError('ROLLING_HOLD_TIMEOUT') from exc
        publish_result('ENDED' if (terminal_reason and terminal_reason != 'ENDED_BY_SUCTION') or args.expect_no_box else 'SUCCEEDED',
                       terminal_reason or ('BOX_NOT_FOUND' if args.expect_no_box else 'SEATED_AND_HOLDING'))
        stamps['holding'] = stamp()
        seconds = {k: round((value - stamps['start'])/1e9, 6) for k,value in stamps.items()}
        print(json.dumps(dict(result=terminal_reason or code, timestamps_ns=stamps, seconds_from_start=seconds,
                              peak_search_filtered_n=peak_search if peak_search != float('-inf') else None,
                              peak_axial_n=peak_axial if peak_axial != float('-inf') else None,
                              cumulative_forward_m=status.get('cumulative_forward_m'),
                              seat_mean_force_n=status.get('seat_mean_force_n'))), flush=True)
        if args.expect_no_box and peak_search > 4/3:
            raise RuntimeError('SEARCH_FORCE_EXCEEDS_1P33_N')
        if args.record_after_valve:
            # Results are already published. The optional measurement keeps the recorder alive.
            try:
                wait(lambda: opened_at is not None, 10.0)
                wait(lambda: time.monotonic()-opened_at >= 3.0, 3.1)
            except RuntimeError:
                print('VALVE_MEASUREMENT_INCOMPLETE', flush=True)
    except RuntimeError as exc:
        publish_result('FAILED', str(exc))
        raise
    finally:
        try:
            if attempted:
                call(bridge, SetBool.Request(data=False))
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
