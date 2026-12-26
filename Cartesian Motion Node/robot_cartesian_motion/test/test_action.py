"""Real ROS Action transport on localhost/Domain 221, with no motor publisher."""
import os
import threading
import time

import pytest


def test_action_defaults_busy_cancel_feedback_and_invalid_goal():
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    assert os.environ.get('ROS_DOMAIN_ID') == '221'
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.executors import MultiThreadedExecutor
    from robot_cartesian_interfaces.action import MoveCartesian, MoveDualCartesian
    from robot_cartesian_motion.motion import DualOutcome, Outcome
    from robot_cartesian_motion.node import CartesianMotionNode

    class Runner:
        blocked = False
        command = None
        immediate = False

        def execute(self, command, cancelled, feedback):
            self.command = command
            if self.immediate:
                return Outcome(success=True, message='fake target reached', stopped=True)
            feedback({'stage': 'planning', 'message': 'fake preflight', 'actual_xyz': [1., 2., 3.],
                      'actual_rpy': [0., 0., 0.], 'progress': 0., 'sequence': 0})
            assert cancelled.wait(4), 'The client must be able to cancel a running goal'
            return Outcome(error_code='cancelled', message='cancelled and stopped', stopped=True)

    rclpy.init()
    runner = Runner()
    server = CartesianMotionNode(runner=runner)
    client_node = rclpy.create_node('cartesian_test_client')
    action = ActionClient(client_node, MoveCartesian, '/cartesian_motion/move')
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(server)
    executor.add_node(client_node)
    thread = threading.Thread(target=executor.spin)
    thread.start()

    def result(future):
        deadline = time.monotonic() + 5
        while not future.done() and time.monotonic() < deadline:
            time.sleep(.01)
        assert future.done()
        return future.result()

    try:
        assert action.wait_for_server(timeout_sec=5)
        # This node creates neither a Rolling publisher nor a bridge at startup in the fake.
        assert client_node.count_publishers('/rt/arms/rolling/target_batch') == 0
        bad = result(action.send_goal_async(MoveCartesian.Goal(arm='left', frame_id='base', v=-1.)))
        assert not bad.accepted
        feedback = []
        goal = MoveCartesian.Goal(arm='left', frame_id='base', xyz=[.1, .2, .3], rpy=[10., 20., 30.])
        handle = result(action.send_goal_async(goal, feedback_callback=feedback.append))
        assert handle.accepted
        assert not result(action.send_goal_async(goal)).accepted  # No hidden queue or preemption.
        deadline = time.monotonic() + 2
        while not feedback and time.monotonic() < deadline:
            time.sleep(.01)
        assert feedback and feedback[0].feedback.stage == 'planning'
        assert runner.command.xyz == (.1, .2, .3) and runner.command.rpy == (10., 20., 30.)
        assert runner.command.v == .01 and runner.command.angular_velocity == 3.
        assert result(handle.cancel_goal_async()).goals_canceling
        wrapped = result(handle.get_result_async())
        assert wrapped.status == 5  # STATUS_CANCELED
        assert wrapped.result.error_code == 'cancelled' and wrapped.result.stopped
        assert not server._busy
        # Changing outcome severity on one server must preserve Action results.
        # Humble rejects changing a logger's severity at the same call site.
        runner.immediate = True
        handle = result(action.send_goal_async(goal))
        assert handle.accepted
        wrapped = result(handle.get_result_async())
        assert wrapped.status == 4 and wrapped.result.success and wrapped.result.stopped

        class DualRunner:
            blocked = False
            def execute(self, command, cancelled, feedback):
                feedback({'stage': 'planning_left_right', 'message': 'fake dual preflight',
                          'left_actual_xyz': [.1, .2, .3], 'right_actual_xyz': [.4, .5, .6],
                          'progress': 0., 'sequence': 0})
                return DualOutcome(success=True, message='fake dual target reached', stopped=True,
                    left_actual_xyz=(.1, .2, .3), right_actual_xyz=(.4, .5, .6),
                    left_position_error_m=0., right_position_error_m=0.,
                    left_orientation_error_deg=0., right_orientation_error_deg=0.)
        server.dual_runner = DualRunner()
        dual_action = ActionClient(client_node, MoveDualCartesian, '/cartesian_motion/move_dual')
        assert dual_action.wait_for_server(timeout_sec=5)
        dual_goal = MoveDualCartesian.Goal(frame_id='base',
            left_xyz=[.1, .2, .3], left_rpy=[0., 0., 0.],
            right_xyz=[.4, .5, .6], right_rpy=[0., 0., 0.])
        dual_handle = result(dual_action.send_goal_async(dual_goal))
        assert dual_handle.accepted
        dual_result = result(dual_handle.get_result_async())
        assert dual_result.status == 4 and dual_result.result.success
        dual_action.destroy()
    finally:
        server._cancel.set()
        executor.shutdown()
        thread.join(timeout=3)
        action.destroy()
        server.close()
        server.destroy_node()
        client_node.destroy_node()
        rclpy.shutdown()


def test_startup_requires_deployment_paths_and_has_no_implicit_robot_config():
    import rclpy
    from robot_cartesian_motion.node import CartesianMotionNode
    rclpy.init()
    try:
        with pytest.raises(ValueError, match='jog_config'):
            CartesianMotionNode()
    finally:
        rclpy.shutdown()
