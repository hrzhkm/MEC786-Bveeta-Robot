import math
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest
from geometry_msgs.msg import Point
from std_msgs.msg import String
from waypoint import waypoint_node


def test_distances():
    assert waypoint_node.distance_between(Point(), Point(x=3.0, y=4.0)) == 5.0
    assert waypoint_node.distance_between(Point(), Point()) == 0.0


@pytest.mark.parametrize('speed', [0.0, -0.1, 0.41, math.nan, math.inf])
def test_invalid_speeds(speed):
    with pytest.raises(ValueError):
        waypoint_node.validate_speed(speed)


def test_route_speed_and_feedback(monkeypatch):
    navigator = MagicMock()
    navigator.declare_parameter.return_value.value = False
    monkeypatch.setattr(waypoint_node, 'SPEED_MPS', 0.15)
    navigator.get_clock().now().to_msg.return_value = waypoint_node.PoseStamped().header.stamp
    navigator.create_publisher.return_value.get_subscription_count.return_value = 1
    navigator.followWaypoints.return_value = True
    navigator.isTaskComplete.side_effect = [False, True]
    navigator.getFeedback.return_value = SimpleNamespace(current_waypoint=1)
    navigator.getResult.return_value = waypoint_node.TaskResult.SUCCEEDED

    def subscribe(message_type, topic, callback, qos):
        message = message_type()
        message.header.frame_id = 'map'
        callback(message)

    navigator.create_subscription.side_effect = subscribe
    monkeypatch.setattr(waypoint_node, 'BasicNavigator', lambda: navigator)
    monkeypatch.setattr(waypoint_node.rclpy, 'init', lambda: None)
    monkeypatch.setattr(waypoint_node.rclpy, 'shutdown', lambda: None)
    waypoint_node.main()
    limit = navigator.create_publisher.return_value.publish.call_args.args[0]
    assert limit.speed_limit == 0.15
    assert limit.percentage is False
    assert len(navigator.followWaypoints.call_args.args[0]) == 4
    logs = [call.args[0] for call in navigator.get_logger.return_value.info.call_args_list]
    assert any('Home -> Kitchen: 5.90 m' in line for line in logs)
    assert any('Kitchen): 5.90 m away' in line for line in logs)
    navigator.destroy_node.assert_called_once()


def test_faster_speed_limit():
    assert waypoint_node.validate_speed(0.40) == 0.40


@pytest.mark.parametrize('command', [
    'Kitchen',
    'Go to Kitchen!',
    'woah to kitchen',
    'employees were to kitchen',
])
def test_voice_waypoint_waits_for_acceptance_and_ignores_feedback_audio(monkeypatch, command):
    navigator = MagicMock()
    speech = navigator.create_publisher.return_value
    kitchen = waypoint_node.PoseStamped()
    home = waypoint_node.PoseStamped()
    navigator.get_clock().now().to_msg.return_value = kitchen.header.stamp
    spoken = iter([
        'Moving to Kitchen', 'kitchen or home', "don't go to kitchen", 'kitchenette',
        'kitchen', command, 'woah to kitchen', 'home',
    ])
    monkeypatch.setattr(waypoint_node.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(waypoint_node, 'time', SimpleNamespace(monotonic=lambda: 1.0))

    def hear(text):
        callback = navigator.create_subscription.call_args.args[2]
        callback(String(data=text))

    def spin_once(*args, **kwargs):
        try:
            message = next(spoken)
        except StopIteration:
            raise KeyboardInterrupt
        speech.get_subscription_count.return_value = int(message != 'kitchen')
        hear(message)

    def accept(pose):
        if pose is kitchen:
            speech.publish.assert_not_called()
            hear('Home')
            return True
        return False

    navigator.goToPose.side_effect = accept
    navigator.isTaskComplete.return_value = True
    navigator.getResult.return_value = waypoint_node.TaskResult.SUCCEEDED
    monkeypatch.setattr(waypoint_node.rclpy, 'spin_once', spin_once)

    with pytest.raises(KeyboardInterrupt):
        waypoint_node.listen_for_waypoints(navigator, {'kitchen': kitchen, 'home': home})
    assert [call.args[0] for call in navigator.goToPose.call_args_list] == [kitchen, home]
    speech.publish.assert_called_once_with(String(data='Moving to Kitchen'))
