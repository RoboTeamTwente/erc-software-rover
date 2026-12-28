import math

import pytest
from sensor_msgs.msg import JointState

from ackermann import Steering


@pytest.mark.parametrize('speed, rate', [
    (0.4, 0.4), (0.4, -0.4), (-0.4, 0.4), (0.5, 0.0),
    (0.0, 1.0), (0.0, -1.0), (0.1, 2.0), (0.3, 1.0)])
def test_wheels_follow_common_arc(speed, rate):
    steering = Steering(0.25, 0.30, 0.12)
    cmd = steering.command(speed, rate)
    state = JointState()
    for i, (name, (x, y)) in enumerate(steering.wheels.items()):
        angle = cmd.position[i]
        velocity = cmd.velocity[i] * 0.12
        assert velocity * math.cos(angle) == pytest.approx(speed - rate * y)
        assert velocity * math.sin(angle) == pytest.approx(rate * x)
        state.name.extend([name + '_wheel_joint', name + '_steer_joint'])
        state.position.extend([0.0, angle])
        state.velocity.extend([cmd.velocity[i], 0.0])
    assert steering.measured_twist(state) == pytest.approx((speed, rate))


def test_continuous_steering_crosses_full_turn_and_holds_on_stop():
    steering = Steering(0.25, 0.30, 0.12)
    steering.angles['fr'] = math.radians(350)
    cmd = steering.command(0.0, 1.0)
    assert math.degrees(cmd.position[1]) == pytest.approx(399.80557)
    assert cmd.velocity[0] < 0 < cmd.velocity[1]
    stopped = steering.command(0.0, 0.0)
    assert not any(stopped.velocity)
    assert stopped.position[1] == steering.angles['fr']
