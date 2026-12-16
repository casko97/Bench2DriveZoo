import math

from team_code.standin_driver import RouteFollower, shift_left


def drive(points, seconds, speed=8.):
    follower, x, y, yaw, v, worst = RouteFollower(points, speed), 0., 1., 0., 0., 0.
    for tick in range(int(seconds * 20)):
        steer, throttle, brake = follower.step(x, y, math.degrees(yaw), v)
        assert -1 <= steer <= 1 and 0 <= throttle <= .75 and 0 <= brake <= 1
        v = max(v + (4 * throttle - 8 * brake - .1 * v) * .05, 0.)
        yaw += v / 2.9 * math.tan(steer * math.radians(70)) * .05
        x, y = x + v * math.cos(yaw) * .05, y + v * math.sin(yaw) * .05
        if tick > 100:
            worst = max(worst, min(math.dist(p, (x, y)) for p in points))
    return x, y, v, worst


def test_follows_straight_route_at_speed():
    x, y, v, worst = drive([(float(i), 0.) for i in range(300)], 15)
    assert x > 80 and 7 < v < 9 and worst < .7


def test_follows_right_and_left_bends():
    for sign in (1, -1):
        points = [(float(i), 0.) for i in range(40)]
        points += [(40 + 10 * math.sin(a / 10), sign * (10 - 10 * math.cos(a / 10))) for a in range(1, 16)]
        points += [(50., sign * (10. + i)) for i in range(1, 200)]
        x, y, v, worst = drive(points, 16)
        assert sign * y > 20 and worst < 1.2


def test_left_shift_is_towards_negative_y_when_driving_along_x():
    assert shift_left([(0., 0.), (1., 0.), (2., 0.)], .5) == [(0., -.5), (1., -.5), (2., -.5)]


def test_recorded_controls_are_read_in_order(tmp_path):
    import json
    from team_code.standin_driver import recorded_controls
    rows = [{'kind': 'frame'}] + [{'kind': 'submitted_control', 'submitted_command': {'steer': i, 'throttle': .5, 'brake': 0., 'gear': 0}}
                                  for i in range(3)]
    (tmp_path / 't').write_text('\n'.join(json.dumps(r) for r in rows))
    assert recorded_controls(tmp_path / 't') == [(0, .5, 0.), (1, .5, 0.), (2, .5, 0.)]
