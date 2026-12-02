import math
import unittest

from ship_landing.algorithms.guidance import ConstantSpeedCommand, net_acceleration


class ConstantSpeedCommandTest(unittest.TestCase):
    def test_turn_with_acceleration_along_command(self):
        # 加速度同时含指令切向和纵向分量，测试 N-D 平面内的一整圈。
        speed = 50.
        command = ConstantSpeedCommand((speed, 0., 0.))
        dt = .02
        rate = 2 * math.pi / (1000 * dt)
        for index in range(1000):
            angle = index * dt * rate
            acceleration = (12 * math.cos(angle) - speed * rate * math.sin(angle), 0.,
                            12 * math.sin(angle) + speed * rate * math.cos(angle))
            velocity = command.advance(acceleration, dt)
            expected_angle = (index + 1) * dt * rate
            expected = (speed * math.cos(expected_angle), 0., speed * math.sin(expected_angle))
            self.assertLess(math.dist(velocity, expected), 1e-9)
            self.assertAlmostEqual(math.hypot(*velocity), speed, places=12)

    def test_level_flight_and_zero_interval(self):
        initial = (0., 50., 0.)
        command = ConstantSpeedCommand(initial)
        self.assertEqual(command.advance(net_acceleration((0., 0., -1.)), .02), initial)
        self.assertEqual(command.advance((0., 6., 0.), .02), initial)
        self.assertEqual(command.advance((10., 0., 4.), 0.), initial)
