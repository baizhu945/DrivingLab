"""Asset-free tests for continuous contact and planar impact response."""

import math
import unittest
from types import SimpleNamespace

import numpy as np

from driving_lab.physics.vehicle import Vehicle
from driving_lab.physics.vehicle_collision import CollisionBody, Prism


def wall(a, b, low=0.0, high=2.0):
    p, q = [a[0], low, a[1]], [b[0], low, b[1]]
    u, v = [a[0], high, a[1]], [b[0], high, b[1]]
    return np.array([[p, q, v], [p, v, u]])


class Obstacles:
    def __init__(self, triangles):
        self.triangles = np.asarray(triangles, dtype=float)

    def candidates(self, *bounds):
        return self.triangles


class CollisionTest(unittest.TestCase):
    def setUp(self):
        self.body = CollisionBody([Prism.box(0.0, 0.0, 2.0, 4.0, 0.1, 1.2)])
        self.car = Vehicle()
        self.barrier = Obstacles(wall((-12.0, 0.0), (12.0, 0.0)))
        self.dt = 0.05

    def move(self, start, dx, dz, yaw=0.0, heading=0.0, obstacles=None, ground=0.0):
        car = self.car
        x, z = start
        old = SimpleNamespace(x=x, z=z, heading=heading)
        car.x, car.z, car.heading = x + dx, z + dz, heading + yaw
        sn, cs = math.sin(car.heading), math.cos(car.heading)
        car.u, car.v = (dx * sn + dz * cs) / self.dt, (dx * cs - dz * sn) / self.dt
        car.yaw_rate = yaw / self.dt
        return self.body.resolve(car, old, obstacles or self.barrier, ground, self.dt)

    def test_thin_wall_stops_fast_front_and_back_impacts(self):
        for start, dz in ((-5.0, 9.0), (5.0, -9.0)):
            with self.subTest(side=start):
                hit = self.move((0, start), 0, dz)
                self.assertAlmostEqual(hit, 180.0)
                self.assertLess(abs(self.car.z - start), 3.01)
                self.assertGreater(abs(self.car.z), 2.0 - 1e-5)
                self.assertAlmostEqual(self.car.u, 0.0, places=6)
                self.assertAlmostEqual(self.car.yaw_rate, 0.0, places=6)

    def test_glancing_hit_keeps_tangent_travel_and_can_back_away(self):
        hit = self.move((0.0, -2.3), 1.0, 0.5)
        self.assertGreater(hit, 1.0)
        self.assertGreater(self.car.x, 0.75)
        self.assertLess(self.car.z, -1.99)
        self.assertGreater(self.car.v, 12.0)
        self.assertIsNone(self.move((self.car.x, self.car.z), 0.0, -0.2))

    def test_low_walls_and_overhead_clearance(self):
        self.assertIsNone(self.move((0.0, -3.0), 0.0, 2.0, ground=4.0))
        self.assertIsNone(
            self.move(
                (0.0, -3.0), 0.0, 2.0, obstacles=Obstacles(wall((-5.0, 0.0), (5.0, 0.0), 1.3, 3.0))
            )
        )
        self.assertIsNotNone(
            self.move(
                (0.0, -3.0), 0.0, 2.0, obstacles=Obstacles(wall((-5.0, 0.0), (5.0, 0.0), 0.11, 0.4))
            )
        )

    def test_one_corner_hit_turns_vehicle_away(self):
        post = Obstacles(wall((0.8, 0.0), (1.4, 0.0)))
        hit = self.move((0.0, -2.5), 0.0, 0.55, obstacles=post)
        self.assertGreater(hit, 0.0)
        # Braking the forward motion of the left bumper turns the car left.
        self.assertGreater(self.car.yaw_rate, 0.0)
        self.assertLess(math.hypot(self.car.u, self.car.v), 0.55 / self.dt)

    def test_turn_sweeps_front_corner_into_side_barrier(self):
        obstacle = Obstacles(wall((1.4, -4), (1.4, 4)))
        hit = self.move((0, 0), 0, 0, yaw=0.4, obstacles=obstacle)
        self.assertIsNotNone(hit)
        extent = math.sin(self.car.heading) * 2 + math.cos(self.car.heading)
        self.assertLessEqual(self.car.x + extent, 1.4002)

    def test_rotating_part_cannot_cross_and_return_between_ticks(self):
        self.body = CollisionBody([Prism.box(0.0, 0.0, 0.5, 4.0, 0.1, 1.0)])
        barrier = Obstacles(wall((1.98, -5), (1.98, 5)))
        hit = self.move((0.0, 0.0), 0.0, 0.0, heading=math.pi / 3, yaw=math.pi / 3, obstacles=barrier)
        self.assertIsNotNone(hit)
        self.assertGreater(hit, 0.0)

    def test_opposite_corner_reaches_wall_after_initial_corner_moves_away(self):
        initial = -0.02
        depth = 2 * math.cos(initial) + abs(math.sin(initial))
        hit = self.move((0.0, -depth), 0.0, 0.0, heading=initial, yaw=0.06)
        self.assertIsNotNone(hit)
        self.assertGreater(hit, 0.0)
        h = self.car.heading
        self.assertLessEqual(self.car.z + 2 * abs(math.cos(h)) + abs(math.sin(h)), 0.0001)

    def test_stationary_bumper_pivots_at_its_closing_endpoint(self):
        for gap in (0.0, 2e-6):
            hit = self.move((0.0, -2.0 - gap), 0.0, 0.0, yaw=0.025)
            self.assertIsNotNone(hit)
            sn, cs = math.sin(self.car.heading), math.cos(self.car.heading)
            self.assertLessEqual(self.car.z + abs(sn) + 2 * abs(cs), 0.0001)

    def test_opening_remains_passable_and_corner_is_enforced(self):
        gap = Obstacles(np.vstack((wall((-10.0, 0.0), (-1.1, 0.0)), wall((1.1, 0.0), (10.0, 0.0)))))
        self.assertIsNone(self.move((0.0, -3.0), 0.0, 6.0, obstacles=gap))
        corner = Obstacles(np.vstack((wall((-8.0, 0.0), (0.0, 0.0)), wall((0.0, 0.0), (0.0, -8.0)))))
        self.assertIsNotNone(self.move((-2.0, -3.0), 2.0, 2.0, obstacles=corner))
        sn, cs = math.sin(self.car.heading), math.cos(self.car.heading)
        self.assertLessEqual(self.car.x + abs(cs) + 2 * abs(sn), 0.0002)
        self.assertLessEqual(self.car.z + abs(sn) + 2 * abs(cs), 0.0002)

    def test_starting_overlap_is_repaired_without_impact(self):
        hit = self.move((0.0, -1.9), 0.0, 0.0)
        self.assertEqual(hit, 0.0)
        self.assertLessEqual(self.car.z, -2.0)
        self.assertIsNone(self.move((0.0, self.car.z), 0.1, 0.0))

    def test_repeated_contact_stays_on_original_side(self):
        x, z = 0.0, -2.15
        for i in range(50):
            self.move((x, z), 0.01, 0.03)
            x, z = self.car.x, self.car.z
        self.assertLessEqual(z, -2.0)
        self.assertGreater(x, 0.2)
