import unittest

from road_plan import home, plan, roads


DOCKS = [(2125, 1200), (1200, 2100), (1200, 350), (350, 1200)]
CODE = "654+312+456+123"


class RoadPlanTest(unittest.TestCase):
    def assert_moves(self, lines, start, blocked):
        pose = start
        visited = []
        closed = [roads()[road - 1] for road in blocked]
        for line in lines:
            if not line.startswith("MOVE "):
                continue
            x, y, yaw = map(int, line.split()[1:])
            px, py, pyaw = pose
            with self.subTest(pose=pose, target=(x, y, yaw)):
                if (x, y) == (px, py):
                    self.assertNotEqual(pyaw, yaw)
                    self.assertNotIn((x, y), DOCKS[1:])
                else:
                    self.assertEqual(pyaw, yaw)
                    self.assertTrue(x == px or y == py)
                    for x1, y1, x2, y2 in closed:
                        if y1 == y2 == y == py:
                            self.assertTrue(max(x, px) <= x1 or min(x, px) >= x2)
                        if x1 == x2 == x == px:
                            self.assertTrue(max(y, py) <= y2 or min(y, py) >= y1)
            pose = (x, y, yaw)
            visited.append(pose)
        return visited

    def test_ids_agree_with_map_order(self):
        self.assertEqual(12, len(set(roads())))
        self.assertEqual((350, 2100, 1200, 2100), roads()[0])
        self.assertEqual((1200, 350, 2125, 350), roads()[5])
        self.assertEqual((350, 2100, 350, 1200), roads()[6])
        self.assertEqual((2125, 1200, 2125, 350), roads()[-1])

    def test_home_to_qr_both_zones_and_detour(self):
        for zone, direct, alternate in ((1, 9, 2), (2, 12, 6)):
            with self.subTest(zone=zone):
                direct_path = plan(zone, [], "", DOCKS)
                self.assertEqual("MOVE 2125 1200 0", direct_path[-1])
                self.assertTrue(all(line.startswith("MOVE ") for line in direct_path))
                detour = plan(zone, [direct], "", DOCKS)
                self.assertGreater(len(detour), len(direct_path))
                moves = self.assert_moves(detour, home(zone), [direct])
                self.assertIn((1200, 1200, 0), moves)
                self.assertEqual((2125, 1200, 0), moves[-1])
                with self.assertRaisesRegex(ValueError, "无可通行路径"):
                    plan(zone, [direct, alternate], "", DOCKS)

    def test_direct_raw_trip_both_starts_and_closures(self):
        for zone, exit_roads in ((1,[2,9]),(2,[6,12])):
            for blocked in [[]]+[[i] for i in range(1,13)]:
                path=plan(zone,blocked,"",DOCKS,to_raw=True)
                self.assertTrue(all(s.startswith("MOVE ") and s.endswith(" 0") for s in path))
                self.assertEqual(self.assert_moves(path,home(zone),blocked)[-1],(1200,2100,0))
            with self.assertRaisesRegex(ValueError,"无可通行路径"):
                plan(zone,exit_roads,"",DOCKS,to_raw=True)
        docks=DOCKS.copy()
        docks[1]=(1225,2075)
        self.assertEqual(plan(1,[],"",docks,to_raw=True)[-1],"MOVE 1225 2075 0")

    def test_calibrated_turntable_clearance(self):
        cfg = dict(body_mm=280, margin_mm=15, yaw_limit=3)
        docks = DOCKS.copy()
        docks[1] = (1200, 2150)
        for zone in (1, 2):
            for blocked in [[]] + [[i] for i in range(1, 13)]:
                path = plan(zone, blocked, "", docks, to_raw=True, **cfg)
                self.assertEqual(self.assert_moves(path, home(zone), blocked)[-1], (1200, 2150, 0))
                race = plan(zone, blocked, CODE, docks, **cfg)
                moves = self.assert_moves(race, (2125, 1200, 0), blocked)
                self.assertEqual(moves.count((1200, 2150, 0)), 2)
                self.assertEqual(moves[-1], (350, 1200, 90))
        with self.assertRaisesRegex(ValueError, "无可通行路径"):
            plan(1, [2, 9], "", docks, to_raw=True, **cfg)
        for params in ({}, dict(cfg, body_mm=300), dict(cfg, margin_mm=17), dict(cfg, yaw_limit=4)):
            with self.assertRaisesRegex(ValueError, "Y≤2125"):
                plan(1, [], "", docks, to_raw=True, **params)
        for y in (2175, 2200):
            docks[1] = (1200, y)
            for code in ("", CODE):
                with self.assertRaisesRegex(ValueError, f"Y={y}.*163 mm.*Y≤2150"):
                    plan(1, [], code, docks, to_raw=not code, **cfg)
            self.assertEqual(plan(1, [], "", docks, **cfg)[-1], "MOVE 2125 1200 0")

    def test_debug_approach_only_on_last_outward_step(self):
        cfg = dict(to_raw=True, approach=True, body_mm=280)
        for zone in (1, 2):
            for y in (2151, 2160, 2175, 2200, 2225, 2250):
                docks = [DOCKS[0], (1225, y), *DOCKS[2:]]
                path = plan(zone, [], "", docks, **cfg)
                self.assertEqual(path[-2:], ["MOVE 1225 2100 0", f"MOVE 1225 {y} 0"])
                self.assertTrue(all(s.startswith("MOVE ") and s.endswith(" 0") for s in path))
            with self.assertRaises(ValueError):
                plan(zone, [2], "", docks, **cfg)  # X=1225 lies on closed road 2
            with self.assertRaises(ValueError):
                plan(zone, [], CODE, docks, approach=True)
            with self.assertRaisesRegex(ValueError, "Y≤2150"):
                plan(zone, [], CODE, docks, body_mm=280)
        with self.assertRaisesRegex(ValueError, "无可通行路径"):
            plan(1, [2,9], "", [DOCKS[0], (1200,2200), *DOCKS[2:]], **cfg)

    def test_clearance_follows_chassis_not_travel_direction(self):
        # At result yaw 90, X is lateral. At process yaw 180, Y is lateral.
        docks = [*DOCKS[:2], (1200, 315), (315, 1200)]
        path = plan(1, [], CODE, docks, body_mm=280)
        self.assertIn("MOVE 315 1200 90", path)
        self.assertIn("MOVE 1200 315 180", path)
        with self.assertRaisesRegex(ValueError, "无可通行路径"):
            plan(1, [], CODE, docks, body_mm=300)

    def test_two_batches_use_same_action_templates_and_second_layer_color(self):
        lines = plan(1, [], CODE, DOCKS)
        actions = [line for line in lines if not line.startswith("MOVE ")]
        self.assertEqual([
            "PICK 1 6", "PICK 2 5", "PICK 3 4", "ALIGN",
            "PLACE 1 3 0", "PLACE 2 1 0", "PLACE 3 2 0",
            "TAKE 1 3", "TAKE 2 1", "TAKE 3 2", "ALIGN",
            "PLACE 1 3 1", "PLACE 2 1 1", "PLACE 3 2 1",
            "PICK 1 4", "PICK 2 5", "PICK 3 6", "ALIGN",
            "PLACE 1 1 0", "PLACE 2 2 0", "PLACE 3 3 0",
            "TAKE 1 1", "TAKE 2 2", "TAKE 3 3", "ALIGN",
            "PLACE 1 2 2", "PLACE 2 1 2", "PLACE 3 3 2",
        ], actions)

    def test_both_stations_reached_with_correct_yaw_and_no_closed_road(self):
        for zone, inactive in ((1, [6, 12]), (2, [2, 9])):
            for blocked in range(1, 13):
                with self.subTest(zone=zone, blocked=blocked):
                    sequence = plan(zone, [blocked], CODE, DOCKS)
                    moves = self.assert_moves(sequence, (2125, 1200, 0), [blocked] + inactive)
                    self.assertEqual((350, 1200, 90), moves[-1])
                    self.assertEqual(2, moves.count((1200, 350, 180)))
                    self.assertEqual(2, moves.count((350, 1200, 90)))

    def test_dock_connectors_respect_calibration_and_closures(self):
        adjusted = [*DOCKS[:2], (1200, 400), DOCKS[3]]
        lines = plan(1, [], CODE, adjusted)
        self.assertEqual(2, lines.count("MOVE 1200 400 180"))
        with self.assertRaisesRegex(ValueError, "无可通行路径"):
            plan(1, [11], CODE, adjusted)
        with self.assertRaisesRegex(ValueError, "无可通行路径"):
            plan(2, [4, 12], CODE, DOCKS)

    def test_invalid_input_raises_value_error(self):
        for code in ("654+312+123+123", "654+111+456+123", "654+312+456+123\n",
                     "654+312+456", None):
            with self.subTest(code=code), self.assertRaises(ValueError):
                plan(1, [], code, DOCKS)
        for zone, blocked, docks in ((0, [], DOCKS), (True, [], DOCKS), (1, [13], DOCKS),
                                     (1, ["9"], DOCKS), (1, [], DOCKS[:3])):
            with self.subTest(zone=zone, blocked=blocked, docks=docks), self.assertRaises(ValueError):
                plan(zone, blocked, CODE, docks)


if __name__ == "__main__":
    unittest.main()
