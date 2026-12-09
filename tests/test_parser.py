"""Unit tests for the Drone Program Parser."""

from __future__ import annotations

import time
import unittest

from drone_parser import (
    CustomStack,
    DroneProgramParser,
    Obstacle3D,
    ParserSyntaxError,
    StackUnderflowError,
)


class TestCustomStack(unittest.TestCase):
    def test_push_pop_peek_and_depth(self) -> None:
        stack: CustomStack[int] = CustomStack()
        self.assertTrue(stack.is_empty())

        stack.push(10)
        stack.push(20)
        self.assertEqual(stack.size, 2)
        self.assertEqual(stack.max_depth, 2)
        self.assertEqual(stack.peek(), 20)

        self.assertEqual(stack.pop(), 20)
        self.assertEqual(stack.pop(), 10)
        self.assertTrue(stack.is_empty())
        self.assertEqual(stack.max_depth, 2)

    def test_underflow_raises(self) -> None:
        stack: CustomStack[int] = CustomStack()
        with self.assertRaises(StackUnderflowError):
            stack.pop()
        with self.assertRaises(StackUnderflowError):
            stack.peek()


class TestDroneProgramParser(unittest.TestCase):
    def setUp(self) -> None:
        self.parser = DroneProgramParser()

    def test_basic_directional_moves(self) -> None:
        result = self.parser.parse("F10 R5 U3 B4 L2 D1")
        self.assertEqual(result.final_position, (3, 6, 2))
        self.assertEqual(result.total_distance, 25)

    def test_implicit_single_steps(self) -> None:
        result = self.parser.parse("F R U")
        self.assertEqual(result.final_position, (1, 1, 1))
        self.assertEqual(result.total_distance, 3)

    def test_nested_loops_displacement_vs_distance(self) -> None:
        result = self.parser.parse("U10 2(F5 3(R2 L2) B5)")
        self.assertEqual(result.final_position, (0, 0, 10))
        self.assertEqual(result.total_distance, 54)
        self.assertEqual(result.max_nesting_depth, 3)

    def test_zero_and_empty_blocks(self) -> None:
        result = self.parser.parse("F5 0(R100 U50) 10() B2")
        self.assertEqual(result.final_position, (0, 3, 0))
        self.assertEqual(result.total_distance, 7)

    def test_large_multiplier_performance(self) -> None:
        t0 = time.perf_counter()
        result = self.parser.parse("10000000(F5 R2)")
        elapsed = time.perf_counter() - t0

        self.assertEqual(result.final_position, (20000000, 50000000, 0))
        self.assertEqual(result.total_distance, 70000000)
        self.assertLess(elapsed, 0.05)

    def test_syntax_errors(self) -> None:
        invalid_scripts = [
            "2(F5 R2",      # Unclosed bracket
            "F5 R2)",        # Unmatched closing bracket
            "5 F10",         # Multiplier without bracket
            "-3(F5)",        # Negative multiplier
            "F-5",           # Negative step count
            "F5 X10",        # Unknown command
        ]
        for bad_script in invalid_scripts:
            with self.subTest(script=bad_script):
                with self.assertRaises(ParserSyntaxError):
                    self.parser.parse(bad_script)

    def test_obstacle_collision_detection_and_fast_forward(self) -> None:
        obstacle = Obstacle3D(
            name="Restricted Tower",
            min_x=-2,
            max_x=2,
            min_y=495,
            max_y=505,
            min_z=0,
            max_z=20,
        )
        # 1,000 iterations of F10 reaches Y=10,000; collision happens at Y=495..500 (50th iteration)
        result = self.parser.parse("U10 1000(F10)", obstacles=[obstacle])
        self.assertFalse(result.is_safe)
        assert result.collision is not None
        self.assertEqual(result.collision.obstacle_name, "Restricted Tower")
        self.assertEqual(result.collision.segment_start, (0, 490, 10))
        self.assertEqual(result.collision.segment_end, (0, 500, 10))

    def test_obstacle_safe_path_fast_forward(self) -> None:
        obstacle = Obstacle3D(
            name="High Altitude Zone",
            min_x=-100,
            max_x=100,
            min_y=-100,
            max_y=100,
            min_z=50,
            max_z=100,
        )
        result = self.parser.parse("100000(F2 B2 R2 L2)", obstacles=[obstacle])
        self.assertTrue(result.is_safe)
        self.assertEqual(result.final_position, (0, 0, 0))
        self.assertEqual(result.total_distance, 800000)


if __name__ == "__main__":
    unittest.main()
