import math
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace as NS

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from vehicle_state_replay_capture import check_case_windows, collect, normalize


def state(x, y, theta, speed, frame='map'):
    return NS(header=NS(frame_id=frame), car_state=NS(x=x, y=y, theta=theta), v=speed, V=speed)


def window(step, start, end, complete=True):
    return dict(step=step, start_ns=start, end_ns=end, capture_complete=complete)


class CaptureTests(unittest.TestCase):
    def test_inverse_rotation_and_speed(self):
        for backend in ('ros1-eskf', 'ros1-mapper', 'ros2-ins'):
            got = normalize(state(0, -2, 0, 3), backend, 0, 'map', NS(Vd=0))
            self.assertAlmostEqual(got['east_m'], 2)
            self.assertAlmostEqual(got['north_m'], 0)
            self.assertAlmostEqual(got['heading_rad'], math.pi / 2)
            self.assertEqual(got['speed_mps'], 3)

    def test_mapper_nonplanar_is_not_normalized(self):
        with self.assertRaises(ValueError):
            normalize(state(0, 0, 0, 2), 'ros1-mapper', 90, 'map', NS(Vd=1))

    def test_silence_missing_and_ambiguity_distinguished(self):
        records = [(1, 'in', NS()), (11, 'in', NS()), (12, 'out', state(1, 0, 0, 1)),
                   (21, 'in', NS()), (22, 'out', state(1, 0, 0, 1)), (23, 'out', state(2, 0, 0, 1))]
        windows = [window(0, 0, 10), window(1, 10, 20), window(2, 20, 30), window(3, 30, 40, False)]
        rows, gaps = collect(records, windows, 'ros2-ins', 90, 'map', 'in', 'out')
        self.assertEqual([r['step'] for r in rows], [0, 1])
        self.assertIsNone(rows[0]['state'])
        self.assertEqual(rows[1]['state']['east_m'], 1)
        self.assertEqual([g['step'] for g in gaps], [2, 3])

    def test_overlapping_windows_and_wrong_frame(self):
        with self.assertRaises(ValueError):
            collect([], [window(0, 0, 10), window(1, 9, 20)], 'ros2-ins', 90, 'map', 'in', 'out')
        rows, gaps = collect([(1, 'in', NS()), (2, 'out', state(0, 0, 0, 0, 'wrong'))],
                             [window(0, 0, 10)], 'ros2-ins', 90, 'map', 'in', 'out')
        self.assertEqual(rows, [])
        self.assertEqual(gaps[0]['reason'], 'unexpected state frame')

    def test_windows_match_frozen_steps(self):
        case = dict(schema='fsac.vehicle_state_replay_case/v1', frame='enu', expected=[{'step': 0}])
        check_case_windows(case, [window(0, 0, 10)])
        with self.assertRaises(ValueError):
            check_case_windows(case, [window(0, 0, 10), window(1, 10, 20)])

    def test_outside_window_cannot_be_ignored(self):
        for stamp in (0, 10):
            with self.assertRaises(ValueError):
                collect([(stamp, 'out', state(0, 0, 0, 0))], [window(0, 1, 10)],
                        'ros2-ins', 90, 'map', 'in', 'out')

    def test_output_before_input_is_missing(self):
        rows, gaps = collect([(1, 'out', state(0, 0, 0, 0)), (2, 'in', NS())],
                             [window(0, 0, 10)], 'ros2-ins', 90, 'map', 'in', 'out')
        self.assertEqual(rows, [])
        self.assertEqual(gaps[0]['reason'], 'output precedes recorded input')


if __name__ == '__main__':
    unittest.main()
