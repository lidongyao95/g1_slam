"""The batch runner's judgement of a finished run, and how a batch file expands into runs."""
import importlib.util
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('batch', ROOT / 'tests/batch.py')
batch = importlib.util.module_from_spec(spec)
spec.loader.exec_module(batch)

GOAL = {'name': 'case', 'run': 'sim nav --scene room --goal far'}
GOOD = {'goal_status': 4, 'contact': 'none', 'realtime_ratio_low': 0.99, 'min_clearance_m': 0.12}


class Domains(unittest.TestCase):
    def test_batches_start_right_after_the_accounts_own_domain(self):
        self.assertEqual(batch.default_first_domain({}), 75)
        self.assertEqual(batch.default_first_domain({'ROS_DOMAIN_ID': '10'}), 11)

    def test_domains_sharing_ports_with_other_programs_are_refused(self):
        self.assertIsNone(batch.check_domains(75, 10))
        self.assertIsNone(batch.check_domains(92, 10))
        self.assertIsNone(batch.check_domains(215, 10))
        self.assertIsNotNone(batch.check_domains(93, 10))
        self.assertIsNotNone(batch.check_domains(141, 3))
        self.assertIsNotNone(batch.check_domains(230, 10))
        self.assertIsNotNone(batch.check_domains(0, 3))


class Judge(unittest.TestCase):
    def test_reached_without_contact_passes(self):
        self.assertEqual(batch.judge(GOAL, GOOD, 0)[0], 'pass')

    def test_a_brush_still_passes_but_pressing_or_falling_fails(self):
        self.assertEqual(batch.judge(GOAL, dict(GOOD, contact='brush'), 0)[0], 'pass')
        self.assertEqual(batch.judge(GOAL, dict(GOOD, contact='collision'), 1)[0], 'fail')

    def test_reached_far_from_the_goal_is_a_failure(self):
        self.assertEqual(batch.judge(GOAL, dict(GOOD, final_goal_distance_m=.3), 0)[0], 'pass')
        self.assertEqual(batch.judge(GOAL, dict(GOOD, final_goal_distance_m=5.3), 0)[0], 'fail')
        self.assertEqual(batch.judge(GOAL, dict(GOOD, contact='fell'), 1)[0], 'fail')

    def test_expected_outcome_is_compared(self):
        aborted = dict(GOOD, goal_status=6)
        self.assertEqual(batch.judge(GOAL, aborted, 1)[0], 'fail')
        self.assertEqual(batch.judge(dict(GOAL, expect='aborted'), aborted, 1)[0], 'pass')
        self.assertEqual(batch.judge(GOAL, dict(GOOD, timeout=True), 1)[0], 'fail')

    def test_a_lagging_simulation_is_invalid_not_failed(self):
        self.assertEqual(batch.judge(GOAL, dict(GOOD, realtime_ratio_low=0.7, goal_status=6), 1)[0], 'invalid')

    def test_minimum_clearance_is_enforced_when_asked(self):
        case = dict(GOAL, min_clearance=0.05)
        self.assertEqual(batch.judge(case, GOOD, 0)[0], 'pass')
        self.assertEqual(batch.judge(case, dict(GOOD, min_clearance_m=0.02), 0)[0], 'fail')

    def test_missing_result_fails(self):
        self.assertEqual(batch.judge(GOAL, None, 1)[0], 'fail')

    def test_runs_without_a_goal_are_judged_by_exit_code(self):
        mapping = {'name': 'map', 'run': 'sim map --scene room --gantry'}
        self.assertEqual(batch.judge(mapping, None, 0)[0], 'pass')
        self.assertEqual(batch.judge(mapping, None, 1)[0], 'fail')


class Expand(unittest.TestCase):
    def test_repeat_makes_numbered_runs_and_stages_keep_their_order(self):
        stages = batch.expand({'stages': [
            {'name': 'maps', 'cases': [{'name': 'a', 'run': 'sim map'}]},
            {'name': 'navigation', 'cases': [{'name': 'b', 'run': 'sim nav --goal x', 'repeat': 3}]}]})
        self.assertEqual([name for name, _ in stages], ['maps', 'navigation'])
        self.assertEqual([run['index'] for run in stages[1][1]], [1, 2, 3])

    def test_the_scenario_suite_is_well_formed(self):
        import yaml
        suite = yaml.safe_load((ROOT / 'tests/scenarios/suite.yaml').read_text())
        names = [run['name'] for _, runs in batch.expand(suite) for run in runs]
        self.assertGreater(len(names), 20)
        for _, runs in batch.expand(suite):
            for run in runs:
                self.assertIn(run.get('expect', 'reached'), ('reached', 'canceled', 'aborted'))
                self.assertIn(run['run'].split()[0], ('sim', 'test'))


if __name__ == '__main__':
    unittest.main()
