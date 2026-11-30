"""local.conf gives an account its ROS domain and parallel runs; the environment still wins."""
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


class LocalSettings(unittest.TestCase):
    def setUp(self):
        self.repo = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.repo)
        (self.repo / 'shared').mkdir()
        shutil.copy(ROOT / 'shared/local.sh', self.repo / 'shared/local.sh')

    def load(self, conf=None, **environment):
        if conf is not None:
            (self.repo / 'local.conf').write_text(conf)
        script = 'set -eu; source shared/local.sh; echo "${ROS_DOMAIN_ID:-none} ${G1_JOBS:-none}"'
        done = subprocess.run(['bash', '-c', script], cwd=self.repo, text=True, capture_output=True,
                              env={'PATH': '/usr/bin:/bin', **environment}, check=True)
        return done.stdout.strip(), done.stderr

    def test_without_the_file_nothing_is_set(self):
        self.assertEqual(self.load()[0], 'none none')

    def test_the_file_sets_domain_and_jobs(self):
        self.assertEqual(self.load('# mine\nROS_DOMAIN=30   # first of my range\nJOBS = 3\n')[0], '30 3')

    def test_the_environment_wins_and_the_difference_is_said(self):
        values, said = self.load('ROS_DOMAIN=30\n', ROS_DOMAIN_ID='12')
        self.assertEqual(values, '12 none')
        self.assertIn('local.conf', said)

    def test_runs_started_by_a_batch_stay_quiet(self):
        self.assertEqual(self.load('ROS_DOMAIN=30\n', ROS_DOMAIN_ID='31', G1_LOCAL_SAID='1')[1], '')


if __name__ == '__main__':
    unittest.main()
