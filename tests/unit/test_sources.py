"""The commits shared/setup_deps.sh fetches are the ones recorded as git submodules.

setup fetches each third-party source by commit from its own list, so that a copy of the
project without .git can be set up too. A submodule moved to a new commit without the list
would build one version on the developer's computer and another everywhere else.
"""
import re
import subprocess
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def listed():
    text = (ROOT / 'shared/setup_deps.sh').read_text()
    block = text[text.index('sources=('):]
    block = block[:block.index('\n)')]
    return {name: (repository, commit)
            for name, repository, commit in re.findall(r'"(\S+) (\S+) ([0-9a-f]{40})"', block)}


class Sources(unittest.TestCase):
    def test_list_names_every_submodule_in_gitmodules(self):
        modules = (ROOT / '.gitmodules').read_text()
        paths = re.findall(r'path = \.deps/src/(\S+)', modules)
        urls = re.findall(r'url = https://github\.com/(\S+?)\.git', modules)
        self.assertEqual(dict(zip(paths, urls)), {name: repository for name, (repository, _) in listed().items()})

    @unittest.skipUnless((ROOT / '.git').exists(), 'a plain copy has no submodule entries to compare with')
    def test_commits_equal_the_submodule_entries(self):
        tree = subprocess.check_output(['git', 'ls-tree', 'HEAD', '.deps/src/'], cwd=ROOT, text=True)
        recorded = {line.split()[3].split('/')[-1]: line.split()[2] for line in tree.splitlines()}
        self.assertEqual(recorded, {name: commit for name, (_, commit) in listed().items()})

    def test_controller_build_expects_the_same_commits(self):
        text = (ROOT / 'sim/build_controller.py').read_text()
        expected = dict(re.findall(r"'(\w+)':'([0-9a-f]{40})'", text))
        self.assertTrue(expected)
        commits = {name: commit for name, (_, commit) in listed().items()}
        self.assertEqual(expected, {name: commits.get(name) for name in expected})


if __name__ == '__main__':
    unittest.main()
