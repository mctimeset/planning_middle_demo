from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

from tools.update_checkout import UpdateError, update_checkout


@unittest.skipUnless(shutil.which('git'), 'Git is required for checkout update tests')
class UpdateCheckoutTests(unittest.TestCase):
    def git(self, directory, *args):
        return subprocess.run(['git', *args], cwd=directory, check=True,
            capture_output=True, text=True, encoding='utf-8').stdout.strip()

    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.remote = self.root / 'remote.git'
        self.git(self.root, 'init', '--bare', '--initial-branch=main', str(self.remote))
        self.writer = self.root / 'writer'
        self.git(self.root, 'clone', str(self.remote), str(self.writer))
        self.configure(self.writer)
        (self.writer / 'README.txt').write_text('first\n', encoding='utf-8')
        (self.writer / '.gitignore').write_text('outputs/\n', encoding='utf-8')
        self.git(self.writer, 'add', '.')
        self.git(self.writer, 'commit', '-m', 'initial')
        self.git(self.writer, 'push', '-u', 'origin', 'main')
        self.checkout = self.root / 'co worker copy'
        self.git(self.root, 'clone', str(self.remote), str(self.checkout))
        self.configure(self.checkout)

    def configure(self, directory):
        self.git(directory, 'config', 'user.name', 'Update Test')
        self.git(directory, 'config', 'user.email', 'update-test@example.invalid')

    def advance_remote(self):
        (self.writer / 'README.txt').write_text('second\n', encoding='utf-8')
        self.git(self.writer, 'commit', '-am', 'remote update')
        self.git(self.writer, 'push', 'origin', 'main')
        return self.git(self.writer, 'rev-parse', 'HEAD')

    def test_fast_forward_preserves_ignored_run_data(self):
        target = self.advance_remote()
        output = self.checkout / 'outputs' / 'record.json'
        output.parent.mkdir()
        output.write_text('saved result', encoding='utf-8')
        revision = update_checkout(self.checkout)
        self.assertTrue(target.startswith(revision))
        self.assertEqual(self.git(self.checkout, 'rev-parse', 'HEAD'), target)
        self.assertEqual((self.checkout / 'README.txt').read_text(encoding='utf-8'), 'second\n')
        self.assertEqual(output.read_text(encoding='utf-8'), 'saved result')

    def test_dirty_checkout_preserves_local_edits(self):
        self.advance_remote()
        before = self.git(self.checkout, 'rev-parse', 'HEAD')
        (self.checkout / 'README.txt').write_text('local edits', encoding='utf-8')
        with self.assertRaisesRegex(UpdateError, '本地有修改'):
            update_checkout(self.checkout)
        self.assertEqual(self.git(self.checkout, 'rev-parse', 'HEAD'), before)
        self.assertEqual((self.checkout / 'README.txt').read_text(encoding='utf-8'), 'local edits')

    def test_untracked_files_stop_update(self):
        self.advance_remote()
        note = self.checkout / 'local-notes.txt'
        note.write_text('keep me', encoding='utf-8')
        with self.assertRaisesRegex(UpdateError, '未跟踪文件'):
            update_checkout(self.checkout)
        self.assertEqual(note.read_text(encoding='utf-8'), 'keep me')

    def test_feature_branch_is_not_switched_or_updated(self):
        self.git(self.checkout, 'switch', '-c', 'local-work')
        self.advance_remote()
        with self.assertRaisesRegex(UpdateError, '不在 main'):
            update_checkout(self.checkout)
        self.assertEqual(self.git(self.checkout, 'branch', '--show-current'), 'local-work')

    def test_unpublished_commits_are_preserved(self):
        self.advance_remote()
        (self.checkout / 'local.txt').write_text('local commit', encoding='utf-8')
        self.git(self.checkout, 'add', 'local.txt')
        self.git(self.checkout, 'commit', '-m', 'local work')
        before = self.git(self.checkout, 'rev-parse', 'HEAD')
        with self.assertRaisesRegex(UpdateError, '本地提交'):
            update_checkout(self.checkout)
        self.assertEqual(self.git(self.checkout, 'rev-parse', 'HEAD'), before)
        self.assertEqual((self.checkout / 'local.txt').read_text(encoding='utf-8'), 'local commit')

    def test_zip_directory_is_not_initialized_or_overwritten(self):
        directory = self.root / 'zip copy'
        directory.mkdir()
        with self.assertRaisesRegex(UpdateError, '不是 Git 克隆'):
            update_checkout(directory)
        self.assertFalse((directory / '.git').exists())
