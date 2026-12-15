"""Update a clean main checkout without replacing local work."""
from pathlib import Path
import subprocess
import sys


class UpdateError(RuntimeError):
    pass


def _git(directory, *args, check=True):
    try:
        result = subprocess.run(
            ['git', *args], cwd=directory, capture_output=True,
            text=True, encoding='utf-8', errors='replace')
    except FileNotFoundError as exc:
        raise UpdateError('未找到 Git，请先安装 Git 并加入 PATH。') from exc
    if check and result.returncode:
        raise UpdateError((result.stderr or result.stdout).strip())
    return result


def update_checkout(directory):
    directory = Path(directory).resolve()
    root = _git(directory, 'rev-parse', '--show-toplevel', check=False)
    if root.returncode or Path(root.stdout.strip()).resolve() != directory:
        raise UpdateError('当前目录不是 Git 克隆的项目根目录。请先克隆项目，保留原目录。')
    branch = _git(directory, 'symbolic-ref', '--quiet', '--short', 'HEAD', check=False)
    if branch.stdout.strip() != 'main':
        raise UpdateError('当前不在 main 分支。请先保存分支工作，再切换到 main。')
    if _git(directory, 'status', '--porcelain', '--untracked-files=normal').stdout.strip():
        raise UpdateError('本地有修改或未跟踪文件。请先提交或另存后再更新；未覆盖任何文件。')
    _git(directory, 'fetch', 'origin', 'main')
    target = _git(directory, 'rev-parse', 'FETCH_HEAD').stdout.strip()
    ancestry = _git(directory, 'merge-base', '--is-ancestor', 'HEAD', target, check=False)
    if ancestry.returncode not in (0, 1):
        raise UpdateError(ancestry.stderr.strip() or '无法核对提交关系，请检查本地 Git 仓库。')
    if ancestry.returncode:
        raise UpdateError('main 含有远端没有的本地提交，请先人工核对；本地提交已保留。')
    _git(directory, 'merge', '--ff-only', target)
    return _git(directory, 'rev-parse', '--short', 'HEAD').stdout.strip()


def main():
    print('正在检查并更新 main 分支……', flush=True)
    try:
        revision = update_checkout(Path(__file__).resolve().parents[2])
    except UpdateError as exc:
        print('更新未完成：' + str(exc), file=sys.stderr)
        return 1
    print('已更新到 ' + revision)
    print('请重新启动工作台，并使用新打开的浏览器页面。')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
