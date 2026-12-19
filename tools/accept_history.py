"""仅在交接基线、暂存区和工作树核对通过时接入本地 bundle，不写工作树。"""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
BASE = 'f7c038bcfe4e8398a619696b16b9aeca288b113a'
BUNDLE = ROOT/'Jibot1-handoff.bundle'


def git(*args, env=None):
    return subprocess.check_output(['git', *args], cwd=ROOT, env=env, text=True).strip()


def main():
    if git('rev-parse','HEAD') != BASE or git('symbolic-ref','--short','HEAD') != 'main':
        raise SystemExit('分支或基线已变化，未接入。')
    git('diff','--cached','--quiet',BASE)
    git('bundle','verify',str(BUNDLE))
    tip = git('bundle','list-heads',str(BUNDLE),'refs/heads/main').split()[0]
    git('fetch','--no-tags','--no-write-fetch-head',str(BUNDLE),'refs/heads/main')
    git('merge-base','--is-ancestor',BASE,tip)
    with tempfile.TemporaryDirectory() as tmp:
        env = dict(os.environ, GIT_INDEX_FILE=str(Path(tmp)/'index'))
        git('read-tree',tip,env=env)
        git('add','-A',env=env)
        if git('write-tree',env=env) != git('rev-parse',tip+'^{tree}'):
            raise SystemExit('工作区与交接包不一致，不更改分支或暂存区。')
    git('diff','--cached','--quiet',BASE)
    git('update-ref','-m','接入已核对的本地交接提交','HEAD',tip,BASE)
    git('read-tree',tip)
    print(git('log','--oneline',BASE+'..HEAD'))
    print(git('status','--short'))


if __name__ == '__main__':
    main()
