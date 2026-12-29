"""Project-owned C logs. Run this module from the workspace for the CLI."""
import argparse
from datetime import datetime, timedelta
import json
from pathlib import Path
import re
import shutil
import uuid

KINDS = ('gazebo', 'real', 'llm')
MARK = '.c-log-complete'


def log_root():
    for folder in (Path.cwd(), *Path.cwd().parents):
        if (folder / 'src/robot_mission/package.xml').is_file():
            return folder / 'log/C'
    raise FileNotFoundError('Run from the project workspace')


def new_run(kind, *, root=None, now=None):
    if kind not in KINDS:
        raise ValueError(kind)
    root = root or log_root()
    now = now or datetime.now()
    if root.parent.is_symlink() or root.is_symlink():
        raise ValueError('Refusing linked log root')
    parent = root
    for part in (kind, now.date().isoformat()):
        parent /= part
        if parent.is_symlink():
            raise ValueError('Refusing linked log path')
        parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    run = parent / (now.strftime('%H%M%S-') + uuid.uuid4().hex[:10])
    run.mkdir(mode=0o700)
    return run


def finish(run):
    # Only automatically allocated sessions get a retention marker.
    with (run / MARK).open('x') as out:
        out.write(run.name)


def expired(root, now):
    """Preview only completed sessions, never traverse arbitrary project logs."""
    if root.parent.is_symlink() or root.is_symlink():
        return
    cutoff = (now - timedelta(days=30)).timestamp()
    for kind in KINDS:
        base = root / kind
        if base.is_symlink() or not base.is_dir():
            continue
        for day in base.iterdir():
            if day.is_symlink() or not day.is_dir() or not re.fullmatch(r'\d{4}-\d\d-\d\d', day.name):
                continue
            for run in day.iterdir():
                if run.is_symlink() or not re.fullmatch(r'\d{6}-[0-9a-f]{10}', run.name):
                    continue
                mark = run / MARK
                if (mark.is_file() and not mark.is_symlink() and mark.stat().st_mtime < cutoff
                        and mark.read_text() == run.name):
                    yield run


def append_decision(run, record):
    with (run / 'events.jsonl').open('a', encoding='utf-8') as out:
        out.write(json.dumps(record, ensure_ascii=False) + '\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    cmds = parser.add_subparsers(dest='cmd', required=True)
    cmds.add_parser('new').add_argument('kind', choices=KINDS)
    cmds.add_parser('finish').add_argument('run', type=Path)
    cmds.add_parser('expired').add_argument('--delete', action='store_true')
    args = parser.parse_args()
    if args.cmd == 'new':
        print(new_run(args.kind))
    elif args.cmd == 'finish':
        finish(args.run)
    else:
        for run in expired(log_root(), datetime.now()):
            print(run)
            if args.delete:
                shutil.rmtree(run)


if __name__ == '__main__':
    main()
