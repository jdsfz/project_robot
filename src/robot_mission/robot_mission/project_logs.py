"""Project-owned C logs. Run this module from the workspace for the CLI."""
import argparse
from datetime import datetime, timedelta
import json
import os
from pathlib import Path
import re
import shutil
import stat
import uuid

KINDS = ('gazebo', 'real', 'llm', 'p1', 'p2')
RETENTION_DAYS = 30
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


def expired(root, now, *, days=RETENTION_DAYS):
    """Preview only completed sessions, never traverse arbitrary project logs."""
    if root.parent.is_symlink() or root.is_symlink():
        return
    if not 1 <= days <= 36500:
        raise ValueError('days must be in 1..36500')
    cutoff = (now - timedelta(days=days)).timestamp()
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
                try:
                    info = mark.lstat()
                    if (stat.S_ISREG(info.st_mode) and info.st_size == len(run.name)
                            and info.st_mtime < cutoff and mark.read_bytes() == run.name.encode()):
                        yield run
                except (FileNotFoundError, NotADirectoryError):
                    continue


def audit(root, now, *, days=RETENTION_DAYS, budget_mib=None):
    """Estimate logical log bytes and optional budget overrun without deleting anything."""
    if root.parent.is_symlink() or root.is_symlink():
        raise ValueError('Refusing linked log root')
    if budget_mib is not None and budget_mib <= 0:
        raise ValueError('budget-mib must be positive')
    candidates = {path: 0 for path in expired(root, now, days=days)}
    totals = {kind: 0 for kind in (*KINDS, 'other')}
    legacy = 0

    def fail(error):
        raise error

    if root.exists():
        for directory, _, files in os.walk(root, followlinks=False, onerror=fail):
            path = Path(directory)
            parts = path.relative_to(root).parts
            group = parts[0] if parts and parts[0] in KINDS else 'other'
            size = 0
            for name in files:
                try:
                    info = (path / name).lstat()
                except FileNotFoundError:  # active log rotation
                    continue
                if stat.S_ISREG(info.st_mode):
                    size += info.st_size
            totals[group] += size
            if group == 'p1' and len(parts) >= 2 and re.fullmatch(r'\d{8}-\d{6}', parts[1]):
                legacy += size
            run = root.joinpath(*parts[:3])
            if run in candidates:
                candidates[run] += size
    used = sum(totals.values())
    limit = budget_mib * 1024**2 if budget_mib is not None else None
    eligible = sum(candidates.values())
    return dict(preview_only=True, days=days, bytes_by_kind=totals,
                legacy_p1_bytes=legacy, total_bytes=used, budget_bytes=limit,
                over_budget_bytes=max(0, used-limit) if limit is not None else None,
                expired_bytes=eligible, retained_bytes=used-eligible,
                expired_runs=sorted(str(path.relative_to(root)) for path in candidates))


def append_decision(run, record):
    with (run / 'events.jsonl').open('a', encoding='utf-8') as out:
        out.write(json.dumps(record, ensure_ascii=False) + '\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    cmds = parser.add_subparsers(dest='cmd', required=True)
    cmds.add_parser('new').add_argument('kind', choices=KINDS)
    cmds.add_parser('finish').add_argument('run', type=Path)
    cmds.add_parser('expired').add_argument('--delete', action='store_true')
    preview = cmds.add_parser('audit', help='Read-only size and retention preview')
    preview.add_argument('--days', type=int, default=RETENTION_DAYS)
    preview.add_argument('--budget-mib', type=int)
    args = parser.parse_args()
    if args.cmd == 'new':
        print(new_run(args.kind))
    elif args.cmd == 'finish':
        finish(args.run)
    elif args.cmd == 'audit':
        try:
            report = audit(log_root(), datetime.now(), days=args.days, budget_mib=args.budget_mib)
        except (ValueError, OSError) as error:
            parser.error(str(error))
        print(json.dumps(report, indent=2))
    else:
        for run in expired(log_root(), datetime.now()):
            print(run)
            if args.delete:
                shutil.rmtree(run)


if __name__ == '__main__':
    main()
