"""
Schema of the mission database: creation, upgrade, runs and record times. No ROS imports.

Described for D in docs/interfaces/ros_interfaces.md 8.8. wall_ms, run_id, the runs table
and PRAGMA user_version were agreed with D on 12-22 (D-C2 #2 to #4); the names runs.id,
runs.wall_ms, runs.config_version and the version numbers are C provisional
(C 임의, 다른 파트 미합의).
"""

import sqlite3
import time

# 0: files written before 12-22 (no wall_ms, run_id, runs). Raise it with every change of
# a table or column that D reads, and describe the change in 8.8.
SCHEMA_VERSION = 1
STAMPED = ('events', 'dispatch_log', 'd_requests')  # tables with wall_ms and run_id

_TABLES = (
    'CREATE TABLE IF NOT EXISTS approvals(mid TEXT PRIMARY KEY, obs TEXT UNIQUE)',
    'CREATE TABLE IF NOT EXISTS events(seq INTEGER PRIMARY KEY, event TEXT, snapshot TEXT, '
    'wall_ms INTEGER, run_id TEXT)',
    'CREATE TABLE IF NOT EXISTS dispatch_log(seq INTEGER PRIMARY KEY, kind TEXT, '
    'now INTEGER, request TEXT UNIQUE, data TEXT, wall_ms INTEGER, run_id TEXT)',
    'CREATE TABLE IF NOT EXISTS runs(id TEXT PRIMARY KEY, env TEXT NOT NULL, '
    'wall_ms INTEGER NOT NULL, config_version TEXT)',
)

# Made with the first console request, as before (D knows it may be missing).
D_REQUESTS = (
    'CREATE TABLE IF NOT EXISTS d_requests(seq INTEGER PRIMARY KEY AUTOINCREMENT, '
    'now INTEGER, request TEXT, data TEXT, wall_ms INTEGER, run_id TEXT)')


def wall_ms():
    """Wall clock of this PC, UTC Unix ms. For records only, never for a decision."""
    return time.time_ns() // 1_000_000


def prepare(db, *, run_id, env, config_version):
    """
    Create or upgrade the tables and add this run, all in one transaction.

    db must be in autocommit mode (isolation_level=None). Old rows keep every value and
    get NULL in the new columns. On any error, or a kill halfway, SQLite rolls back and
    the file stays as it was. A file of a newer version is refused untouched.
    """
    with db:
        db.execute('BEGIN IMMEDIATE')
        version = db.execute('PRAGMA user_version').fetchone()[0]
        if version > SCHEMA_VERSION:
            raise sqlite3.DatabaseError(
                f'mission database has schema version {version}, this program knows up to '
                f'{SCHEMA_VERSION}: use the newer program or another file')
        for sql in _TABLES:
            db.execute(sql)
        for table in STAMPED:
            known = {row[1] for row in db.execute(f'PRAGMA table_info({table})')}
            for name, kind in (('wall_ms', 'INTEGER'), ('run_id', 'TEXT')):
                if known and name not in known:   # not known: no such table yet
                    db.execute(f'ALTER TABLE {table} ADD COLUMN {name} {kind}')
        if version != SCHEMA_VERSION:
            db.execute(f'PRAGMA user_version={SCHEMA_VERSION}')
        db.execute('INSERT INTO runs(id,env,wall_ms,config_version) VALUES (?,?,?,?)',
                   (run_id, env, wall_ms(), config_version))
