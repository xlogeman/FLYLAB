#!/usr/bin/env python3
"""检查 raw_recorder 各 run 的状态; --recover 把中断的 bag 拷贝到别处重建索引, 原件绝不改动。

状态判定靠 manifest.json + flock (与 BagSink 的 RunLock 同一把锁): 锁抢不到 = writer 还活着;
抢得到且 state=recording = 进程中断。恢复流程: db3 连同遗留的 -wal/-journal 一起拷出 →
wal_checkpoint + integrity_check → rosbag2 reindex → 全量回读校验, 全过才交付 recovered_copy。
"""
import argparse
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import shutil
import sqlite3
import sys
import tempfile


@contextmanager
def locked(run):
    fd = os.open(run, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('active') from None
        yield
    finally:
        os.close(fd)


def inspect(run):
    try:
        with locked(run):
            info = json.loads((run/'manifest.json').read_text())
            if info['state'] == 'recording':
                return 'interrupted' if 'writer_pid' in info else 'legacy_unverified'
            if not (run/'bag/metadata.yaml').is_file():
                return info.get('stop_reason', 'missing_metadata')
            return info['state']
    except RuntimeError as exc:
        return str(exc)
    except (OSError, ValueError, KeyError, TypeError):
        return 'invalid_manifest'


def recover(run, output, reserve_mb=5120):
    import rosbag2_py
    if reserve_mb < 0:
        raise ValueError('Negative reserve')
    with locked(run):
        info = json.loads((run/'manifest.json').read_text())
        if 'writer_pid' not in info:
            raise ValueError('Legacy run has no verifiable writer lock')
        source = run/'bag'
        if source.is_symlink() or not source.is_dir():
            raise ValueError('Missing bag directory or unsafe symlink')
        dbs = list(source.glob('*.db3'))
        if len(dbs) != 1 or dbs[0].name != 'bag_0.db3':
            raise ValueError('Expected a single raw_recorder bag_0.db3')
        files = [source/('bag_0.db3'+s) for s in ('', '-wal', '-journal')]
        if any(p.is_symlink() or (p.exists() and not p.is_file()) for p in files):
            raise ValueError('Invalid source database')
        files = [p for p in files if p.is_file()]
        output = output.resolve()
        if run.resolve() in (output, *output.parents):
            raise ValueError('Choose an output directory outside the original run')
        needed = sum(p.stat().st_size for p in files)*2 + (reserve_mb << 20)
        if shutil.disk_usage(output).free < needed:
            raise ValueError('Insufficient space for recovery copy and reserve')
        result = Path(tempfile.mkdtemp(prefix='recovered_', dir=output))
        bag = result/'bag'
        bag.mkdir()
        for p in files:
            shutil.copyfile(p, bag/p.name)
        con = sqlite3.connect(bag/'bag_0.db3')
        try:
            con.execute('PRAGMA trusted_schema=OFF')
            con.execute('PRAGMA wal_checkpoint(TRUNCATE)')
            if con.execute('PRAGMA integrity_check').fetchall() != [('ok',)]:
                raise ValueError('SQLite integrity check failed')
            count = con.execute('SELECT count(*) FROM messages').fetchone()[0]
            if not count:
                raise ValueError('No committed messages')
        finally:
            con.close()
        opts = rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3')
        rosbag2_py.Reindexer().reindex(opts)
        reader = rosbag2_py.SequentialReader()
        reader.open(opts, rosbag2_py.ConverterOptions('', ''))
        read = 0
        while reader.has_next():
            reader.read_next()
            read += 1
        if read != count or not (bag/'metadata.yaml').is_file():
            raise ValueError('ROSBag2 readback mismatch')
        report = dict(source=str(run.resolve()), source_manifest=info, readable_messages=read,
                      state='recovered_copy')
        (result/'recovery.json').write_text(json.dumps(report, indent=2, ensure_ascii=False))
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('path', type=Path, help='Session, recorder directory or individual run')
    parser.add_argument('--recover', action='store_true', help='Copy and reindex one inactive run')
    parser.add_argument('--output', type=Path, help='Existing parent directory for recovery')
    parser.add_argument('--min-free-mb', type=int, default=5120)
    args = parser.parse_args()
    run = args.path
    if args.recover:
        if not (run/'manifest.json').is_file():
            parser.error('Specify one event_N or continuous_N directory')
        print(recover(run, args.output or run.parent, args.min_free_mb))
        return
    if (run/'recorder').is_dir():
        run = run/'recorder'
    if (run/'manifest.json').is_file():
        runs = [run]
    else:
        runs = [p for p in sorted(run.iterdir()) if p.name.startswith(('continuous_', 'event_'))]
    for path in runs:
        print(inspect(path), path)


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, ValueError, sqlite3.Error) as exc:
        sys.exit(f'Recovery failed: {exc}')
