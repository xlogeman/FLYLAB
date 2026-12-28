"""存储门禁 —— flight_recorder/raw_recorder 拉起的独立检查进程, 一次执行做齐三件事:
日志配额 (超限按保留策略删旧)、保留期清理 (keep_days 整会话 / raw_keep_days 只删原始 bag)、
磁盘余量硬检查 (含 WSL 宿主盘)。任一不过即退出非 0, 调用方据此停录。

eligible(): 会话目录身份强校验 (命名/CLOSED/归属标记/manifest 自洽/无符号链接与挂载点),
不合格一律返回 None —— 绝不碰外来文件; enforce() 在 flock 下串行, 并发检查互斥。
"""
import fcntl
import json
import os
from pathlib import Path
import re
import shutil
import signal
import sys
import time

MIB = 1 << 20


def size(path):
    total = 0
    with os.scandir(path) as entries:
        for entry in entries:
            try:
                if entry.is_dir(follow_symlinks=False):
                    total += size(entry.path)
                else:
                    total += entry.stat(follow_symlinks=False).st_size
            except FileNotFoundError:
                continue  # concurrent manifest rename
    return total


def eligible(session, now):
    if (not re.fullmatch(r'\d{6}(_\d+)?', session.name) or session.is_symlink()
            or not session.is_dir() or session.is_mount() or os.path.lexists(session/'KEEP')
            or os.path.lexists(session/'INCOMPLETE')):
        return None
    try:
        closed = (session/'CLOSED').stat().st_mtime
        if now - closed < 300 or (session/'.flylab-managed').read_text().strip() != 'v1':
            return None
        info = json.loads((session/'session_info.json').read_text())
        if Path(info['directory']).resolve() != session:
            return None
        for path in session.rglob('*'):
            if path.is_symlink() or (path.is_dir() and path.is_mount()):
                return None
        raw = session/'recorder'
        if raw.exists():
            for run in raw.iterdir():
                if not re.fullmatch(r'(continuous|event)_\d+', run.name):
                    return None
                meta = json.loads((run/'manifest.json').read_text())
                if (meta['session_id'] != info['session_id'] or meta['state'] != 'closed'
                        or any(p.name.startswith('recovered_') for p in run.iterdir())):
                    return None
        return closed
    except (OSError, ValueError, TypeError, KeyError):
        return None


def enforce(root, total, reserve, host, drive, days, raw_days):
    if total <= 0 or min(reserve, host, days, raw_days) < 0:
        raise ValueError('Invalid storage limits')
    root = root.resolve()
    root.mkdir(parents=True, exist_ok=True)
    if host and 'microsoft' in os.uname().release.lower():
        if not os.path.ismount(drive) or shutil.disk_usage(drive).free <= host * MIB:
            raise RuntimeError(f'Host mount unavailable or low space: {drive}')
    fd = os.open(root, os.O_DIRECTORY | os.O_RDONLY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        now = time.time()
        used = size(root)
        candidates = []
        for day in root.iterdir():          # 只认 YYYY-MM-DD 目录, 其他一律不动
            if (not re.fullmatch(r'\d{4}-\d\d-\d\d', day.name) or day.is_symlink()
                    or not day.is_dir() or day.is_mount()):
                continue
            for session in day.iterdir():
                # 配额未满时跳过完整校验 (省去逐目录 rglob), 只按 CLOSED 年龄粗筛
                if used < total * MIB:
                    try:
                        age = (now - (session/'CLOSED').stat().st_mtime) / 86400
                    except OSError:
                        continue
                    if not ((days and age >= days) or
                            (raw_days and age >= raw_days and (session/'recorder').is_dir())):
                        continue
                closed = eligible(session, now)
                if closed is not None:
                    candidates.append((closed, session))
        for closed, session in sorted(candidates):
            age = (now - closed) / 86400
            raw = session/'recorder'
            if used >= total * MIB or (days and age >= days):
                target = session
            elif raw_days and age >= raw_days and raw.is_dir():
                target = raw
            else:
                continue
            if eligible(session, now) != closed:
                continue
            removed = size(target)
            shutil.rmtree(target)
            used -= removed
            print(f'Flight log retention removed {target} ({removed} bytes)', file=sys.stderr)
        if used >= total * MIB:
            raise RuntimeError(f'Log quota reached ({used} bytes), remaining logs protected')
        if shutil.disk_usage(root).free <= reserve * MIB:
            raise RuntimeError(f'Low free space at {root}')
    finally:
        os.close(fd)


if __name__ == '__main__':
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    root, total, reserve, host, drive, days, raw_days = sys.argv[1:]
    try:
        enforce(Path(root), int(total), int(reserve), int(host), drive, int(days), int(raw_days))
    except (OSError, RuntimeError, ValueError) as error:
        sys.exit(f'Storage guard: {error}')
