#!/usr/bin/env python3
"""会话归档助手 —— flight_recorder 收尾时 spawn 的独立进程, 采集现场元数据并关联 PX4 ulog。

采集内容: git 提交/脏状态、起止时刻的 PX4 参数 parameters.bson、AirSim settings.json
(settings=auto 时扫 /mnt/c/Users), 规划器配置 (经 flylab_archive_adapters 插件发现),
会话时间窗内的 PX4 ulog —— 优先采 px4 进程 fd 里打开的 (强证据), 其余按 mtime 落窗补采。
全部结果写 session.json (tmp+rename 原子替换); 收尾信号是主进程写的 STOP 文件或其退出,
之后另起 summarize.py 生成摘要 (等 1s 超时就放后台独立完成, 不拖住会话关闭)。
"""
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import yaml
from flylab_archive_adapters import load as load_adapter


def git(root, *args):
    try:
        return subprocess.check_output(['git', '-C', root, *args], timeout=1,
                                       stderr=subprocess.DEVNULL, text=True).strip()
    except (OSError, subprocess.SubprocessError):
        return None


BASE_PROCESSES = ('px4', 'tracker_mavros', 'tracker_uxrce')


def processes(extra=None):
    for comm in Path('/proc').glob('[0-9]*/comm'):
        try:
            name = comm.read_text().strip()
            if name in BASE_PROCESSES or name == extra:
                yield name, comm.parent
        except OSError:
            continue


def open_logs(proc):
    result = set()
    try:
        for fd in (proc/'fd').iterdir():
            try:
                target = fd.readlink()
                if target.suffix == '.ulg':
                    result.add(target)
            except OSError:
                pass
    except OSError:
        pass
    return result


def snapshot(session, meta, path, label):
    try:
        data = path.read_bytes()
        digest = hashlib.sha256(data).hexdigest()
        key = label + '_' + digest[:12] + path.suffix
        if key not in meta['configs']:
            (session/'configs'/key).write_bytes(data)
            meta['configs'][key] = dict(source=str(path), sha256=digest,
                                        observed_ns=time.time_ns())
    except OSError as exc:
        meta['errors'][label] = str(exc)


def archive_configs(adapter, proc, session, meta):
    """无配置可挖返回 False (同执行文件的无关进程按此剔除, 不入 processes 列表)。"""
    try:
        paths = list(adapter.config_paths(proc))
        for config in paths:
            path = Path(config)
            if not path.is_absolute():
                path = (proc/'cwd'/path).resolve(strict=True)
            if not path.is_file() or path.suffix not in ('.yaml', '.yml'):
                raise ValueError(f'Expected YAML config file: {path}')
            snapshot(session, meta, path, 'planner')
        return bool(paths)
    except Exception as exc:
        # 插件失败只记 errors, 不影响 PX4 ulog 关联与会话关闭
        meta['errors'][str(proc)] = str(exc)
        return False


def observe(session, meta, seen, active):
    adapter = None
    if 'algorithm_archive' not in meta['errors']:
        try:
            adapter = load_adapter(meta.get('algorithm_archive', 'off'))
        except Exception as exc:
            # 直接 ros2 run 绕过 launch 校验时才会到这里
            meta['errors']['algorithm_archive'] = str(exc)
    for name, proc in processes(adapter.PROCESS if adapter else None):
        if name == 'px4':
            active.update(open_logs(proc))
        if proc in seen:
            continue
        try:
            entry = dict(name=name, pid=int(proc.name), observed_ns=time.time_ns())
            if name == 'px4':
                for pair in (proc/'environ').read_bytes().split(b'\0'):
                    key, _, value = pair.partition(b'=')
                    if key in (b'PX4_SIM_MODEL', b'PX4_SYS_AUTOSTART'):
                        entry[key.decode()] = value.decode(errors='replace')
            if adapter and name == adapter.PROCESS:
                matched = archive_configs(adapter, proc, session, meta)
                if not matched and name not in BASE_PROCESSES:
                    seen.add(proc)
                    continue
            meta['processes'].append(entry)
            seen.add(proc)
        except (OSError, ValueError, AttributeError, yaml.YAMLError) as exc:
            meta['errors'][str(proc)] = str(exc)


def candidates(log_root, start, end, observed, opened):
    for path in sorted(log_root.glob('*/*.ulg')):
        try:
            st = path.stat()
            if not start <= st.st_mtime_ns <= end and path not in observed:
                continue
            with path.open('rb') as f:
                if f.read(7) != b'ULog\x01\x12\x35':
                    continue
            yield dict(path=str(path), bytes=st.st_size, mtime_ns=st.st_mtime_ns,
                       evidence='px4_fd' if path in observed else 'mtime_only',
                       open_at_check=path in opened)
        except OSError:
            continue


def save(session, meta):
    tmp = session/'session.tmp'
    tmp.write_text(json.dumps(meta, ensure_ascii=False, indent=2) + '\n')
    tmp.replace(session/'session.json')


def run(session, project, settings, vehicle, age, collision, parent,
        cloud_topics='', algorithm_archive='off'):
    session, project = Path(session), Path(project).resolve()
    root = project/'px4.1.15.2/build/px4_sitl_default/rootfs'
    try:
        start = (session/'INCOMPLETE').stat().st_mtime_ns
    except FileNotFoundError:
        start = (session/'CLOSED').stat().st_mtime_ns
    meta = dict(start_ns=start, end_ns=None, project=str(project), vehicle=vehicle,
                cloud_topics=cloud_topics.split(',') if cloud_topics else [],
                algorithm_archive=algorithm_archive,
                cmd_stale_ms=float(age), collision=collision == '1',
                ros_distro=os.getenv('ROS_DISTRO'), ros_domain=os.getenv('ROS_DOMAIN_ID','0'),
                configs={}, processes=[], errors={}, ulogs=[])
    (session/'configs').mkdir(exist_ok=True)
    identity = session/'session_info.json'
    if identity.exists():
        meta.update(json.loads(identity.read_text()))
    meta['profile'] = os.getenv('FLYLAB_LOG_PROFILE', 'direct')
    effective = dict(profile=meta['profile'], root=str(session.parent.parent),
                     project=str(project), settings=settings, archive=True,
                     vehicle=vehicle, cmd_stale_ms=float(age), collision=collision == '1',
                     cloud_topics=meta['cloud_topics'], algorithm_archive=algorithm_archive)
    for key in ('odom_topic', 'pos_cmd_topic'):
        if key in meta:
            effective[key] = meta[key]
    if 'FLYLAB_STORAGE_CONFIG' in os.environ:
        effective.update(json.loads(os.environ['FLYLAB_STORAGE_CONFIG']))
    if 'FLYLAB_RAW_CONFIG' in os.environ:
        effective['recorder'] = json.loads(os.environ['FLYLAB_RAW_CONFIG'])
    if 'FLYLAB_LOG_HOST' in os.environ:
        effective.update(host=os.environ['FLYLAB_LOG_HOST'], port=int(os.environ['FLYLAB_LOG_PORT']))
    (session/'configs/effective_config.yaml').write_text(
        yaml.safe_dump(effective, allow_unicode=True, sort_keys=False))
    seen, active = set(), set()
    observe(session, meta, seen, active)
    save(session, meta)
    snapshot(session, meta, root/'parameters.bson', 'px4_start')
    if settings == 'auto':
        paths = list(Path('/mnt/c/Users').glob('*/Documents/AirSim/settings.json'))
        if len(paths) == 1:
            snapshot(session, meta, paths[0], 'airsim_disk')
        else:
            meta['errors']['settings'] = f'{len(paths)} candidates, specify settings explicitly'
    elif settings != 'off':
        snapshot(session, meta, Path(settings), 'airsim_disk')
    meta['git_commit'] = git(project, 'rev-parse', 'HEAD')
    changes = git(project, 'status', '--short', '--untracked-files=normal')
    meta['git_dirty'] = bool(changes) if changes is not None else None
    save(session, meta)
    stop = session/'STOP'
    while not stop.exists() and os.getppid() == int(parent):
        observe(session, meta, seen, active)
        time.sleep(.25)
    end = stop.stat().st_mtime_ns if stop.exists() else time.time_ns()
    meta.update(end_ns=end, closed=(session/'CLOSED').exists(), log_root=str(root/'log'))
    snapshot(session, meta, root/'parameters.bson', 'px4_end')
    opened = set()
    observe(session, meta, seen, opened)
    meta['ulogs'] = list(candidates(root/'log', start, end, active, opened))
    save(session, meta)
    if stop.exists():
        stop.unlink()
    if meta['closed']:
        # 主记录器最多等归档 3s; 大会话的摘要让后台独立跑完
        with (session/'summary.stderr').open('w') as errors:
            worker = subprocess.Popen([sys.executable, str(Path(__file__).with_name('summarize.py')),
                                       str(session)], start_new_session=True,
                                      stdout=subprocess.DEVNULL, stderr=errors)
            try:
                if worker.wait(timeout=1) != 0:
                    print('Summary failed, see summary.stderr', file=sys.stderr)
            except subprocess.TimeoutExpired:
                print('Summary continuing in background', file=sys.stderr)


if __name__ == '__main__':
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    run(*sys.argv[1:])
