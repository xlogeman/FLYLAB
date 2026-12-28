#!/usr/bin/env python3
"""从已关闭的会话目录 (有 CLOSED 标记) 生成飞行摘要 summary.txt / summary.json。

统计: 各话题频率/最大间隔/收发时间差分位, 跟踪误差 RMS/P95/max (剔除 stale 行),
连续里程计航程 (间隔 >0.5s 或时间戳回退的区间跳过并计数), 速度/CPU, 碰撞明细,
PX4 状态跳变; 数据缺失或异常汇入 warnings, 不中断生成。
"""
import argparse
import csv
import json
import math
from collections import Counter
from pathlib import Path
from tempfile import NamedTemporaryFile


def num(value):
    try:
        v = float(value)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def stats(samples):
    values = sorted(x for x in samples if x is not None)
    n = len(values)
    out = dict(count=n, mean=None, rms=None, max=None, p95=None, p99=None)
    if n:
        out.update(mean=math.fsum(values)/n, rms=math.sqrt(math.fsum(x*x for x in values)/n),
                   max=values[-1], p95=values[math.ceil(.95*n)-1], p99=values[math.ceil(.99*n)-1])
    return out


def build(root):
    warnings = []

    def rows(name):
        path = root/(name+'.csv')
        if not path.is_file():
            warnings.append(f'缺少 {path.name}')
            return
        with path.open(encoding='utf-8', newline='') as f:
            yield from csv.DictReader(f)

    meta = json.loads((root/'session.json').read_text()) if (root/'session.json').exists() else {}
    events = Counter()
    duration = None
    for r in rows('events'):
        events[r['event']] += 1
        if r['event'] == 'SESSION_STOP':
            duration = int(r['elapsed_ns']) / 1e9
    counts = list(rows('summary'))
    dropped = sum(int(r['queue_dropped']) for r in counts) if counts else None
    if dropped:
        warnings.append(f'记录队列丢弃 {dropped} 行')
    if events['STAMP_BACKWARD']:
        warnings.append('出现源时间戳回退，请核对仿真重置和时钟同步')
    if events['COLLISION_RPC_OFFLINE']:
        warnings.append('碰撞采集存在离线时段')
    topics = {}
    offsets = {}
    for r in rows('data/timing'):
        key = r['topic']
        item = topics.setdefault(key, dict(samples=0, max_interval_ms=None, max_silence_ms=None,
                                           backwards=0, missing_stamp=0, window_ns=0))
        offsets.setdefault(key, [])
        item['window_ns'] += int(r['window_ns'])
        for a, b in [('samples','count'), ('backwards','backwards'), ('missing_stamp','missing_stamp')]:
            item[a] += int(r[b])
        for field in ('max_interval_ms', 'silence_ms'):
            val = num(r[field])
            dest = 'max_silence_ms' if field == 'silence_ms' else field
            if val is not None:
                item[dest] = max(item[dest] or 0, val)

    previous = None
    distance = 0.
    segments = skipped = 0
    speeds = []
    for name in ('vehicle_state', 'commands', 'sensors'):
        for r in rows('data/'+name):
            src, recv = int(r['source_ns']), int(r['receive_ros_ns'])
            if src > 0 and recv > 0:
                offsets.setdefault(r['topic'], []).append((recv-src)/1e6)
            if name != 'vehicle_state':
                continue
            vel = [num(r[k]) for k in ('vx','vy','vz')]
            if None not in vel:
                speeds.append(math.hypot(*vel))
            pos = [num(r[k]) for k in ('x','y','z')]
            t = int(r['elapsed_ns'])
            if previous:
                old_t, old_src, old_pos = previous
                if (0 < t-old_t <= 500000000 and 0 < src-old_src <= 500000000
                        and old_src > 0 and None not in pos and None not in old_pos):
                    distance += math.dist(pos, old_pos)
                    segments += 1
                else:
                    skipped += 1
            previous = t, src, pos
    for key, item in topics.items():
        item['hz'] = item['samples']*1e9/item['window_ns'] if item['window_ns'] else None
        item['offset_ms'] = stats(offsets[key])
    if skipped:
        warnings.append(f'航程跳过 {skipped} 个不连续或无效的里程计区间')

    metrics = {k: [] for k in ('position_error_m','horizontal_error_m','velocity_error_mps',
                               'abs_lateral_m','abs_vertical_error_m','abs_yaw_error_rad')}
    stale = fresh = 0
    for r in rows('data/tracking'):
        if r['stale'] != '0':
            stale += 1
            continue
        fresh += 1
        for key, values in metrics.items():
            value = num(r[key.removeprefix('abs_')])
            if value is not None:
                values.append(abs(value))
    hits = [dict(elapsed_s=int(r['elapsed_ns'])/1e9, object=r['object_name'],
                 latest_speed_mps=num(r['latest_speed_mps']), odom_age_ms=num(r['odom_receive_age_ms']))
            for r in rows('data/collisions')]
    rpc = ('曾连接' if events['COLLISION_RPC_CONNECTED'] else
           '未确认连接' if events['COLLISION_ENABLED'] or meta.get('collision') else '未启用')
    states = {}
    transitions = []
    for r in rows('data/px4'):
        topic = r['topic']
        state = {k: r[k] for k in ('connected','armed','mode','system_status','nav_state','failsafe') if r[k]}
        if states.get(topic) != state:
            states[topic] = state
            transitions.append(dict(elapsed_s=int(r['elapsed_ns'])/1e9, topic=topic, state=state))
    if any(e['state'].get('failsafe') == '1' for e in transitions):
        warnings.append('PX4 曾报告 failsafe=1')
    if any(e['state'].get('connected') == '0' for e in transitions):
        warnings.append('MAVROS 曾报告未连接，含启动等待阶段')
    if events['COLLISION'] != len(hits):
        warnings.append('碰撞事件和明细行数不一致')
    cpu = stats(num(r['cpu_pct']) for r in rows('data/system') if int(r['window_ns']) >= 500000000)
    return dict(session=root.name, session_id=meta.get('session_id'), profile=meta.get('profile'),
                vehicle=meta.get('vehicle'), duration_s=duration,
                distance_m=distance if segments else None, skipped_segments=skipped,
                speed_mps=stats(speeds), topics=topics, cpu_pct=cpu,
                tracking=dict(fresh=fresh, stale=stale, **{k: stats(v) for k,v in metrics.items()}),
                collision_reader=rpc, collisions=hits, events=dict(events), queue_dropped=dropped,
                px4_transitions=transitions, warnings=warnings)


def fmt(value):
    return '—' if value is None else f'{value:.3f}'


def render(d):
    t = d['tracking']
    lines = ['FLYLAB  飞行记录摘要', f"会话 {d['session']}    配置 {d['profile'] or '—'}    车辆 {d['vehicle'] or '—'}",
             f"记录时长 {fmt(d['duration_s'])} s    连续里程计航程 {fmt(d['distance_m'])} m",
             f"平均速度 {fmt(d['speed_mps']['mean'])} m/s    最大速度 {fmt(d['speed_mps']['max'])} m/s",
             f"WSL CPU 峰值 {fmt(d['cpu_pct']['max'])}%    队列丢弃 {d['queue_dropped']} 行",
             '', '话题统计    接收频率 / 最大间隔 / 接收与源时间差 P95、P99（非纯传输延迟）']
    for key, v in d['topics'].items():
        lines.append(f"{key}    {fmt(v['hz'])} Hz    {fmt(v['max_interval_ms'])} ms    "
                     f"{fmt(v['offset_ms']['p95'])} / {fmt(v['offset_ms']['p99'])} ms")
    lines += ['', f"跟踪误差    保留 {t['fresh']} 行，排除过期 {t['stale']} 行，未筛选飞行模式",
              '指标    RMS / P95 / 最大值']
    for key, label in [('position_error_m','位置 m'), ('abs_lateral_m','横向 m'),
                       ('abs_vertical_error_m','高度 m'), ('velocity_error_mps','速度 m/s'),
                       ('abs_yaw_error_rad','偏航 rad')]:
        lines.append(label+'    '+' / '.join(fmt(t[key][k]) for k in ('rms','p95','max')))
    lines += ['', '飞控状态（仅显示收到的字段，含初始状态）']
    if not d['px4_transitions']:
        lines.append('没有飞控状态数据')
    for e in d['px4_transitions']:
        fields = ' '.join(f'{k}={v}' for k,v in e['state'].items())
        lines.append(f"+{fmt(e['elapsed_s'])} s    {e['topic']}    {fields}")
    lines += ['', f"碰撞采集 {d['collision_reader']}    收到 {len(d['collisions'])} 条报告"]
    for hit in d['collisions']:
        lines.append(f"+{fmt(hit['elapsed_s'])} s    {hit['object']}    最近速度 {fmt(hit['latest_speed_mps'])} m/s")
    lines += ['', '事件计数'] + [f'{k}    {v}' for k,v in d['events'].items()]
    lines += ['', '数据提示'] + (d['warnings'] or ['无额外提示'])
    return '\n'.join(lines)+'\n'


def generate(root):
    if not (root/'CLOSED').is_file():
        raise ValueError('仅支持已关闭的会话目录')
    data = build(root)
    for filename, content in [('summary.txt', render(data)),
                              ('summary.json', json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)+'\n')]:
        with NamedTemporaryFile(dir=root, mode='w', encoding='utf-8', delete=False) as f:
            f.write(content)
        Path(f.name).replace(root/filename)
    return data


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('session', type=Path)
    args = parser.parse_args()
    generate(args.session)
    print(args.session/'summary.txt')
