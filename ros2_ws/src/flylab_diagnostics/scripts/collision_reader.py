#!/usr/bin/env python3
"""独立 AirSim 碰撞采集进程 —— MessagePack-RPC 轮询 simGetCollisionInfo, HIT 行发到碰撞话题。

注意: UE 端碰撞标志被一次读取即清除, 所以必须独占连接轮询; 且无订阅者时暂停
(记录器不在线就别采, 采了标志就没了)。断线自动重连, 每次恢复发 COLLISION_RPC_CONNECTED,
失联发 COLLISION_RPC_OFFLINE, 记录器据此落事件。
"""
import csv
import io
import socket
import sys
import time

import msgpack
import rclpy
from std_msgs.msg import String


def read_hit(sock, vehicle, seq):
    start = time.monotonic()
    sock.sendall(msgpack.packb([0, seq, 'simGetCollisionInfo', [vehicle]]))
    decoder = msgpack.Unpacker(raw=False, max_buffer_size=1048576)
    while time.monotonic() - start < 1:
        chunk = sock.recv(8192)
        if not chunk:
            raise ConnectionError('AirSim disconnected')
        decoder.feed(chunk)
        for kind, ident, error, data in decoder:
            if kind != 1 or ident != seq or error is not None:
                raise ValueError(str(error or 'invalid RPC response'))
            return data, (time.monotonic() - start) * 1000
    raise TimeoutError('AirSim response timeout')


class Contacts:
    """同一物体连续碰撞去重: 时间戳相同的读数 (UE 标志未更新) 或 0.5s 内同物体的
    重复报告 (0<=时间差<0.5s) 视为同一次碰撞, 只在真正的新碰撞时产出 HIT 行。"""
    def __init__(self):
        self.last = None

    def record(self, data, vehicle, ms):
        if not data['has_collided']:
            return
        stamp = data['time_stamp']
        key = data['object_name'], data['object_id']
        now = time.monotonic()
        previous = self.last
        self.last = key, stamp, now
        if previous and key == previous[0]:
            delta = stamp - previous[1]
            if stamp and delta == 0:
                return
            if now - previous[2] < 0.5 and 0 <= delta < 500000000:
                return
        values = [data[field][axis] for field in ('impact_point', 'position', 'normal')
                  for axis in ('x_val', 'y_val', 'z_val')]
        row = io.StringIO()
        csv.writer(row).writerow(['HIT', stamp, vehicle, *key, *values,
                                  data['penetration_depth'], round(ms, 3)])
        return row.getvalue().rstrip('\r\n')


def main():
    topic, host, port, vehicle = sys.argv[1:5]
    rclpy.init()
    node = rclpy.create_node('collision_reader')
    pub = node.create_publisher(String, topic, 20)
    contacts = Contacts()
    online = None
    seq = 0
    try:
        while rclpy.ok():
            if not pub.get_subscription_count():
                time.sleep(.1)
                continue
            try:
                with socket.create_connection((host, int(port)), timeout=.5) as sock:
                    while rclpy.ok() and pub.get_subscription_count():
                        seq += 1
                        data, ms = read_hit(sock, vehicle, seq)
                        row = contacts.record(data, vehicle, ms)
                        if not online:
                            pub.publish(String(data='COLLISION_RPC_CONNECTED'))
                            online = True
                        if row:
                            pub.publish(String(data=row))
                        time.sleep(.05)
            except (OSError, ValueError, TypeError, KeyError, msgpack.BufferFull) as exc:
                if online is not False and rclpy.ok():
                    node.get_logger().warning(f'Collision RPC unavailable: {exc}')
                    pub.publish(String(data='COLLISION_RPC_OFFLINE'))
                online = False
                time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
