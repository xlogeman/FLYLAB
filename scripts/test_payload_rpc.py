#!/usr/bin/env python3
"""Probe BeimingSim payload RPC without mounting, detaching or changing a device."""
import argparse
import json
import os
from pathlib import Path
import sys
import uuid

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'Cosys-AirSim/PythonClient'))
import cosysairsim as airsim
from msgpackrpc.error import RPCError


def expect_error(code, method, *args):
    try:
        method(*args)
    except airsim.PayloadError as exc:
        if exc.error_code == code:
            print(method.__name__, code)
            return
        raise
    raise RuntimeError(f'{method.__name__} should have returned {code}')


def probe(client, vehicle):
    slots = json.loads(client.simGetPayloadStatus(vehicle))['slots']
    print('slots:', slots)
    # No live ID is used for either write probe.
    missing = uuid.uuid4().hex
    expect_error('STALE_INSTANCE', client.simGetPayloadCapabilities, vehicle, missing)
    expect_error('STALE_INSTANCE', client.simGetPayloadProperties, vehicle, missing)
    expect_error('STALE_INSTANCE', client.simSetPayloadProperties, vehicle, missing, {})
    expect_error('STALE_INSTANCE', client.simExecutePayloadAction, vehicle, missing, '__probe__')
    count = 0
    for slot in slots:
        if not slot['mounted']:
            continue
        instance = slot.get('instance_id')
        if not instance:
            raise RuntimeError('Mounted device without instance_id, check server version')
        caps = client.simGetPayloadCapabilities(vehicle, instance)
        values = client.simGetPayloadProperties(vehicle, instance)
        print(slot['name'], caps, values)
        count += 1
    if not count:
        print('No mounted device. Live capability and property reads skipped.')
    return count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default=os.getenv('PX4_SIM_HOST_ADDR') or '127.0.0.1')
    parser.add_argument('--port', type=int, default=41451)
    parser.add_argument('--vehicle', default='PX4')
    parser.add_argument('--timeout', type=int, default=3)
    args = parser.parse_args()
    print(f'{args.host}:{args.port} vehicle={args.vehicle}')
    client = airsim.MultirotorClient(ip=args.host, port=args.port, timeout_value=args.timeout)
    try:
        probe(client, args.vehicle)
    except (RPCError, ValueError, RuntimeError, KeyError, OSError) as exc:
        print(f'{type(exc).__name__}: {exc}', file=sys.stderr)
        return 1
    finally:
        client.client.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
