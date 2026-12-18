#!/usr/bin/env python3
"""解析 MC02 原始串口转储文件（rx.bin / tx.bin）。

示例：
  python3 scripts/mc02_parse.py /tmp/mc02/rx.bin
  python3 scripts/mc02_parse.py /tmp/mc02/rx.bin --csv /tmp/mc02_rx.csv
  python3 scripts/mc02_parse.py /tmp/mc02/tx.bin --tx --csv /tmp/mc02_tx.csv
"""
import argparse
import csv
import math
import struct
from pathlib import Path


def crc8(data):
    crc = 0xFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc >> 1) ^ 0x8C) if (crc & 1) else (crc >> 1)
    return crc


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc >> 1) ^ 0x8408) if (crc & 1) else (crc >> 1)
    return crc


def parse_rx(buf):
    frame_size, data_size, cmd = 46, 39, 0x01
    frames = []
    stats = dict(skipped=0, bad_length=0, bad_cmd=0, bad_crc8=0, bad_crc16=0,
                 truncated=0, payload_anomalies=0)
    i = 0
    n = len(buf)
    while i + 5 <= n:
        if buf[i] != 0x5A:
            stats['skipped'] += 1
            i += 1
            continue
        if buf[i + 1] != data_size:
            stats['bad_length'] += 1
            i += 1
            continue
        if struct.unpack_from('<H', buf, i + 2)[0] != cmd:
            stats['bad_cmd'] += 1
            i += 1
            continue
        if buf[i + 4] != crc8(buf[i:i + 4]):
            stats['bad_crc8'] += 1
            i += 1
            continue
        if i + frame_size > n:
            stats['truncated'] = n - i
            break
        if struct.unpack_from('<H', buf, i + 44)[0] != crc16(buf[i:i + 44]):
            stats['bad_crc16'] += 1
            i += 1
            continue

        p = buf[i + 5:i + 44]
        color = p[0]
        q = struct.unpack_from('<4f', p, 1)
        yaw, yaw_vel, pitch, pitch_vel, bullet_speed = struct.unpack_from('<5f', p, 17)
        bullet_count = struct.unpack_from('<H', p, 37)[0]
        q_norm = math.sqrt(sum(v * v for v in q))
        finite = all(math.isfinite(v) for v in (*q, yaw, yaw_vel, pitch, pitch_vel, bullet_speed))
        if (not finite) or color > 2 or abs(q_norm - 1.0) > 0.05:
            stats['payload_anomalies'] += 1
        frames.append((color, q[0], q[1], q[2], q[3], yaw, yaw_vel, pitch, pitch_vel,
                       bullet_speed, bullet_count, q_norm))
        i += frame_size
    if i < n and stats['truncated'] == 0:
        stats['truncated'] = n - i
    return frames, stats


def parse_tx(buf):
    frame_size, data_size, cmd = 32, 25, 0x11
    frames = []
    stats = dict(skipped=0, bad_length=0, bad_cmd=0, bad_crc8=0, bad_crc16=0,
                 truncated=0, payload_anomalies=0)
    i = 0
    n = len(buf)
    while i + 5 <= n:
        if buf[i] != 0x5A:
            stats['skipped'] += 1
            i += 1
            continue
        if buf[i + 1] != data_size:
            stats['bad_length'] += 1
            i += 1
            continue
        if struct.unpack_from('<H', buf, i + 2)[0] != cmd:
            stats['bad_cmd'] += 1
            i += 1
            continue
        if buf[i + 4] != crc8(buf[i:i + 4]):
            stats['bad_crc8'] += 1
            i += 1
            continue
        if i + frame_size > n:
            stats['truncated'] = n - i
            break
        if struct.unpack_from('<H', buf, i + 30)[0] != crc16(buf[i:i + 30]):
            stats['bad_crc16'] += 1
            i += 1
            continue

        p = buf[i + 5:i + 30]
        mode = p[0]
        yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc = struct.unpack_from('<6f', p, 1)
        if mode > 2 or not all(math.isfinite(v) for v in
                               (yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc)):
            stats['payload_anomalies'] += 1
        frames.append((mode, yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc))
        i += frame_size
    if i < n and stats['truncated'] == 0:
        stats['truncated'] = n - i
    return frames, stats


def main():
    ap = argparse.ArgumentParser(description='解析 MC02 原始串口转储（rx.bin / tx.bin）')
    ap.add_argument('input', help='原始转储文件路径')
    ap.add_argument('--tx', action='store_true', help='解析 pc->mc02 发送帧（tx.bin）')
    ap.add_argument('--rx', action='store_true', help='解析 mc02->pc 接收帧（rx.bin）')
    ap.add_argument('--csv', help='同时写出 CSV 文件')
    ap.add_argument('--stride', type=int, default=1, help='CSV 每隔 N 帧写一行（默认 1）')
    args = ap.parse_args()

    path = Path(args.input)
    buf = path.read_bytes()
    is_tx = args.tx or (not args.rx and 'tx' in path.name.lower())
    frames, stats = parse_tx(buf) if is_tx else parse_rx(buf)

    print(f'file={path} bytes={len(buf)} frames={len(frames)} kind={"tx" if is_tx else "rx"}')
    print(' '.join(f'{k}={v}' for k, v in stats.items()))
    for i, row in enumerate(frames[:5], 1):
        print(f'  first[{i}]={row}')

    if args.csv:
        stride = max(1, args.stride)
        with open(args.csv, 'w', newline='') as f:
            w = csv.writer(f)
            if is_tx:
                w.writerow(['index', 'mode', 'yaw', 'yaw_vel', 'yaw_acc',
                            'pitch', 'pitch_vel', 'pitch_acc'])
                for idx in range(0, len(frames), stride):
                    w.writerow([idx + 1, *frames[idx]])
            else:
                w.writerow(['index', 'color', 'qw', 'qx', 'qy', 'qz', 'yaw', 'yaw_vel',
                            'pitch', 'pitch_vel', 'bullet_speed', 'bullet_count', 'q_norm'])
                for idx in range(0, len(frames), stride):
                    w.writerow([idx + 1, *frames[idx]])
        print(f'csv={args.csv} rows={len(range(0, len(frames), stride))}')


if __name__ == '__main__':
    main()
