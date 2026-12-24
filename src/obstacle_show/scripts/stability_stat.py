#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
统计 TRUCK 障碍物的稳定性，从 obstacle_show 的 CSV 日志中读取。

用法:
    python3 stability_stat.py <csv文件路径> [--type TRUCK] [--jump 3.0]

稳定性维度（按每个障碍物 id 分析）:
  - 距离稳定: 相邻帧 dist 的跳变量(> jump 记一次跳变)、dist 标准差、最大单帧变化
  - 速度稳定: v 均值/标准差/最大跳变
  - 航向稳定: 将 yaw 归一到 [-180,180] 后求标准差/最大跳变
  - 类型稳定: 该 id 出现过的 type 集合
"""
import argparse
import csv
import os
import sys


def wrap_yaw_deg(y):
    """把航向归一化到 [-180, 180] 区间，避免 -179 与 +179 误判为大跳变。"""
    while y > 180:
        y -= 360.0
    while y < -180:
        y += 360.0
    return y


def analyze(path, want_type, jump_thr):
    per_id = {}
    header = None
    with open(path, newline='') as f:
        r = csv.DictReader(f)
        header = r.fieldnames
        for row in r:
            rid = row.get('id')
            if not rid:
                continue
            typ = row.get('type', '')
            if want_type and typ != want_type:
                continue
            rec = per_id.setdefault(rid, {
                'type': typ,
                'rows': [],
            })
            rec['rows'].append(row)

    if not per_id:
        print(f'未找到 type={want_type} 的记录（若整列都是 UNKNOWN，请确认数据源是否输出类型）')
        return

    print(f'文件: {path}')
    print(f'列: {header}')
    print(f'筛选类型: {want_type if want_type else "全部"} | 距离跳变阈值: {jump_thr} m')
    print(f'符合的障碍物 id 数量: {len(per_id)}')
    print('-' * 100)
    print(f"{'id':<6}{'类型集合':<46}{'帧数':>5}{'dist均值':>10}{'diststd':>9}{'dist跳变':>8}{'dist最大跳':>9}"
          f"{'v均值':>8}{'vstd':>8}{'yawstd':>8}{'yaw最大跳':>10}")
    print('-' * 100)

    summary = []
    for rid, rec in per_id.items():
        rows = sorted(rec['rows'], key=lambda r: r.get('datetime', ''))
        dists, vels, yaws = [], [], []
        dist_jumps, yaw_jumps = [], []
        max_dist_jump = 0.0
        max_yaw_jump = 0.0
        prev_dist = None
        prev_yaw = None
        for r in rows:
            try:
                d = float(r['dist_m']); v = float(r['v_mps']); y = wrap_yaw_deg(float(r['yaw_deg']))
            except (TypeError, ValueError):
                continue
            dists.append(d); vels.append(v); yaws.append(y)
            if prev_dist is not None:
                dj = abs(d - prev_dist)
                dist_jumps.append(dj)
                max_dist_jump = max(max_dist_jump, dj)
            if prev_yaw is not None:
                yj = abs(y - prev_yaw)
                yaw_jumps.append(yj)
                max_yaw_jump = max(max_yaw_jump, yj)
            prev_dist = d
            prev_yaw = y

        n = len(dists)
        if n == 0:
            continue
        dm = sum(dists) / n
        dstd = (sum((x - dm) ** 2 for x in dists) / n) ** 0.5
        vm = sum(vels) / n
        vstd = (sum((x - vm) ** 2 for x in vels) / n) ** 0.5
        ym = sum(yaws) / n
        ystd = (sum((x - ym) ** 2 for x in yaws) / n) ** 0.5
        n_jump = sum(1 for d in dist_jumps if d > jump_thr)
        types = sorted(set(r['type'] for r in rows))
        print(f"{rid:<6}{','.join(types):<46}{n:>5}{dm:>10.3f}{dstd:>9.3f}{n_jump:>8}{max_dist_jump:>9.3f}"
              f"{vm:>8.2f}{vstd:>8.3f}{ystd:>8.2f}{max_yaw_jump:>10.2f}")
        summary.append((rid, n, dm, dstd, n_jump, max_dist_jump, vm, vstd, ystd, max_yaw_jump, types))

    print('-' * 100)
    print('说明: diststd/跳变越小越稳定; yawstd 接近0表示航向平稳; vstd 反映速度波动。')
    print('  - dist跳变: 相邻帧距离变化超过阈值(%.2f m)的次数 (障碍物/检测发生跳点的直接体现)' % jump_thr)
    print('  - max跳: 单帧最大变化量（>3m 通常是目标丢失重锁或坐标系跳变）')


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description='统计 TRUCK 障碍物稳定性')
    ap.add_argument('csv', help='obstacle_show 生成的 CSV 日志路径')
    ap.add_argument('--type', default='TRUCK', help='要统计的类型（默认 TRUCK，传空则统计全部）')
    ap.add_argument('--jump', type=float, default=3.0, help='距离跳变阈值(米)，默认 3.0')
    args = ap.parse_args()
    analyze(args.csv, args.type, args.jump)