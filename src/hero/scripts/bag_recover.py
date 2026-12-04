#!/usr/bin/env python3
"""녹화 중 전원이 끊겨 손상된 rosbag2(sqlite3)에서 읽히는 메시지만 새 bag 으로 옮긴다.

증상: metadata.yaml 이 0 바이트이고, `ros2 bag reindex` 가 세그멘테이션 폴트(139)로
죽거나 "database disk image is malformed" 가 난다.

원본은 읽기만 한다. 결과는 <bag>_recovered/ 에 만들고 reindex 까지 끝낸다.

사용법:
  python3 bag_recover.py <bag_dir> [--out <out_dir>]
"""

import argparse
import os
import sqlite3
import subprocess
import sys
import time

# ROS 2 Humble rosbag2_storage_default_plugins(sqlite3) 의 테이블 정의.
# 손상된 원본의 sqlite_master 를 못 읽는 경우가 있어 고정값을 쓴다.
HUMBLE_SCHEMA = (
    'CREATE TABLE schema(schema_version INTEGER PRIMARY KEY,ros_distro TEXT NOT NULL)',
    'CREATE TABLE metadata(id INTEGER PRIMARY KEY,metadata_version INTEGER NOT NULL,'
    'metadata TEXT NOT NULL)',
    'CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT NOT NULL,type TEXT NOT NULL,'
    'serialization_format TEXT NOT NULL,offered_qos_profiles TEXT NOT NULL)',
    'CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id INTEGER NOT NULL,'
    'timestamp INTEGER NOT NULL, data BLOB NOT NULL)',
    'CREATE INDEX timestamp_idx ON messages (timestamp ASC)',
)
CHUNK = 2000
# 이만큼 연속으로 메시지가 없거나 읽히지 않으면 녹화 끝으로 본다.
END_AFTER_MISSES = 20000


def read_chunk(src, start, end):
    try:
        return src.execute(
            'select id, topic_id, timestamp, data from messages where id between ? and ?',
            (start, end)).fetchall(), 0
    except sqlite3.DatabaseError:
        pass
    rows, bad = [], 0
    for i in range(start, end + 1):
        try:
            r = src.execute(
                'select id, topic_id, timestamp, data from messages where id = ?', (i,)).fetchone()
        except sqlite3.DatabaseError:
            bad += 1
            continue
        if r:
            rows.append(r)
    return rows, bad


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--out')
    args = ap.parse_args()

    bag = os.path.abspath(os.path.expanduser(args.bag.rstrip('/')))
    dbs = sorted(f for f in os.listdir(bag) if f.endswith('.db3'))
    if len(dbs) != 1:
        sys.exit(f'{bag}: db3 파일이 1개가 아님({dbs}) - 분할 녹화는 지원하지 않음')
    out = os.path.abspath(os.path.expanduser(args.out or bag + '_recovered'))
    if os.path.exists(out):
        sys.exit(f'{out} 가 이미 있음 - 지우거나 --out 으로 다른 경로를 주세요')

    src = sqlite3.connect(f'file:{bag}/{dbs[0]}?mode=ro', uri=True)
    os.makedirs(out)
    name = os.path.basename(out)
    dst = sqlite3.connect(f'{out}/{name}_0.db3')
    dst.execute('PRAGMA journal_mode=OFF')
    dst.execute('PRAGMA synchronous=OFF')
    for sql in HUMBLE_SCHEMA:
        dst.execute(sql)
    for table in ('topics', 'schema'):
        try:
            rows = src.execute(f'select * from {table}').fetchall()
        except sqlite3.DatabaseError:
            continue
        if rows:
            dst.executemany(f'insert into {table} values ({",".join("?" * len(rows[0]))})', rows)
    dst.commit()
    topics = [r[1] for r in dst.execute('select * from topics')]
    if not topics:
        sys.exit('topics 테이블을 읽지 못해 복구할 수 없음')
    print('토픽:', topics, flush=True)

    copied = bad_total = misses = 0
    last_ts = None
    start = 1
    t0 = time.time()
    while misses < END_AFTER_MISSES:
        end = start + CHUNK - 1
        rows, bad = read_chunk(src, start, end)
        bad_total += bad
        if rows:
            dst.executemany('insert into messages values (?, ?, ?, ?)', rows)
            copied += len(rows)
            last_ts = rows[-1][2]
            misses = (end - rows[-1][0])
        else:
            misses += CHUNK
        if (start // CHUNK) % 25 == 0:
            dst.commit()
            print(f'  id {end:,}: 복사 {copied:,}, 읽기 실패 {bad_total:,} ({time.time() - t0:.0f}s)',
                  flush=True)
        start = end + 1
    dst.commit()
    dst.close()
    if copied == 0:
        sys.exit('읽히는 메시지가 없음')

    print(f'복사 완료: {copied:,}개, 읽기 실패 {bad_total:,}개', flush=True)

    print('reindex 중...', flush=True)
    subprocess.run(['ros2', 'bag', 'reindex', out], check=True)
    meta = os.path.join(out, 'metadata.yaml')
    with open(meta) as f:
        text = f.read()
    # humble reindex 는 storage_identifier 를 비워 두어 일부 도구가 bag 을 못 연다.
    text = text.replace('storage_identifier: ""', 'storage_identifier: sqlite3')
    with open(meta, 'w') as f:
        f.write(text)
    print(f'완료: {out}')
    print(f'확인: ros2 bag info {out}')


if __name__ == '__main__':
    main()
