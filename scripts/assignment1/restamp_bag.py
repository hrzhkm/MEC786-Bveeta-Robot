#!/usr/bin/env python3
"""Set the receive time of every bag message to its header stamp (simulation time).

`ros2 bag play --clock` publishes receive times. With this change /clock agrees with the message
stamps on replay, and pauses of the recording computer disappear. Message contents are untouched.
"""
import glob
import sqlite3
import struct
import sys

db = sqlite3.connect(glob.glob(sys.argv[1] + '/*.db3')[0])
kinds = {i: name for i, name in db.execute('select id, name from topics')}
rows = []
for row, topic, data in db.execute('select id, topic_id, data from messages order by id'):
    # CDR: 4-byte encapsulation header, then (for TF only) the array length, then the first stamp.
    sec, nanosec = struct.unpack_from('<iI', data, 8 if kinds[topic].startswith('/tf') else 4)
    rows.append([row, sec * 10 ** 9 + nanosec, kinds[topic]])
first = min(stamp for _, stamp, name in rows if name != '/tf_static')
db.executemany('update messages set timestamp = ? where id = ?',
               [(first if name == '/tf_static' else stamp, row) for row, stamp, name in rows])
db.commit()
print(f'{len(rows)} messages, {(max(r[1] for r in rows) - first) / 1e9:.1f} s from t = {first / 1e9:.1f} s')
