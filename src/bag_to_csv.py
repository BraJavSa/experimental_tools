#!/usr/bin/env python3
"""Rebuilds the CSV of an experiment from its rosbag (if the node could not write it, e.g. after a crash).

  ros2 run experimental_tools bag_to_csv.py <bag folder> [out.csv]

Reads /usv5/experiment/data (one row per control period; the column names travel in the message layout) and writes
them as CSV (default: <bag folder>/../data_from_bag.csv).
"""
import sys
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from std_msgs.msg import Float64MultiArray

from experimental_tools.ros_io import write_csv


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    bag = Path(sys.argv[1])
    out = Path(sys.argv[2]) if len(sys.argv) > 2 else bag.parent / 'data_from_bag.csv'
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=''), rosbag2_py.ConverterOptions('', ''))
    topic = '/usv5/experiment/data'
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    header, rows = None, []
    while reader.has_next():
        _, data, _ = reader.read_next()
        m = deserialize_message(data, Float64MultiArray)
        if header is None and m.layout.dim:
            header = m.layout.dim[0].label.split(',')
        rows.append(list(m.data))
    if not rows:
        sys.exit(f'no messages on {topic}')
    write_csv(out, header or [f'c{i}' for i in range(len(rows[0]))], rows)
    print(f'{len(rows)} rows -> {out}')


if __name__ == '__main__':
    main()
