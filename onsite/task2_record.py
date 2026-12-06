"""Record the official navigation report from the ROS graph."""

import argparse
import os
from pathlib import Path

from onsite.task2_contract import BAG_TOPICS


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    args = parser.parse_args()
    os.execvp('ros2', [
        'ros2', 'bag', 'record', '-s', 'sqlite3', '-o', str(args.bag), *BAG_TOPICS,
    ])


if __name__ == '__main__':
    main()
