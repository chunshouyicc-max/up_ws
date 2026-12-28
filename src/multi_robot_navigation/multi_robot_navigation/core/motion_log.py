"""CSV recording off the control thread. Empty cells denote absent measurements."""
import csv
import os
from pathlib import Path
from queue import Empty, Full, Queue
from threading import Event, Thread
import time


class MotionLog:
    def __init__(self, folder, logger):
        self.path = Path(folder)/f'motion-{time.time_ns()}-{os.getpid()}.csv'
        self.logger = logger
        self.rows = Queue(maxsize=1024)
        self.closed = Event()
        self.dropped = 0
        self.worker = Thread(target=self._write, daemon=True)
        self.worker.start()

    def add(self, row):
        if self.closed.is_set():
            return
        try:
            self.rows.put_nowait(row)
        except Full:
            self.dropped += 1

    def _write(self):
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with self.path.open('x', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(('ros_ns','segment','state','leg','tool','pose_ns','field_x','field_y','z',
                                 'yaw','goal_x','goal_y','goal_z','goal_yaw','remaining','cross_track','lookahead','cmd_vx','cmd_vy','cmd_wz',
                                 'odom_ns','lio_vx','lio_vy','lio_wz','wheel_ns','sim_vx','sim_vy','sim_wz',
                                 'scan_ns','memory_hits','dropped'))
                last = time.monotonic()
                while not self.closed.is_set() or not self.rows.empty():
                    try:
                        writer.writerow(self.rows.get(timeout=.1))
                    except Empty:
                        pass
                    if time.monotonic()-last >= .5:
                        f.flush()
                        last = time.monotonic()
        except OSError as exc:
            self.closed.set()
            self.logger.error(f'运动日志不可写 {self.path} {exc}')

    def close(self):
        self.closed.set()
        self.worker.join(timeout=1.)
