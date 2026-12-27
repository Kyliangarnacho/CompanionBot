"""Opt-in bounded timing evidence; no runtime decision consumes these records.

Each caller owns its deque. CPython's existing GIL protects append operations;
there is no additional cross-thread lock or file I/O until shutdown.
"""
from collections import deque
import json
import os
from pathlib import Path
import threading
import time


class SpatialTrace:
    CAPACITY = 131072

    def __init__(self):
        self.directory = os.environ.get('COMPANIONBOT_SPATIAL_TRACE_DIR', '')
        self.rows = {}
        self.total = {}

    @property
    def enabled(self):
        return bool(self.directory)

    def record(self, event, sequence=0, source_ns=-1, physics_tick=-1, auxiliary=0):
        if not self.directory:
            return
        tid = threading.get_native_id()
        if tid not in self.rows:
            self.rows[tid] = deque(maxlen=self.CAPACITY)
            self.total[tid] = 0
        self.total[tid] += 1
        self.rows[tid].append((event, time.perf_counter_ns(), time.thread_time_ns(),
            int(sequence), int(source_ns), int(physics_tick), int(auxiliary)))

    def write(self, epoch):
        if not self.directory:
            return
        target = Path(self.directory)
        target.mkdir(parents=True, exist_ok=True)
        # Invoked only once workers have stopped; tracing never writes in callbacks.
        before = time.perf_counter_ns()
        monotonic = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        after = time.perf_counter_ns()
        with (target/f'producer_{os.getpid()}.jsonl').open('w') as stream:
            stream.write(json.dumps(dict(schema_version=1, pid=os.getpid(), epoch=epoch,
                monotonic_clock='host_perf_counter_ns', cpu_clock='host_thread_time_ns',
                host_clock_alignment=dict(perf_before_ns=before, monotonic_ns=monotonic, perf_after_ns=after),
                source_ns_conversion='round(original_source_seconds * 1e9), identical to Header conversion',
                columns=['event', 'steady_ns', 'thread_cpu_ns', 'sequence', 'source_ns',
                         'physics_tick', 'auxiliary'], capacity_per_thread=self.CAPACITY,
                threads={str(tid): dict(total=self.total[tid], retained=len(rows),
                    overwritten=self.total[tid]-len(rows)) for tid, rows in self.rows.items()}))+'\n')
            for tid, rows in self.rows.items():
                for row in rows:
                    stream.write(json.dumps(dict(tid=tid, row=row), separators=(',', ':'))+'\n')
