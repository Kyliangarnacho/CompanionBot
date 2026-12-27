"""Bounded instrumentation and exact source identity joining, not runtime gates."""
import json
from pathlib import Path

from companionbot_simulation.runtime.spatial_trace import SpatialTrace
from tools.verification.analyze_spatial_runtime_trace import analyse


def test_trace_off_has_no_records_or_output(monkeypatch, tmp_path):
    monkeypatch.delenv('COMPANIONBOT_SPATIAL_TRACE_DIR', raising=False)
    trace = SpatialTrace()
    trace.record('physics_output', 10, 20000000, 20)
    trace.write('epoch')
    assert not trace.enabled and not trace.rows and not list(tmp_path.iterdir())


def test_trace_overwrite_is_explicit_and_io_only_after_shutdown(monkeypatch, tmp_path):
    monkeypatch.setenv('COMPANIONBOT_SPATIAL_TRACE_DIR', str(tmp_path))
    monkeypatch.setattr(SpatialTrace, 'CAPACITY', 2)
    trace = SpatialTrace()
    for sequence in (10, 20, 30):
        trace.record('snapshot_created', sequence, sequence*2000000, sequence*2)
    assert not list(tmp_path.iterdir())
    trace.write('epoch')
    lines = next(tmp_path.glob('producer_*.jsonl')).read_text().splitlines()
    meta, *rows = map(json.loads, lines)
    assert list(meta['threads'].values())[0] == dict(total=3, retained=2, overwritten=1)
    alignment = meta['host_clock_alignment']
    assert alignment['perf_before_ns'] <= alignment['monotonic_ns'] <= alignment['perf_after_ns']
    assert [row['row'][3] for row in rows] == [20, 30]


def test_analyzer_exact_identity_no_invented_writer_or_cross_clock_subtraction(tmp_path):
    producer = dict(schema_version=1, pid=1, epoch='epoch', threads={},
        host_clock_alignment=dict(perf_before_ns=99, monotonic_ns=100, perf_after_ns=101))
    rows = []
    for sequence, source, time in [(10, 20000000, 100), (20, 40000000, 120)]:
        for event, delta in [('snapshot_created', 0), ('snapshot_enqueued', 1),
                             ('snapshot_dequeued', 3), ('state_publish_attempt', 4), ('state_publish_return', 5)]:
            rows.append(dict(tid=1, row=[event, time+delta, 10, sequence, source, sequence*2, 0]))
    (tmp_path/'producer_1.jsonl').write_text('\n'.join(json.dumps(row) for row in [producer, *rows]))
    callback = dict(event=1, callback_order=1, epoch='epoch', sequence=10, header_ns=20000000,
        old_header_ns=-1, publisher_gid='gid', dds_publication_sequence=7, steady_ns=110, end_steady_ns=114,
        thread_cpu_ns=30, end_thread_cpu_ns=33, tf_publish_return_steady_ns=113,
        dds_receive_ns=1000000000005, dds_source_ns=1000000000000)
    watchdog = dict(event=3, steady_ns=200, thread_cpu_ns=40, old_header_ns=20000000,
        ros_ns=160000000, last_callback_steady_ns=110)
    (tmp_path/'reader_2.jsonl').write_text('\n'.join(json.dumps(row) for row in
        [dict(schema_version=1, pid=2, overwritten=0, fault='timeout',
            host_clock_alignment=dict(steady_before_ns=99, monotonic_ns=100, steady_after_ns=101)), callback, watchdog]))
    result = analyse(tmp_path)
    assert result['exact_join_count'] == 1 and result['accepted'] == 1
    assert result['joined_frames'][0]['writer_sequence'] == 7
    assert result['watchdogs'][0]['ros_source_age_ns'] == 140000000
    assert result['unobserved_producer_frames'][0]['actual_writer_identity'] == 'unavailable'
    assert result['latency_distributions']['publish_api_return__reader_callback_host_ns']['maximum'] == 5
    assert result['latency_distributions']['dds_reception_minus_source_realtime_ns']['maximum'] == 5
    assert result['joined_frames'][0]['publish_return_to_callback_monotonic_interval_ns'] == [3, 7]
    assert not result['gate_changed'] and not result['qualification_passed']


def test_analyzer_pacing_slips_are_not_created_or_dropped_frames(tmp_path):
    metadata = dict(schema_version=1, pid=1, epoch='epoch', threads={})
    samples = [
        dict(tid=1, row=['snapshot_created', 100, 10, 10, 20000000, 20, 0]),
        dict(tid=1, row=['pacing_slip', 110, 11, 10, 21000000, 21, 20000000]),
        dict(tid=1, row=['pacing_slip', 130, 12, 15, 31000000, 31, 25000000]),
    ]
    (tmp_path/'producer_1.jsonl').write_text('\n'.join(
        json.dumps(row) for row in [metadata, *samples]))
    result = analyse(tmp_path)
    assert len(result['pacing_slips']) == 2
    assert result['pacing_slip_ns']['maximum'] == 25000000
    assert len(result['unobserved_producer_frames']) == 1
    frame = result['unobserved_producer_frames'][0]
    assert frame['source_ns'] == 20000000
    assert list(frame['events']) == ['snapshot_created']
    assert result['producer_cadence']['snapshot_created']['source_gap_ns']['count'] == 0
