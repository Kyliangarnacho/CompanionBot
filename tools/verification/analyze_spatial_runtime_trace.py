#!/usr/bin/env python3
"""Post-hoc join of bounded spatial producer/reader traces, never a runtime input.

Publish-return is an rclpy API boundary, not proof of wire delivery. DDS writer
identity is available only from actual reader MessageInfo. Timestamps from DDS
are reported in their original realtime domain; they are not subtracted from
host monotonic timestamps. No missing sequence is repaired or synthesized.
"""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path


# Only these events assert the existence of a 50 Hz source snapshot or a
# publication boundary for it. Pacing is sampled at arbitrary physics ticks;
# its control sequence must never turn it into a missing output frame.
SNAPSHOT_EVENTS = frozenset((
    'snapshot_created', 'snapshot_enqueued', 'snapshot_overwritten',
    'snapshot_dequeued', 'clock_publish_attempt', 'clock_publish_return',
    'state_publish_attempt', 'state_publish_return'))


def distribution(values):
    data = sorted(values)
    if not data:
        return dict(count=0, minimum=None, p50=None, p95=None, p99=None, maximum=None)
    def percentile(q):
        x = (len(data)-1)*q
        lower = int(x)
        return data[lower] + (data[min(lower+1, len(data)-1)]-data[lower])*(x-lower)
    return dict(count=len(data), minimum=data[0], p50=percentile(.5),
                p95=percentile(.95), p99=percentile(.99), maximum=data[-1])


def read_trace(path):
    lines = path.read_text().splitlines()
    if not lines:
        raise ValueError(f'empty_trace:{path}')
    return json.loads(lines[0]), [json.loads(line) for line in lines[1:] if line]


def analyse(directory, scheduler=None):
    directory = Path(directory)
    files = sorted([*directory.glob('producer_*.jsonl'), *directory.glob('reader_*.jsonl')])
    if not files:
        raise ValueError('no_producer_or_reader_trace')
    inputs, producers, readers = [], [], []
    alignments = {}
    frames = defaultdict(lambda: defaultdict(list))
    physics = defaultdict(list)
    producer_events = Counter()
    pacing_slips = []
    for path in files:
        meta, rows = read_trace(path)
        inputs.append(dict(path=str(path.resolve()), sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                           metadata=meta))
        alignment = meta.get('host_clock_alignment', {})
        before = alignment.get('perf_before_ns', alignment.get('steady_before_ns'))
        after = alignment.get('perf_after_ns', alignment.get('steady_after_ns'))
        mono = alignment.get('monotonic_ns')
        if all(isinstance(value, int) for value in (before, after, mono)) and after >= before:
            alignments[meta['pid']] = dict(monotonic_minus_recorded_min_ns=mono-after,
                monotonic_minus_recorded_max_ns=mono-before, mapping_uncertainty_ns=after-before)
        if path.name.startswith('producer_'):

            producers.append(meta)
            for item in rows:
                event, steady, cpu, sequence, source_ns, tick, auxiliary = item['row']
                row = dict(event=event, steady_ns=steady, thread_cpu_ns=cpu, sequence=sequence,
                           source_ns=source_ns, physics_tick=tick, auxiliary=auxiliary, tid=item['tid'], pid=meta['pid'])
                producer_events[event] += 1
                if event == 'pacing_slip':
                    pacing_slips.append(dict(epoch=meta['epoch'], **row))
                if event == 'physics_output':
                    physics[(meta['epoch'], source_ns)].append(row)
                elif sequence and event in SNAPSHOT_EVENTS:
                    frames[(meta['epoch'], sequence, source_ns)][event].append(row)
        else:
            for row in rows:
                row['reader_pid'] = meta['pid']
            readers.append((meta, rows))
    callbacks = sorted([row for _, rows in readers for row in rows if row['event'] in (1, 2)],
                       key=lambda row: row['steady_ns'])
    joined, callback_keys, latencies = [], set(), defaultdict(list)
    for callback in callbacks:
        key = callback['epoch'], callback['sequence'], callback['header_ns']
        events = frames.get(key, {})
        callback_keys.add(key)
        # Every join uses the exact source epoch/sequence/Header nanoseconds.
        row = dict(epoch=key[0], sequence=key[1], source_ns=key[2],
                   writer_gid=callback['publisher_gid'], writer_sequence=callback['dds_publication_sequence'],
                   accepted=callback['event'] == 1, callback=callback, producer=dict(events),
                   physics=physics.get((key[0], key[2]), []), exact_producer_match=bool(events))
        if events:
            chain = [('snapshot_created', 'snapshot_enqueued'), ('snapshot_enqueued', 'snapshot_dequeued'),
                     ('snapshot_dequeued', 'state_publish_attempt'), ('state_publish_attempt', 'state_publish_return')]
            for begin, end in chain:
                if events.get(begin) and events.get(end):
                    latencies[begin+'__'+end+'_ns'].append(events[end][0]['steady_ns']-events[begin][0]['steady_ns'])
            if events.get('state_publish_return'):
                # Only explicitly aligned host clocks may be subtracted. This
                # still requires the caller's same-Linux-host provenance.
                published = events['state_publish_return'][0]
                pa = alignments.get(published['pid'])
                ra = alignments.get(callback['reader_pid'])
                if pa and ra:
                    raw = callback['steady_ns']-published['steady_ns']
                    lower = raw+ra['monotonic_minus_recorded_min_ns']-pa['monotonic_minus_recorded_max_ns']
                    upper = raw+ra['monotonic_minus_recorded_max_ns']-pa['monotonic_minus_recorded_min_ns']
                    row['publish_return_to_callback_monotonic_interval_ns'] = [lower, upper]
                    latencies['publish_api_return__reader_callback_host_ns'].append((lower+upper)/2)
                else:
                    row['publish_return_to_callback_monotonic_interval_ns'] = None
        latencies['reader_callback_duration_ns'].append(callback['end_steady_ns']-callback['steady_ns'])
        latencies['reader_callback_thread_cpu_ns'].append(callback['end_thread_cpu_ns']-callback['thread_cpu_ns'])
        if callback.get('tf_publish_return_steady_ns', 0):
            latencies['reader_callback__spatial_outputs_publish_return_ns'].append(
                callback['tf_publish_return_steady_ns']-callback['steady_ns'])
        if callback['dds_receive_ns'] and callback['dds_source_ns']:
            latencies['dds_reception_minus_source_realtime_ns'].append(callback['dds_receive_ns']-callback['dds_source_ns'])
        joined.append(row)
    producer_cadence = {}
    for event in ('snapshot_created', 'snapshot_enqueued', 'snapshot_dequeued', 'state_publish_attempt', 'state_publish_return'):
        by_epoch = defaultdict(list)
        for (epoch, _, _), stages in frames.items():
            for record in stages.get(event, []):
                by_epoch[epoch].append(record)
        intervals = []
        for epoch, records in by_epoch.items():
            records.sort(key=lambda record: record['steady_ns'])
            for previous, current in zip(records, records[1:]):
                intervals.append(dict(epoch=epoch, previous_sequence=previous['sequence'],
                    sequence=current['sequence'], source_gap_ns=current['source_ns']-previous['source_ns'],
                    host_gap_ns=current['steady_ns']-previous['steady_ns'],
                    same_thread=previous['tid'] == current['tid'],
                    thread_cpu_gap_ns=current['thread_cpu_ns']-previous['thread_cpu_ns']))
        producer_cadence[event] = dict(source_gap_ns=distribution([row['source_gap_ns'] for row in intervals]),
            host_gap_ns=distribution([row['host_gap_ns'] for row in intervals]),
            source_contract_violations=[row for row in intervals if row['source_gap_ns'] <= 0 or row['source_gap_ns'] > 120000000],
            largest_host_intervals=sorted(intervals, key=lambda row: row['host_gap_ns'], reverse=True)[:16])
    source_gaps, writer_gaps, callback_gaps, watchdogs, executor = [], [], [], [], []
    for meta, rows in readers:
        previous = None
        spin_start = None
        spin_work = []
        for row in rows:
            if row['event'] in (1, 2, 3) and spin_start is not None:
                spin_work.append(row)
            if row['event'] in (1, 2):
                if previous is not None:
                    same = row['epoch'] == previous['epoch'] and row['publisher_gid'] == previous['publisher_gid']
                    callback_gaps.append(dict(reader_pid=meta['pid'], previous_sequence=previous['sequence'],
                        sequence=row['sequence'], steady_gap_ns=row['steady_ns']-previous['steady_ns']))
                    if same:
                        gap = row['header_ns']-previous['header_ns']
                        if gap != 20000000:
                            source_gaps.append(dict(epoch=row['epoch'], previous_sequence=previous['sequence'],
                                sequence=row['sequence'], gap_ns=gap, contract_violation=gap <= 0 or gap > 120000000,
                                previous_writer=previous['dds_publication_sequence'], writer=row['dds_publication_sequence']))
                        delta = row['dds_publication_sequence']-previous['dds_publication_sequence']
                        if delta != 1:
                            writer_gaps.append(dict(reader_pid=meta['pid'], gid=row['publisher_gid'],
                                previous=previous['dds_publication_sequence'], current=row['dds_publication_sequence'],
                                absent_identity_count=max(delta-1, 0), delta=delta,
                                unknown='exact drop/stall location cannot be inferred from identities alone'))
                previous = row
            elif row['event'] == 3:
                watchdogs.append(dict(**row,
                    ros_source_age_ns=row['ros_ns']-row['old_header_ns'] if row['old_header_ns'] >= 0 else None,
                    since_callback_host_ns=row['steady_ns']-row['last_callback_steady_ns'] if row['last_callback_steady_ns'] else None))
            elif row['event'] == 4:
                spin_start = row
                spin_work = []
            elif row['event'] == 5 and spin_start is not None:
                executor.append(dict(reader_pid=meta['pid'], begin_steady_ns=spin_start['steady_ns'],
                    end_steady_ns=row['steady_ns'], duration_ns=row['steady_ns']-spin_start['steady_ns'],
                    thread_cpu_ns=row['thread_cpu_ns']-spin_start['thread_cpu_ns'],
                    work_events=[work['event'] for work in spin_work],
                    wait_before_work_ns=spin_work[0]['steady_ns']-spin_start['steady_ns'] if spin_work else None,
                    handler_after_entry_ns=row['steady_ns']-spin_work[0]['steady_ns'] if spin_work else None))
                spin_start = None
    unobserved = []
    for key, events in sorted(frames.items()):
        if key in callback_keys:
            continue
        if 'state_publish_return' in events:
            reason = 'publish_api_return_without_callback_in_retained_reader_window'
        elif 'snapshot_overwritten' in events:
            reason = 'producer_latest_slot_overwrite'
        else:
            reason = 'created_or_queued_without_observed_publish_return'
        unobserved.append(dict(epoch=key[0], sequence=key[1], source_ns=key[2], reason=reason,
                               events=dict(events), actual_writer_identity='unavailable'))
    complete = all(not item['metadata'].get('overwritten', 0) and
        all(not t['overwritten'] for t in item['metadata'].get('threads', {}).values()) for item in inputs)
    source_events = [stage for events in frames.values() for stage in events.get('snapshot_created', [])]
    source_host_window = dict(first_snapshot_steady_ns=min((row['steady_ns'] for row in source_events), default=None),
                              last_snapshot_steady_ns=max((row['steady_ns'] for row in source_events), default=None))
    active_executor = [row for row in executor if source_events and
        row['begin_steady_ns'] >= source_host_window['first_snapshot_steady_ns'] and
        row['end_steady_ns'] <= source_host_window['last_snapshot_steady_ns']]
    result = dict(schema_version=1, scope='same-host opt-in finite diagnostic; not Linux hard-real-time certification',
        inputs=inputs, host_clock_alignments=alignments,
        same_host_provenance='Required caller assumption: all files originate from one Linux host/boot; mapping brackets alone cannot prove it.',
        trace_retention_complete=complete, producer_events=dict(producer_events), producer_cadence=producer_cadence,
        callbacks=len(callbacks), accepted=sum(row['event'] == 1 for row in callbacks),
        rejected=sum(row['event'] == 2 for row in callbacks), exact_join_count=sum(row['exact_producer_match'] for row in joined),
        callback_gaps=callback_gaps, source_gaps=source_gaps, writer_identity_gaps=writer_gaps,
        latency_distributions={name: distribution(values) for name, values in latencies.items()},
        executor_wall_ns=distribution([row['duration_ns'] for row in executor]),
        executor_thread_cpu_ns=distribution([row['thread_cpu_ns'] for row in executor]),
        executor_intervals=executor, source_host_window=source_host_window,
        executor_wall_inside_snapshot_window_ns=distribution([row['duration_ns'] for row in active_executor]),
        executor_handler_after_entry_ns=distribution([row['handler_after_entry_ns'] for row in executor if row['handler_after_entry_ns'] is not None]),
        pacing_slips=pacing_slips, pacing_slip_ns=distribution([row['auxiliary'] for row in pacing_slips]),
        watchdogs=watchdogs, joined_frames=joined, unobserved_producer_frames=unobserved,
        faults=[dict(pid=meta['pid'], fault=meta.get('fault', '')) for meta, _ in readers],
        gate_changed=False, qualification_passed=False,
        limitations=['Publish API return is not proof of DDS transmission or subscriber delivery.',
            'DDS source/reception realtime timestamps are middleware boundaries, not certified wire latency.',
            'No DataWriter identity is invented for producer-only frames.',
            'Executor wall minus thread CPU includes blocking, scheduling and middleware waits; it is not pure scheduling latency.',
            'Missing callback at shutdown is not automatically a runtime gap; inspect retained observation windows.',
            'Producer physics rows sample every 20 ticks; intra-20ms timing is not measured.',
            'Raw tf_publish_return_steady_ns is sampled after the complete odom/TF/joints publish method returns; it is an upper bound on TF API completion, not the independently timed TF call.',
            'Negative publish-return to callback intervals are possible because subscriber callbacks can begin concurrently before the publishing call returns to Python.',
            'Nav2 consumer use, independent repeatability and original regressions are required outside this trace.'])
    if scheduler:
        path = Path(scheduler)
        samples = [json.loads(line) for line in path.read_text().splitlines() if line]
        threads = {}
        for sample in samples:
            for process in sample.get('processes', []):
                for thread in process.get('threads', []):
                    identity = (process['pid'], thread['identity'])
                    if identity not in threads:
                        threads[identity] = dict(pid=process['pid'], tid=thread['tid'], name=thread['comm'],
                            first=thread, first_host_s=sample['host_time_s'])
                    threads[identity].update(last=thread, last_host_s=sample['host_time_s'])
        thread_deltas = []
        for record in threads.values():
            first, last = record['first'], record['last']
            thread_deltas.append(dict(pid=record['pid'], tid=record['tid'], name=record['name'],
                first_host_s=record['first_host_s'], last_host_s=record['last_host_s'],
                observed_cpu_delta_s=last['cpu_s']-first['cpu_s'],
                observed_voluntary_switch_delta=last['voluntary_switches']-first['voluntary_switches'],
                observed_involuntary_switch_delta=last['involuntary_switches']-first['involuntary_switches']))
        reader_pids = {meta['pid'] for meta, _ in readers}
        result['scheduler_evidence'] = dict(path=str(path.resolve()), sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
            sample_count=len(samples),
            sample_period_s=distribution([b['host_time_s']-a['host_time_s'] for a,b in zip(samples,samples[1:])]),
            peak_processes=max((row.get('process_count',0) for row in samples),default=0),
            peak_threads=max((row.get('thread_count',0) for row in samples),default=0),
            peak_summed_rss_bytes=max((row.get('sum_process_rss_bytes',0) for row in samples),default=0),
            reader_thread_deltas=[row for row in thread_deltas if row['pid'] in reader_pids],
            top_16_observed_thread_cpu=sorted(thread_deltas,key=lambda row: row['observed_cpu_delta_s'],reverse=True)[:16],
            interpretation='Existing low-frequency /proc CPU/context-switch samples; deltas exclude before-first/after-last observations and do not identify per-packet scheduling, locks or transport causality. Summed RSS includes shared-page double counts.')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--scheduler', type=Path)
    args = parser.parse_args()
    result = analyse(args.directory, args.scheduler)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps({key: result[key] for key in ('callbacks', 'accepted', 'rejected', 'exact_join_count',
        'trace_retention_complete', 'source_gaps', 'writer_identity_gaps', 'faults')}, indent=2))


if __name__ == '__main__':
    main()
