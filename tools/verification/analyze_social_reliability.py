"""Offline source-frame accounting of RGB-D / social-layer evidence.

No ROS, detector, simulator or motion process is started. An unavailable event
stream remains unknown: aggregate counters never invent individual drop causes.
Only the diagnostic costmap status can witness social computation; SHADOW is
never described as an actual planning or actuator contribution.
"""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from tools.verification.analyze_rgbd_performance import (
    comparable_host_age, distribution, resource_analysis,
)

TTL_S = .2


def load(path, default=None):
    return json.loads(path.read_text()) if path.is_file() else default


def jsonl(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()] if path.is_file() else []


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def difference(end, begin):
    return end-begin if finite(end) and finite(begin) else None


def publication_boundary(publication, component):
    """An observed send-call end, never an invented exact DDS send time."""
    value=publication.get(component+'_published_host_s')
    if finite(value):
        return value,'component_publish_end'
    return publication.get('publication_host_s'),'all_messages_publish_end_proxy'


def source_stamp_ns(row):
    if isinstance(row.get('stamp_ns'), int):
        return row['stamp_ns']
    t = row.get('source_time_s', row.get('stamp_s'))
    return round(t*1e9) if finite(t) else None


def consumer_usable(row):
    # Recorder acceptance and at least one valid ROI are separate facts.
    return row.get('consumer_valid') is True and any(p.get('position_valid') for p in row.get('observations', []))


def ttl_windows(persons, first_host, last_host):
    """Measured receive-time windows, truncated by each complete new array.

    This is neither a future gap bound nor visibility-qualified coverage. A new
    invalid/empty array clears old positions; a watchdog emission is not a new
    acquisition. Source-age conversion assumes only unit-rate sim time and is
    called an optimistic upper bound when exact clock evolution is unavailable.
    """
    ordered = sorted((r for r in persons if finite(r.get('arrival_host_s'))), key=lambda r:r['arrival_host_s'])
    intervals, by_id = [], defaultdict(list)
    for index, row in enumerate(ordered):
        age = comparable_host_age(row)
        source_age = row.get('consumer_source_age_s')
        if not consumer_usable(row) or age is None or not finite(source_age):
            continue
        start = row['arrival_host_s']
        end = min(start+TTL_S-age, start+TTL_S-source_age)
        if index+1 < len(ordered):
            end = min(end, ordered[index+1]['arrival_host_s'])
        if finite(first_host): start = max(start, first_host)
        if finite(last_host): end = min(end, last_host)
        if end <= start: continue
        intervals.append((start, end))
        for p in row.get('observations', []):
            if p.get('position_valid'):
                by_id[(row.get('source_epoch'), p.get('track_id'))].append((start, end))
    duration = difference(last_host, first_host)
    return dict(available=finite(duration) and duration>0,
        observed_host_window_s=duration,
        any_person_upper_bound_covered_host_s=sum(b-a for a,b in intervals),
        any_person_upper_bound_fraction=sum(b-a for a,b in intervals)/duration if finite(duration) and duration>0 else None,
        per_id_upper_bound_covered_host_s={str(k):sum(b-a for a,b in v) for k,v in by_id.items()},
        semantics='Observed receive-time TTL upper bound, truncated at every new complete array; assumes unit-rate source time between messages. Not a future bound or visibility qualification.')


def analyze(run):
    run = Path(run).resolve()
    sim = run/'simulation'
    config = load(sim/'configuration.json', {})
    sensor = load(sim/'rgbd/rgbd_runtime.json', {})
    runtime = load(sim/'runtime.json', {})
    captures = load(sim/'rgbd/captures.json', [])
    snapshots = load(sim/'rgbd/snapshot_events.json', [])
    publications = load(sim/'rgbd_publications.json', [])
    detections = jsonl(run/'detections.jsonl')
    persons = jsonl(run/'persons.jsonl')
    detector_events = jsonl(run/'detector_events.jsonl')
    geometry_events = jsonl(run/'geometry_events.jsonl')
    timing = load(sim/'rgbd_physics_timing.json', {})
    raw_summary = load(run/'summary.json', {})
    epoch = config.get('epoch') or timing.get('source_epoch')
    observed_epochs = {r['source_epoch'] for r in persons+detections+detector_events if r.get('source_epoch')}
    if not epoch and len(observed_epochs)==1:
        epoch = next(iter(observed_epochs))
        epoch_basis = 'single_observed_epoch_run_context'
    else:
        epoch_basis = 'simulation_configuration_or_timing_epoch' if epoch else 'unknown'
    frames = {}
    stamp_to_keys = defaultdict(set)
    def entry(row, implicit_epoch=True):
        sequence = row.get('sequence')
        if sequence is None: return None
        e = row.get('source_epoch') or (epoch if implicit_epoch else None)
        key = (e, int(sequence))
        item = frames.setdefault(key, dict(source_epoch=e, sequence=int(sequence), source_time_s=None,
            source_epoch_evidence='typed_source' if row.get('source_epoch') else epoch_basis,
            snapshots=[], captures=[], publications=[], detections=[], person_emissions=[],
            detector_events=[], geometry_events=[], social={'local':[], 'global':[]}))
        if row.get('source_epoch'):
            item['source_epoch_evidence']='typed_source'
        if finite(row.get('source_time_s')):
            item['source_time_s']=row['source_time_s']
        ns = source_stamp_ns(row)
        if ns is not None: stamp_to_keys[ns].add(key)
        return item

    # Establish exact typed identities before associating stamp-only events.
    for name, records in [('person_emissions',persons), ('detections',detections),
                          ('snapshots',snapshots), ('captures',captures), ('publications',publications)]:
        for row in records:
            item = entry(row)
            if item is not None: item[name].append(row)
    attempted = sensor.get('attempted_captures')
    if isinstance(attempted, int):
        for seq in range(attempted): entry(dict(sequence=seq))
    unlinked_events = Counter()
    for name, records in [('detector_events',detector_events), ('geometry_events',geometry_events)]:
        for row in records:
            if name=='detector_events' and row.get('source_epoch') and 'sequence' in row:
                item=entry(row)
            else:
                candidates=stamp_to_keys.get(source_stamp_ns(row), set())
                item=frames[next(iter(candidates))] if len(candidates)==1 else None
            if item is None: unlinked_events[name+':'+row.get('event','unknown')]+=1
            else: item[name].append(row)

    statuses = {name:jsonl(run/(name+'_status.jsonl')) for name in ('local','global')}
    social_summary={}
    for name, rows in statuses.items():
        joined, ambiguous = 0, 0
        for row in rows:
            # Status has sequence but no epoch. Only actual fresh states can
            # witness adoption, and repeated sequence across epochs is unknown.
            if row.get('reason') not in ('fresh_surface','fresh_empty'): continue
            candidates=[item for (e,s),item in frames.items() if s==int(row['sequence'])
                        and item['person_emissions']]
            if len(candidates)!=1:
                ambiguous+=1;continue
            candidates[0]['social'][name].append(row);joined+=1
        social_summary[name]=dict(available=(run/(name+'_status.jsonl')).is_file(),
            total_updates=len(rows), reasons=dict(Counter(r.get('reason') for r in rows)),
            fresh_surface_updates=sum(r.get('reason')=='fresh_surface' for r in rows),
            fresh_empty_updates=sum(r.get('reason')=='fresh_empty' for r in rows),
            fresh_surface_cycle_fraction_including_startup_shutdown=
                sum(r.get('reason')=='fresh_surface' for r in rows)/len(rows) if rows else None,
            actual_fresh_status_joined=joined, ambiguous_fresh_status_unlinked=ambiguous,
            update_ms=distribution(float(r['update_ms']) for r in rows if r.get('update_ms') is not None),
            remaining_host_ttl_at_fresh_status_s=distribution(TTL_S-float(r['host_age_s']) for r in rows
                if r.get('reason') in ('fresh_surface','fresh_empty') and r.get('host_age_s') is not None),
            modes=sorted({r.get('mode','unknown') for r in rows}),
            semantics='fresh_surface witnesses actual updateCosts computation; SHADOW does not modify the planner master costmap. Status lacks epoch and does not record every input receipt.')

    stage = defaultdict(list)
    losses = Counter()
    position_reasons=Counter()
    per_id=defaultdict(list)
    output=[]
    for key,item in sorted(frames.items(), key=lambda pair:((pair[0][0] or ''),pair[0][1])):
        cap=item['captures'][0] if item['captures'] else {}
        pub=item['publications'][0] if item['publications'] else {}
        det=item['detections'][0] if item['detections'] else {}
        emissions=item['person_emissions']
        # A later watchdog clone must not replace the actual geometry result.
        normal=[p for p in emissions if p.get('reason')!='source_timeout']
        observation=normal[0] if normal else {}
        valid=any(consumer_usable(p) for p in normal)
        devents=item['detector_events'];gevents=item['geometry_events']
        def gevent(name): return next((r for r in gevents if r.get('event')==name), {})
        event_names={e.get('event') for e in devents}
        snapshots_names={e.get('event') for e in item['snapshots']}
        # Downstream receipt is evidence even when upstream audit files were
        # not saved. Missing captures must never invent an unrendered frame
        # when a real typed observation for that source was recorded.
        if normal:
            if not observation.get('available'): loss='geometry_frame_rejected:'+observation.get('reason','unknown')
            elif not observation.get('consumer_valid'): loss='consumer_frame_rejected:'+observation.get('consumer_reason','unknown')
            elif not observation.get('observations'): loss='valid_array_no_detection_not_proof_of_empty_scene'
            elif not valid: loss='positions_quality_rejected'
            else: loss='valid_position_frame'
        elif det: loss='detected_no_recorded_geometry_unknown'
        elif pub:
            if 'latest_overwritten' in event_names: loss='detector_latest_overwritten'
            elif 'pending_shutdown' in event_names: loss='detector_pending_at_shutdown'
            elif 'pair_rejected' in event_names: loss='detector_pair_rejected'
            elif 'unpaired_evicted' in event_names: loss='detector_unpaired_evicted'
            else: loss='published_not_processed_unknown'
        elif cap: loss='rendered_not_published_unknown'
        else: loss='snapshot_superseded' if 'snapshot_superseded' in snapshots_names else 'not_rendered_unknown'
        losses[loss]+=1
        acquired=cap.get('acquisition_host_s')
        if acquired is None:
            acquired=next((s['acquisition_host_s'] for s in item['snapshots'] if 'acquisition_host_s' in s), None)
        latencies={k:cap.get(k) for k in ('snapshot_wall_s','snapshot_cpu_s','queue_age_s','acquisition_to_ready_s',
            'scene_update_s','color_render_s','depth_render_s','pair_render_s','renderer_thread_cpu_s',
            'posthoc_surface_export_wall_s','sensor_evidence_export_wall_s')}
        latencies.update(acquisition_to_publication_s=pub.get('acquisition_to_publication_s'),
            source_color_publication_end_to_detector_image_arrival_s=difference(det.get('image_arrival_host_s'),publication_boundary(pub,'color')[0]),
            detector_input_wait_s=difference(det.get('inference_begin_host_s'),det.get('image_arrival_host_s')),
            detector_total_and_tracker_s=difference(det.get('ready_host_s'),det.get('inference_begin_host_s')),
            yolo_inference_s=difference(det.get('detector_end_host_s'),det.get('detector_begin_host_s')),
            bytetrack_and_adapter_s=difference(det.get('tracker_end_host_s'),det.get('detector_end_host_s')),
            detection_publication_s=difference(det.get('published_host_s'),det.get('publication_begin_host_s')),
            detection_publication_end_to_geometry_callback_s=difference(gevent('detection_received').get('host_s'),det.get('published_host_s')),
            detection_publication_begin_to_geometry_callback_s=difference(gevent('detection_received').get('host_s'),det.get('publication_begin_host_s')),
            native_geometry_work_s=gevent('observation_published').get('work_s'),
            geometry_received_to_publication_s=difference(gevent('observation_published').get('host_s'),gevent('detection_received').get('host_s')),
            geometry_publication_to_recorder_s=difference(observation.get('arrival_host_s'),gevent('observation_published').get('host_s')),
            acquisition_to_consumer_host_s=comparable_host_age(observation),
            geometry_emission_source_age_s=observation.get('source_age_s'),
            consumer_source_age_s=observation.get('consumer_source_age_s'))
        if observation and comparable_host_age(observation) is None:
            # Never use a foreign/missing host clock to infer cross-component delivery.
            for field in ('source_color_publication_end_to_detector_image_arrival_s','detection_publication_end_to_geometry_callback_s',
                          'detection_publication_begin_to_geometry_callback_s',
                          'geometry_publication_to_recorder_s'):
                latencies[field]=None
        for component in ('color','depth','info','metadata'):
            latencies['source_publication_end_to_geometry_'+component+'_callback_s']=difference(
                gevent(component+'_received').get('host_s'),publication_boundary(pub,component)[0])
            if observation and comparable_host_age(observation) is None:
                latencies['source_publication_end_to_geometry_'+component+'_callback_s']=None
        for name,value in latencies.items(): stage[name].append(value)
        positions=observation.get('observations', [])
        for p in positions:
            position_reasons[p.get('reason','unknown')]+=1
            if observation.get('consumer_valid') and p.get('position_valid'):
                per_id[(key[0],p.get('track_id'))].append(dict(source_time_s=item['source_time_s'],
                    arrival_host_s=observation.get('arrival_host_s'), sequence=key[1],
                    velocity_valid=p.get('velocity_valid'), position=p.get('position')))
        coverage={}
        for name,rows in item['social'].items():
            coverage[name]=dict(fresh_surface_updates=sum(r['reason']=='fresh_surface' for r in rows),
                fresh_empty_updates=sum(r['reason']=='fresh_empty' for r in rows),
                records=rows,
                evidence='actual_fresh_costmap_status' if rows else 'no_fresh_adoption_witness',
                planning_effect=any(r.get('mode')=='SOCIAL' and r['reason']=='fresh_surface' for r in rows))
        output.append(dict(source_epoch=key[0], sequence=key[1], source_time_s=item['source_time_s'],
            source_epoch_evidence=item['source_epoch_evidence'], outcome=loss,
            snapshot_events=item['snapshots'] or None, capture=cap or None, publication=pub or None,
            detector_result=det or None, detector_events=devents if (run/'detector_events.jsonl').is_file() else None,
            geometry_events=gevents if (run/'geometry_events.jsonl').is_file() else None,
            person_emissions=emissions or None, position_valid_at_consumer=valid,
            position_rejection_reasons=dict(Counter(p.get('reason','unknown') for p in positions if not p.get('position_valid'))),
            social=coverage, latencies_s=latencies,
            publication_boundary_evidence={component:publication_boundary(pub,component)[1]
                for component in ('color','depth','info','metadata')},
            unknowns=[name for name,missing in [('capture_event',not cap),('publication_event',not pub),
                ('detector_result',not det),('snapshot_events',not (sim/'rgbd/snapshot_events.json').is_file()),
                ('detector_events',not (run/'detector_events.jsonl').is_file()),
                ('geometry_events',not (run/'geometry_events.jsonl').is_file())] if missing]))
    id_summary={}
    for (e,track_id),rows in per_id.items():
        source=[r['source_time_s'] for r in rows if finite(r['source_time_s'])]
        host=[r['arrival_host_s'] for r in rows if finite(r['arrival_host_s'])]
        id_summary[str((e,track_id))]=dict(valid_updates=len(rows), source_gaps_s=distribution(b-a for a,b in zip(source,source[1:])),
            arrival_gaps_s=distribution(b-a for a,b in zip(host,host[1:])),
            velocity_valid_samples=sum(r['velocity_valid'] is True for r in rows),
            first_source_s=source[0] if source else None,last_source_s=source[-1] if source else None,
            qualification='Finite observed gaps only; ID continuity, direction and future maximum interruption are not certified.')
    requested_duration=config.get('scenario',{}).get('duration_s')
    samples=runtime.get('control_samples')
    control_dt=runtime.get('controller_dt_s')
    dt_basis='runtime.controller_dt_s'
    if not finite(control_dt):
        control_dt=config.get('control_dt_s')
        dt_basis='configuration.control_dt_s' if finite(control_dt) else 'unavailable'
    observed_duration=samples*control_dt if finite(samples) and finite(control_dt) else None
    duration=observed_duration if finite(observed_duration) and observed_duration>0 else None
    duration_basis='runtime.control_samples_times_'+dt_basis if duration is not None else 'unavailable_no_actual_horizon'
    valid_count=losses['valid_position_frame']
    first_host=timing.get('first',{}).get('host_time_s')
    last_host=timing.get('last',{}).get('host_time_s')
    if not timing.get('complete_boundary_coverage'):
        first_host=last_host=None
    artifacts=['summary.json','persons.jsonl','detections.jsonl','detector_events.jsonl','geometry_events.jsonl',
        'simulation/configuration.json','simulation/runtime.json','simulation/rgbd/captures.json',
        'simulation/rgbd/snapshot_events.json','simulation/rgbd/rgbd_runtime.json','simulation/rgbd_publications.json',
        'simulation/rgbd_physics_timing.json','local_status.jsonl','global_status.jsonl',
        'resources/summary.json','resources/samples.jsonl']
    qualified=[r for r in output if r['position_valid_at_consumer']]
    summary=dict(schema_version=2,run=str(run),scope='Offline preserved source-frame evidence; no motion qualification',
        raw_run_passed=raw_summary.get('passed'),mode=raw_summary.get('mode'),
        source_duration_s=duration,requested_source_duration_s=requested_duration,
        duration_denominator_basis=duration_basis,frame_outcomes=dict(losses),
        frame_accounting=dict(total_rows=len(output),outcome_sum=sum(losses.values()),
            attempted_snapshots=sensor.get('attempted_captures'),rendered=len(captures),published=len(publications),
            detector_processed=len(detections),detector_final_aggregate_counters=detections[-1].get('counts') if detections else None,
            typed_emissions=len(persons),watchdog_reemissions=sum(p.get('reason')=='source_timeout' for p in persons),
            valid_position_frames=valid_count,valid_position_hz=valid_count/duration if finite(duration) and duration>0 else None,
            valid_position_frames_per_requested_source_second=valid_count/requested_duration
                if finite(requested_duration) and requested_duration>0 else None,
            snapshot_count_residual=(attempted-len(captures)-sensor.get('snapshots_overwritten',0)-int(sensor.get('pending_on_shutdown',False)))
                if isinstance(attempted,int) else None,
            identity_basis=epoch_basis,unlinked_events=dict(unlinked_events)),
        positions=dict(reason_counts=dict(position_reasons),
            valid_position_samples=sum(len(v) for v in per_id.values()),
            semantics='available/consumer_valid arrays may contain only rejected ROIs; those are quality rejections, not lost software messages.'),
        event_coverage=dict(detector_events_available=(run/'detector_events.jsonl').is_file(),
            geometry_events_available=(run/'geometry_events.jsonl').is_file(),
            detector_counts=dict(Counter(r.get('event') for r in detector_events)),
            geometry_counts=dict(Counter(r.get('event') for r in geometry_events)),
            geometry_unique_source_frames_by_event={name:len({source_stamp_ns(r) for r in geometry_events if r.get('event')==name})
                for name in sorted({r.get('event') for r in geometry_events})}),
        first_detector_result=detections[0] if detections else None,
        stage_latencies_s={k:distribution(v) for k,v in stage.items()},per_id=id_summary,
        qualified_position_ages_s={name:distribution(r['latencies_s'].get(name) for r in qualified)
            for name in ('acquisition_to_consumer_host_s','geometry_emission_source_age_s','consumer_source_age_s')},
        measured_ttl_coverage=ttl_windows(persons,first_host,last_host),social=social_summary,
        resources=resource_analysis(load(run/'resources/summary.json'),run/'resources/samples.jsonl'),
        source_physics_timing=timing,
        input_sha256={p:hashlib.sha256((run/p).read_bytes()).hexdigest() if (run/p).is_file() else None for p in artifacts},
        limitations=['No visibility/oracle inference is used. No detections is not proof that the scene is empty.',
            'Missing historical event streams remain unknown; aggregate drop counters do not identify which frame was dropped.',
            'Component host timestamps use the existing same-host instrumentation contract; foreign recorder clock ages remain unavailable.',
            'A callback may run before the sender logs publish completion: publish-end differences are observations, may be negative, and are not exact DDS one-way transport latency.',
            'Costmap status lacks source epoch and input-receipt events: only unambiguous actual fresh statuses are joined.',
            'TTL integration is a measured optimistic upper bound, not future maximum-gap or braking qualification.',
            'CPU/RSS include diagnostic collection/export and host rendering; not D435/Pi5 performance.'])
    return summary,output


def compare_analyses(analyses, reference):
    """Compare preserved stationary runs, including complete control histories."""
    metrics={}
    histories={}
    configurations={}
    fields=('scenario','geometry_id','physics_dt_s','control_dt_s','world','Q_actuator')
    for name,analysis in analyses.items():
        run=Path(analysis['run'])
        config=load(run/'simulation/configuration.json',{})
        configurations[name]={k:config.get(k) for k in fields}
        result_path=run/'simulation/frozen_result_posthoc.json'
        result=load(result_path,{})
        history=result.get('history_50hz')
        encoded=json.dumps(history,sort_keys=True,separators=(',', ':'),allow_nan=False).encode() if isinstance(history,list) else None
        histories[name]=dict(available=isinstance(history,list),rows=len(history) if isinstance(history,list) else None,
            canonical_json_sha256=hashlib.sha256(encoded).hexdigest() if encoded is not None else None,
            input_file_sha256=hashlib.sha256(result_path.read_bytes()).hexdigest() if result_path.is_file() else None)
        metrics[name]=dict(frame_accounting=analysis['frame_accounting'],frame_outcomes=analysis['frame_outcomes'],
            qualified_position_ages_s=analysis['qualified_position_ages_s'],
            stage_latencies_s=analysis['stage_latencies_s'],social=analysis['social'],
            measured_ttl_coverage=analysis['measured_ttl_coverage'],positions=analysis['positions'],
            source_physics_timing=analysis['source_physics_timing'],
            observed_tree_cpu_percent_one_core=analysis['resources'].get('observed_tree_cpu_percent_over_shared_window'),
            peak_sum_process_rss_bytes=analysis['resources'].get('sampled_peak_sum_process_rss_bytes'))
    baseline=histories[reference]
    for name,history in histories.items():
        history['same_recorded_physics_configuration_as_reference']=configurations[name]==configurations[reference]
        history['complete_15000_rows']=history['rows']==15000
        history['exact_all_fields_as_reference']=bool(history['available'] and baseline['available']
            and history['rows']==baseline['rows'] and history['canonical_json_sha256']==baseline['canonical_json_sha256'])
    return dict(scope='Preserved stationary host/simulation runs; no motion qualification or unpaired CPU speedup claim',
        reference=reference,metrics=metrics,control_histories=histories,
        recorded_physics_configuration=configurations,
        limitations=['History name history_50hz is legacy; the actual 15000 rows cover 500Hz control for 30 source seconds.',
            'Complete control-history equality only proves isolation in these stationary runs.',
            'Audit pixel export, retention and host scheduling differ across revisions; resource numbers are descriptive only.',
            'A lower median latency does not certify uninterrupted 200ms observation coverage, direction or future maximum gaps.'])


def spatial_trace_analysis(path):
    """Read one retained production reader trace, without retry or gate edits."""
    path=Path(path)
    rows=[];gaps=[];summaries=[]
    for line_number,line in enumerate(path.read_text().splitlines(),1):
        for marker,destination in [('spatial_reader_trace ',rows),('spatial_reader_gap ',gaps),
                                   ('spatial_reader_summary ',summaries)]:
            if marker in line:
                row=json.loads(line.split(marker,1)[1])
                destination.append(dict(row,line_number=line_number))
    rows.sort(key=lambda r:r['callback_order'])
    intervals=[dict(previous_callback=a['callback_order'],callback=b['callback_order'],
                    callback_steady_gap_ms=(b['steady_ns']-a['steady_ns'])/1e6,
                    source_header_gap_ns=b['header_ns']-a['header_ns'],
                    publisher_sequence_gap=b['dds_publication_sequence']-a['dds_publication_sequence'])
               for a,b in zip(rows,rows[1:])]
    longest=max(intervals,key=lambda r:r['callback_steady_gap_ms']) if intervals else None
    burst=[]
    if longest:
        start=next(i for i,r in enumerate(rows) if r['callback_order']==longest['callback'])
        burst=[rows[start]]
        for row in rows[start+1:]:
            previous=burst[-1]
            if (row['dds_publication_sequence']!=previous['dds_publication_sequence']+1
                    or row['steady_ns']-previous['steady_ns']>5_000_000):
                break
            burst.append(row)
    epochs=len({r['epoch'] for r in rows})
    gids=len({r['publisher_gid'] for r in rows})
    known=[]
    if summaries:
        last=summaries[-1]
        known.append(f"Actual reader summary: accepted={last['accepted']}, callbacks={last['callbacks']}, rejected={last['rejected']}.")
    for gap in gaps:
        integer_gap=gap['header_ns']-gap['old_header_ns']
        known.append(f"Actual Header {gap['old_header_ns']}ns to {gap['header_ns']}ns gives integer gap {integer_gap}ns; unchanged limit is 120000000ns.")
    known.append(f'Retained callback trace has {epochs} source epochs and {gids} publisher GIDs.')
    for interval in intervals:
        if interval['publisher_sequence_gap']>1:
            known.append(f"Before callback {interval['callback']}, DataWriter publication sequence gap {interval['publisher_sequence_gap']} means {interval['publisher_sequence_gap']-1} sequence identities are absent from the retained actual callback stream.")
    if longest:
        known.append(f"Largest retained callback hiatus is {longest['callback_steady_gap_ms']:.6f}ms before callback {longest['callback']}; the following contiguous publication burst has {len(burst)} callbacks.")
    return dict(scope='Read-only analysis of one actual combined BASELINE production failure; not the protocol-fixture first-frame problem',
        input_path=str(path.resolve()),input_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
        reader_summaries=summaries,retained_callback_rows=rows,gap_events=gaps,intervals=intervals,
        longest_retained_callback_host_gap=longest,
        rmw_receive_minus_source_timestamp_ms=distribution((r['dds_receive_ns']-r['dds_source_ns'])/1e6
            for r in rows if r.get('dds_receive_ns',0)>0 and r.get('dds_source_ns',0)>0),
        callbacks_after_longest_hiatus_burst=dict(count=len(burst),
            steady_span_ms=(burst[-1]['steady_ns']-burst[0]['steady_ns'])/1e6 if len(burst)>1 else None,
            callback_orders=[r['callback_order'] for r in burst],
            publisher_sequences=[r['dds_publication_sequence'] for r in burst]),
        trace_epoch_count=epochs,trace_publisher_gid_count=gids,
        unsupported_dds_reception_sequence=bool(rows) and all(r.get('dds_reception_sequence')==2**64-1 for r in rows),
        known=known,
        unknown=['No per-packet or scheduler trace identifies whether middleware receive, executor scheduling, transport buffering or OS contention caused the hiatus and missing callbacks.',
            'The tightly spaced five callbacks are observed; exact queue occupancy and the specific drop location are not measured.',
            'RMW receive/source timestamp difference is not certified packet transit time; receive timestamps can reflect middleware/take boundaries.',
            'The old fixture first-frame failure had zero callbacks. Its readiness fix does not fix or certify this production data gap.'],
        production_stability_passed=False,gate_changed=False,retry_performed=False)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--output-dir',type=Path,required=True)
    args=parser.parse_args()
    summary,frames=analyze(args.run)
    args.output_dir.mkdir(parents=True,exist_ok=False)
    (args.output_dir/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
    (args.output_dir/'frames.jsonl').write_text(''.join(json.dumps(r,allow_nan=False)+'\n' for r in frames))
    print(json.dumps(dict(output_dir=str(args.output_dir),frame_accounting=summary['frame_accounting'],frame_outcomes=summary['frame_outcomes'])))


if __name__=='__main__': main()
