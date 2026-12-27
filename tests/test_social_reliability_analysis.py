"""Evidence joins must preserve unknown loss causes, epochs and clock domains."""
import json

from tools.verification.analyze_social_reliability import analyze, spatial_trace_analysis, ttl_windows


def write(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value)+'\n')


def lines(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(''.join(json.dumps(r)+'\n' for r in rows))


def person(seq, *, epoch='epoch-a', valid=True, reason='ok', arrival=None):
    source=seq*.1
    return dict(source_epoch=epoch,sequence=seq,source_time_s=source,clock_domain='mujoco_sim',
        available=True,consumer_valid=True,reason=reason,source_age_s=.1,consumer_source_age_s=.1,
        received_clock_domain='host_perf_counter',received_clock_id='boot:a',
        arrival_clock_domain='host_perf_counter',arrival_clock_id='boot:a',
        acquisition_host_s=10+source,arrival_host_s=10.1+source if arrival is None else arrival,
        observations=[dict(track_id=7,position_valid=valid,reason='ok' if valid else 'ambiguous_depth_boundary',
            velocity_valid=False,position=[1,0,0])])


def test_exact_drop_events_quality_rejections_and_watchdog_are_distinct(tmp_path):
    sim=tmp_path/'simulation'
    write(sim/'configuration.json',dict(epoch='epoch-a',scenario=dict(duration_s=.4)))
    write(sim/'rgbd/rgbd_runtime.json',dict(attempted_captures=4,rendered_count=3,snapshots_overwritten=1,pending_on_shutdown=False))
    write(sim/'rgbd/snapshot_events.json',[
        dict(sequence=i,source_time_s=i*.1,event='snapshot_acquired',acquisition_host_s=10+i*.1) for i in range(4)
    ]+[dict(sequence=0,event='snapshot_superseded',host_s=10.1)])
    write(sim/'rgbd/captures.json',[dict(sequence=i,source_time_s=i*.1,acquisition_host_s=10+i*.1) for i in range(1,4)])
    write(sim/'rgbd_publications.json',[dict(sequence=i,source_time_s=i*.1,publication_host_s=10.01+i*.1) for i in range(1,4)])
    lines(tmp_path/'detections.jsonl',[dict(sequence=i,source_epoch='epoch-a',source_time_s=i*.1,boxes=[{}],counts={}) for i in (2,3)])
    lines(tmp_path/'detector_events.jsonl',[dict(sequence=1,source_epoch='epoch-a',event='latest_overwritten',host_s=10.15)])
    invalid=person(2,valid=False)
    good=person(3)
    timeout=dict(good,available=False,consumer_valid=False,reason='source_timeout',observations=[],arrival_host_s=10.8)
    lines(tmp_path/'persons.jsonl',[invalid,good,timeout])
    lines(tmp_path/'local_status.jsonl',[dict(sequence='3',reason='fresh_surface',mode='SHADOW',host_age_s='.12',update_ms='.1')])
    summary,frames=analyze(tmp_path)
    assert summary['frame_outcomes']==dict(snapshot_superseded=1,detector_latest_overwritten=1,
        positions_quality_rejected=1,valid_position_frame=1)
    assert summary['frame_accounting']['total_rows']==4
    assert summary['frame_accounting']['typed_emissions']==3
    assert summary['frame_accounting']['watchdog_reemissions']==1
    assert frames[2]['position_rejection_reasons']=={'ambiguous_depth_boundary':1}
    assert frames[3]['social']['local']['fresh_surface_updates']==1
    assert frames[3]['social']['local']['planning_effect'] is False


def test_legacy_counters_do_not_invent_individual_overwrite_events(tmp_path):
    sim=tmp_path/'simulation'
    write(sim/'configuration.json',dict(epoch='epoch-a',scenario=dict(duration_s=1)))
    write(sim/'rgbd/rgbd_runtime.json',dict(attempted_captures=2,rendered_count=2))
    write(sim/'rgbd/captures.json',[dict(sequence=i,source_time_s=i*.1) for i in range(2)])
    write(sim/'rgbd_publications.json',[dict(sequence=i,source_time_s=i*.1) for i in range(2)])
    lines(tmp_path/'detections.jsonl',[dict(sequence=1,source_time_s=.1,counts=dict(overwritten=1,processed=1))])
    lines(tmp_path/'persons.jsonl',[person(1)])
    summary,frames=analyze(tmp_path)
    assert frames[0]['outcome']=='published_not_processed_unknown'
    assert frames[0]['detector_events'] is None
    assert 'detector_events' in frames[0]['unknowns']
    assert summary['frame_accounting']['detector_final_aggregate_counters']['overwritten']==1


def test_same_sequence_in_two_epochs_never_cross_joins_epochless_status(tmp_path):
    lines(tmp_path/'persons.jsonl',[person(1,epoch='epoch-a'),person(1,epoch='epoch-b')])
    lines(tmp_path/'local_status.jsonl',[dict(sequence='1',reason='fresh_surface',mode='SHADOW',host_age_s='.12')])
    lines(tmp_path/'geometry_events.jsonl',[dict(event='depth_received',stamp_ns=100000000,host_s=10)])
    summary,frames=analyze(tmp_path)
    assert len(frames)==2
    assert {r['source_epoch'] for r in frames}=={'epoch-a','epoch-b'}
    assert summary['social']['local']['ambiguous_fresh_status_unlinked']==1
    assert summary['frame_accounting']['unlinked_events']['geometry_events:depth_received']==1
    assert all(not f['social']['local']['records'] for f in frames)


def test_foreign_clock_age_unavailable_and_invalid_array_ends_ttl_window(tmp_path):
    good=person(0)
    invalid=dict(person(1),available=False,consumer_valid=False,observations=[],arrival_host_s=10.15)
    foreign=dict(person(2),received_clock_id='boot:other')
    coverage=ttl_windows([good,invalid,foreign],10.,11.)
    assert abs(coverage['any_person_upper_bound_covered_host_s']-.05)<1e-10
    lines(tmp_path/'persons.jsonl',[foreign])
    summary,frames=analyze(tmp_path)
    assert frames[0]['latencies_s']['acquisition_to_consumer_host_s'] is None
    assert summary['stage_latencies_s']['acquisition_to_consumer_host_s']['count']==0


def test_actual_partial_horizon_and_color_publish_boundary_are_used(tmp_path):
    sim=tmp_path/'simulation'
    write(sim/'configuration.json',dict(epoch='epoch-a',scenario=dict(duration_s=30.)))
    write(sim/'runtime.json',dict(control_samples=500,controller_dt_s=.002,state='ERROR'))
    write(sim/'rgbd/captures.json',[dict(sequence=0,source_time_s=0.,acquisition_host_s=10.)])
    write(sim/'rgbd_publications.json',[dict(sequence=0,source_time_s=0.,
        color_published_host_s=10.01,publication_host_s=10.04)])
    lines(tmp_path/'detections.jsonl',[dict(sequence=0,source_epoch='epoch-a',source_time_s=0.,image_arrival_host_s=10.02)])
    lines(tmp_path/'persons.jsonl',[person(0)])
    summary,frames=analyze(tmp_path)
    assert summary['source_duration_s']==1.
    assert summary['frame_accounting']['valid_position_hz']==1.
    assert summary['frame_accounting']['valid_position_frames_per_requested_source_second']==1/30
    assert abs(frames[0]['latencies_s']['source_color_publication_end_to_detector_image_arrival_s']-.01)<1e-12
    assert frames[0]['publication_boundary_evidence']['color']=='component_publish_end'
    assert frames[0]['publication_boundary_evidence']['depth']=='all_messages_publish_end_proxy'


def test_known_downstream_observation_does_not_invent_missing_capture_loss(tmp_path):
    lines(tmp_path/'persons.jsonl',[person(3)])
    summary,frames=analyze(tmp_path)
    assert frames[0]['outcome']=='valid_position_frame'
    assert frames[0]['capture'] is None
    assert frames[0]['detector_result'] is None
    assert 'capture_event' in frames[0]['unknowns']
    assert summary['frame_accounting']['valid_position_frames']==1
    assert summary['frame_accounting']['valid_position_hz'] is None


def test_reader_trace_uses_integer_gap_and_reports_only_observed_burst(tmp_path):
    rows=[]
    for order,seq,stamp,steady in [(1,5,100000000,1000000000),(2,6,120000000,1300000000),
                                   (3,7,140000000,1300100000),(4,15,300000000,1300200000)]:
        rows.append(dict(callback_order=order,dds_publication_sequence=seq,header_ns=stamp,steady_ns=steady,
            epoch='e',publisher_gid='g',dds_source_ns=steady,dds_receive_ns=steady+100,
            dds_reception_sequence=2**64-1))
    gap=dict(rows[-1],old_header_ns=140000000,dt_ns=160000000)
    text=''.join('spatial_reader_trace '+json.dumps(row)+'\n' for row in rows)
    text+='spatial_reader_gap '+json.dumps(gap)+'\n'
    text+='spatial_reader_summary '+json.dumps(dict(accepted=3,callbacks=4,rejected=1))+'\n'
    path=tmp_path/'reader.txt';path.write_text(text)
    result=spatial_trace_analysis(path)
    assert result['gap_events'][0]['dt_ns']==160000000
    assert result['longest_retained_callback_host_gap']['callback_steady_gap_ms']==300.
    assert result['callbacks_after_longest_hiatus_burst']['callback_orders']==[2,3]
    assert result['unsupported_dds_reception_sequence'] is True
    assert result['production_stability_passed'] is False
