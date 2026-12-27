"""Clock-domain and incomplete-window semantics of offline performance evidence."""
import json

from tools.verification.analyze_rgbd_performance import analyze, compare


def write(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value)+'\n')


def test_foreign_boot_age_is_unavailable_and_failure_prefix_stays_partial(tmp_path):
    sim = tmp_path/'simulation'
    write(sim/'configuration.json', {'scenario':{'duration_s':12.}})
    write(sim/'runtime.json', {'control_samples':500,'controller_dt_s':.002,
                              'state':'CLOSED','rgbd_source':{'published':2,'superseded':0}})
    write(sim/'rgbd/rgbd_runtime.json', {'render_enabled':True,'attempted_captures':3,
        'rendered_count':2,'snapshots_overwritten':1,'pending_on_shutdown':False,'motion_authority':False})
    write(sim/'rgbd_model.camera_config.json', {'frame_rate_hz':8.})
    write(sim/'rgbd/captures.json', [dict(sequence=0,source_time_s=.1,acquisition_host_s=10.,read_complete_host_s=10.1),
                                    dict(sequence=2,source_time_s=.3,acquisition_host_s=10.2,read_complete_host_s=10.3)])
    write(tmp_path/'summary.json', {'passed':False,'counts':{'depth':1,'metadata':2}})
    row=dict(available=True,source_epoch='epoch',sequence=0,source_age_s=.05,
        received_clock_domain='host_perf_counter',arrival_clock_domain='host_perf_counter',
        received_clock_id='boot:a',arrival_clock_id='boot:a',acquisition_host_s=10.,arrival_host_s=10.1,
        host_age_available=True,observations=[{'position_valid':True}])
    foreign=dict(row,sequence=1,received_clock_id='boot:b',arrival_host_s=10.15)
    stale=dict(row,sequence=2,available=False,source_age_s=.4,arrival_host_s=10.4,reason='host_source_stale')
    (tmp_path/'persons.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in [row,foreign,stale]))
    result=analyze(tmp_path)
    assert result['completion']['full_requested_duration_completed'] is False
    assert result['rates']['source_duration_s']==1.
    assert result['rates']['rendered_pairs_per_analyzed_source_second']==2.
    assert result['rates']['configured_sensor_hz_from_run_snapshot']==8.
    assert result['ages']['host_age_unavailable_due_to_clock_or_field_coverage']==1
    host=result['ages']['available_acquisition_to_recorder_arrival_host_s']
    assert host['count']==1 and abs(host['p95']-.1)<1e-12
    assert result['ages']['acquisition_to_recorder_arrival_host_s']['over_reference_budget_count']==1
    assert result['drops_and_rejections']['snapshot_accounting_residual']==0
    assert result['existing_control_gates']['available'] is False
    assert result['resources']['available'] is False
    assert compare([result])['render_off_comparisons']==[]
