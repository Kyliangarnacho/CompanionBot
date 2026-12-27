"""Finite Bookstore RGB-D/YOLO/typed shadow-consumer acceptance. No motion request.

Starts the existing physics launch and original AI adapter, plus C++ geometry
and recorder. This is a diagnostic, not a second interaction entry point.
Truth files are read only by a separate post-hoc evaluator after shutdown.
"""
import argparse
from collections import Counter, OrderedDict
import json
import hashlib
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from visualization_msgs.msg import MarkerArray
from companionbot_interfaces.msg import RgbdFrameMetadata, PersonObservationArray, BalanceState
from runtime_resources import RuntimeResourceSampler

ROOT=Path(__file__).resolve().parents[2]

def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--output-dir',type=Path,required=True)
    cli.add_argument('--config',type=Path,default=ROOT/'models/minisegway/rgbd_foundation/config/rgbd_runtime.json')
    cli.add_argument('--duration',type=float,default=12.)
    cli.add_argument('--domain-id',type=int,default=94)
    cli.add_argument('--render-off',action='store_true')
    cli.add_argument('--dds-profile',type=Path)
    args=cli.parse_args();out=args.output_dir.resolve()
    out.mkdir(parents=True,exist_ok=False)
    os.environ.update(ROS_DOMAIN_ID=str(args.domain_id), ROS_LOG_DIR=str(out/'ros_logs'),
        OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MUJOCO_GL='egl')
    if args.dds_profile:
        profile=args.dds_profile.resolve()
        if not profile.is_file():raise FileNotFoundError(profile)
        os.environ['FASTRTPS_DEFAULT_PROFILES_FILE']=str(profile)
    config=args.config.resolve()
    if args.render_off: config=config.with_name('rgbd_render_off.json')
    rclpy.init();node=Node('rgbd_pipeline_acceptance')
    counts=Counter();sources=[];observed=[];markers=[];states=[];cache=OrderedDict();saved=set();processes=[];handles=[]
    def key(h):return (h.stamp.sec,h.stamp.nanosec,h.frame_id)
    def received(kind,m):
        counts[kind]+=1
        if kind=='persons':
            observed.append(dict(source_sequence=m.source.sequence,available=m.available,reason=m.reason,
                people=len(m.observations),valid_positions=sum(p.position_valid for p in m.observations),
                source_age_s=m.source_age_s,arrival_host_s=time.perf_counter()))
            return
        if kind=='markers':
            markers.append(sum(x.action==0 for x in m.markers));return
        entry=cache.setdefault(key(m.header),{})
        entry[kind]=m
        if kind=='metadata':sources.append(dict(sequence=m.color_source.sequence,
            source_time_s=m.color_source.source_time_s,stamp_s=m.header.stamp.sec+m.header.stamp.nanosec*1e-9,
            frame_id=m.header.frame_id,depth_frame_id=m.depth_header.frame_id,
            skew_bound_s=m.synchronization_bound_s,valid=m.valid,sensor_model=m.sensor_model))
        if all(x in entry for x in ('color','depth','metadata','info')):
            seq=entry['metadata'].color_source.sequence
            if seq%15==0 and seq not in saved:
                color,depth,info=entry['color'],entry['depth'],entry['info']
                rgb=np.frombuffer(color.data,np.uint8).reshape(color.height,color.step)[:,:color.width*3].reshape(color.height,color.width,3)
                z=np.frombuffer(depth.data,'<f4').reshape(depth.height,depth.step//4)[:,:depth.width]
                np.savez_compressed(out/f'sensor_{seq:05d}.npz',rgb=rgb,depth_m=z,K=np.array(info.k).reshape(3,3),
                    source_time_s=entry['metadata'].color_source.source_time_s,sequence=seq)
                saved.add(seq)
        while len(cache)>16:cache.popitem(last=False)
    for kind,typ,topic in [('color',Image,'color/image_raw'),('depth',Image,'aligned_depth_to_color/image_raw'),
                          ('info',CameraInfo,'color/camera_info'),('metadata',RgbdFrameMetadata,'metadata')]:
        node.create_subscription(typ,'/companionbot/rgbd/'+topic,lambda m,k=kind:received(k,m),qos_profile_sensor_data)
    node.create_subscription(PersonObservationArray,'/companionbot/rgbd/persons',lambda m:received('persons',m),10)
    node.create_subscription(MarkerArray,'/companionbot/rgbd/person_markers',lambda m:received('markers',m),10)
    node.create_subscription(BalanceState,'/companionbot/state/balance',lambda m:states.append(dict(
        epoch=m.meta.source_epoch,sequence=m.meta.sequence,source_time_s=m.meta.source_time_s,
        stamp_s=m.header.stamp.sec+m.header.stamp.nanosec*1e-9,arrival_host_s=time.perf_counter())),qos_profile_sensor_data)
    def start(name,cmd):
        f=(out/(name+'.txt')).open('w');handles.append(f)
        p=subprocess.Popen(cmd,cwd=ROOT,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        processes.append((name,p));return p
    rosargs=['--ros-args','-r','__ns:=/companionbot','-p','use_sim_time:=true']
    summary=dict(passed=False,scope='Bookstore virtual RGB-D + original YOLO/ByteTrack + C++ shadow-only observations',
        motion_authority=False,hardware_execution_ready=False,config=str(config))
    profile=os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE')
    summary['dds_profile']=dict(path=profile,sha256=hashlib.sha256(Path(profile).read_bytes()).hexdigest()) if profile else None
    sampler=RuntimeResourceSampler(out/'resources',label='rgbd_acceptance').start()
    try:
        if not args.render_off:
            start('geometry',[str(ROOT/'ros2_ws/install/companionbot_perception/lib/companionbot_perception/person_observation'),*rosargs])
            start('recorder',[str(ROOT/'ros2_ws/install/companionbot_perception/lib/companionbot_perception/person_observation_recorder'),*rosargs,
                '-p','output_file:='+str(out/'persons.jsonl')])
            start('detector',[sys.executable,'-m','companionbot_perception.ros.rgbd_detector',*rosargs,
                '-p','output_file:='+str(out/'detections.jsonl')])
            # Wait for actual topic discovery, not a fabricated input frame.
            deadline=time.perf_counter()+20.
            while time.perf_counter()<deadline:
                rclpy.spin_once(node,timeout_sec=.05)
                if node.count_publishers('/companionbot/rgbd/detections') and node.count_subscribers('/companionbot/rgbd/persons')>=2:break
                if any(p.poll() is not None for _,p in processes):raise RuntimeError('consumer_startup_failed')
            else:raise TimeoutError('rgbd_consumer_discovery_timeout')
        sim=start('simulation',[sys.executable,'/opt/ros/jazzy/bin/ros2','launch','companionbot_bringup','spatial_simulation.launch.py',
            'world:=bookstore','scenario:=balance','duration_s:='+str(args.duration),'finish_grace_s:=1.0',
            'record_truth:=true','rgbd_config:='+str(config),'output_dir:='+str(out/'simulation')])
        started=time.perf_counter();deadline=started+max(90.,args.duration*5)
        while sim.poll() is None and time.perf_counter()<deadline:
            rclpy.spin_once(node,timeout_sec=.02)
            if any(p.poll() is not None for name,p in processes if name!='simulation'):
                raise RuntimeError('rgbd_consumer_exited_early')
        if sim.poll() is None:raise TimeoutError('rgbd_physics_deadline')
        if sim.returncode:raise RuntimeError('rgbd_physics_failed')
        end=time.perf_counter()+.5
        while time.perf_counter()<end:rclpy.spin_once(node,timeout_sec=.02)
        summary['physics_wall_including_startup_s']=time.perf_counter()-started
        summary['counts']=dict(counts)
        summary['valid_multi_person_frames']=sum(o['available'] and o['valid_positions']>=2 for o in observed)
        summary['valid_person_frames']=sum(o['available'] and o['valid_positions']>=1 for o in observed)
        summary['marker_frames_with_people']=sum(n>0 for n in markers)
        summary['failure_reasons']=dict(Counter(o['reason'] for o in observed if not o['available']))
        summary['passed']=(sim.returncode==0 and (args.render_off or (summary['valid_multi_person_frames']>0
            and summary['marker_frames_with_people']>0 and all(round(s['stamp_s']*1e9)==round(s['source_time_s']*1e9)
                and s['skew_bound_s']==0 for s in sources))))
    except BaseException as error:
        summary['error']=repr(error)
        raise
    finally:
        for name,p in reversed(processes):
            if p.poll() is None:
                os.killpg(p.pid,signal.SIGINT)
                try:p.wait(timeout=20.)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=10.)
        summary['process_exit_codes']={name:p.returncode for name,p in processes}
        sampler.close()
        for f in handles:f.close()
        (out/'source_probe.json').write_text(json.dumps(sources,indent=2)+'\n')
        (out/'observation_probe.json').write_text(json.dumps(observed,indent=2)+'\n')
        (out/'balance_probe.json').write_text(json.dumps(states,indent=2)+'\n')
        (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
        node.destroy_node();rclpy.shutdown()
    if not args.render_off and (out/'persons.jsonl').is_file():
        rows=[json.loads(line) for line in (out/'persons.jsonl').read_text().splitlines()]
        summary['consumer_valid_multi_person_frames']=sum(r.get('consumer_valid',False)
            and sum(p['position_valid'] for p in r['observations'])>=2 for r in rows)
        summary['consumer_rejections']=dict(Counter(r.get('consumer_reason','unspecified')
            for r in rows if not r.get('consumer_valid',False)))
        summary['passed']=summary['passed'] and summary['consumer_valid_multi_person_frames']>0
        (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))
    return 0 if summary['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
