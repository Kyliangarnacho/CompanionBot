"""Read-only version/owner audit for the single RGB-D shadow data chain."""
import argparse
import ast
import hashlib
import importlib.util
import json
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[2]

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()

def main():
    cli=argparse.ArgumentParser(description=__doc__);cli.add_argument('--output',type=Path,required=True)
    args=cli.parse_args();cfg=json.loads((ROOT/'models/minisegway/rgbd_foundation/config/runtime_baseline.json').read_text())
    checks={};details={}
    packages=sorted(ET.parse(p).getroot().findtext('name') for p in (ROOT/'ros2_ws/src').glob('*/package.xml'))
    checks['same_eight_packages']=len(packages)==cfg['ros_package_count']==8
    details['packages']=packages
    binding=json.loads((ROOT/cfg['map_binding']).read_text())
    checks['canonical_map_version']=binding['map_version']==cfg['map_version']
    checks['motion_gate_unchanged']=not cfg['person_observation_motion_authority'] and not cfg['follow_visual_acceptance'] and not cfg['q_actuator_augmentation']
    owner=(ROOT/'ros2_ws/src/companionbot_perception/companionbot_perception/runtime/owner.py').read_text()
    checks['formal_legacy_depth_disabled']='legacy_metric_depth=False' in owner
    legacy=(ROOT/'ros2_ws/src/companionbot_simulation/companionbot_simulation/runtime/visual_companion.py').read_text()
    checks['legacy_motion_disabled']="valid = False" in legacy and 'legacy_metric_depth_research_only' in legacy
    checks['no_automatic_legacy_fallback']=not cfg['legacy_metric_depth_fallback']
    modules=['companionbot_perception.ros.rgbd_detector','companionbot_simulation.core.rgbd_scene',
             'companionbot_simulation.runtime.rgbd','companionbot_simulation.ros.rgbd_source']
    details['python_modules']={}
    for name in modules:
        rel=Path(*name.split('.')).with_suffix('.py')
        source=ROOT/'ros2_ws/src'/name.split('.')[0]/rel
        installed=Path(importlib.util.find_spec(name).origin)
        checks['installed_matches_'+name]=sha(source)==sha(installed)
        tree=ast.parse(source.read_text());imports=[]
        for n in ast.walk(tree):
            if isinstance(n,ast.Import):imports.extend(a.name for a in n.names)
            elif isinstance(n,ast.ImportFrom):imports.append(n.module or '')
        checks['no_motion_import_'+name]=not any(x.startswith(('companionbot_follow','companionbot_control','companionbot_behavior')) for x in imports)
        details['python_modules'][name]=dict(source=str(source),loaded=str(installed),sha256=sha(installed))
    messages=['RgbdFrameMetadata','PersonDetection','PersonDetectionArray','PersonObservation','PersonObservationArray']
    details['messages']={}
    for name in messages:
        source=ROOT/'ros2_ws/src/companionbot_interfaces/msg'/(name+'.msg')
        installed=ROOT/'ros2_ws/install/companionbot_interfaces/share/companionbot_interfaces/msg'/(name+'.msg')
        checks['installed_msg_'+name]=source.is_file() and installed.is_file() and sha(source)==sha(installed)
        details['messages'][name]=sha(source)
    details['native_binaries']={}
    for name in ['person_observation','person_observation_recorder']:
        binary=ROOT/'ros2_ws/install/companionbot_perception/lib/companionbot_perception'/name
        checks['installed_native_'+name]=binary.is_file()
        details['native_binaries'][name]=dict(path=str(binary),sha256=sha(binary))
    camera=ROOT/'models/minisegway/rgbd_foundation/config/rgbd_camera.json'
    details['camera_config_sha256']=sha(camera)
    result=dict(passed=all(checks.values()),checks=checks,details=details)
    args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2));return 0 if result['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
