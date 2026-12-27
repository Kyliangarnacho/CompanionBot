"""Export unqualified V1 device geometry/URDF from the canonical manufacturing budget.

No plant/control synthesis and no calibration acceptance. Physical mount, count
polarity and mass evidence must be accepted separately before publication.
"""
import argparse
import hashlib
import json
from pathlib import Path
import math
import xml.etree.ElementTree as ET


def export(parameters,output):
    parameters=parameters.resolve();p=json.loads(parameters.read_text());g=p['geometry'];components=p['components']
    body=[c for c in components if not c['rotating']];mass=sum(c['mass_kg'] for c in body)
    com=[sum(c['mass_kg']*c['center_xyz_m'][i] for c in body)/mass for i in range(3)]
    lite=p.get('profile')=='v1_lite'
    imu=next(c for c in components if c['name']==('imu_gy521' if lite else 'lsm6dsox_breakout'))
    raw=dict(schema_version=1,source=str(parameters.relative_to(Path.cwd())),source_sha256=hashlib.sha256(parameters.read_bytes()).hexdigest(),
        qualification='DESIGN_TEMPLATE_NOT_MEASURED',mj_to_ros=[[1,0,0],[0,1,0],[0,0,1]],
        wheel_radius_m=g['wheel_radius_m'],wheel_width_m=g['wheel_width_m'],wheel_separation_m=g['track_width_m'],
        ros_left_encoder_index=0,ros_right_encoder_index=1,imu_xyz_m=imu['center_xyz_m'],chassis_mass_kg=mass,chassis_com_m=com,
        wheel_mass_kg=next(c['mass_kg'] for c in components if c['name']==('wheel_1' if lite else 'wheel_left')))
    raw['geometry_id']=hashlib.sha256(json.dumps(raw,sort_keys=True).encode()).hexdigest()
    output.mkdir(parents=True,exist_ok=True);(output/'geometry.json').write_text(json.dumps(raw,indent=2)+'\n')
    # Attitude-invariant sphere bound: all canonical component box corners.
    bound=max(math.sqrt(sum((abs(c['center_xyz_m'][i])+c['envelope_xyz_m'][i]/2)**2 for i in range(3))) for c in components)
    nav=dict(schema_version=1,source=raw['source'],source_sha256=raw['source_sha256'],method='canonical component envelope corner bound; design budget, not measured',
        physical_radius_bound_m=bound,geometric_margin_m=.02,robot_radius_m=bound+.02)
    (output/'navigation_geometry.json').write_text(json.dumps(nav,indent=2)+'\n')
    robot=ET.Element('robot',name='companionbot_v1_design_template');base=ET.SubElement(robot,'link',name='base_link')
    # Self-authored envelope geometry only; no vendor CAD or derived meshes.
    for c in body:
        v=ET.SubElement(base,'visual',name=c['name']);ET.SubElement(v,'origin',xyz=' '.join(map(str,c['center_xyz_m'])))
        ET.SubElement(ET.SubElement(v,'geometry'),'box',size=' '.join(map(str,c['envelope_xyz_m'])))
    def joint(name,parent,child,xyz,kind='fixed',axis=None):
        ET.SubElement(robot,'link',name=child);j=ET.SubElement(robot,'joint',name=name,type=kind)
        ET.SubElement(j,'parent',link=parent);ET.SubElement(j,'child',link=child);ET.SubElement(j,'origin',xyz=xyz)
        if axis:ET.SubElement(j,'axis',xyz=axis)
    joint('imu_mount','base_link','imu_link',' '.join(map(str,imu['center_xyz_m'])))
    # Rotations of optical/LiDAR mounts remain unconfirmed: do not invent them.
    for side,y in [('left',g['track_width_m']/2),('right',-g['track_width_m']/2)]:
        joint(side+'_wheel_joint','base_link',side+'_wheel_link',f'0 {y} 0','continuous','0 1 0')
    ET.indent(robot);(output/'robot.urdf').write_text(ET.tostring(robot,encoding='unicode')+'\n')
    remaining=['physical mass/IMU/encoder signs/radius measurement'] if lite else ['LiDAR mount rotation/translation confirmation','D435 optical mount extrinsic confirmation','physical mass/IMU/encoder signs/radius measurement']
    paths=dict(geometry_config=str((output/'geometry.json').resolve()),geometry_id=raw['geometry_id'],
        navigation_geometry_config=str((output/'navigation_geometry.json').resolve()),robot_description_file=str((output/'robot.urdf').resolve()),
        physical_geometry_calibration_accepted=False,unresolved=remaining)
    (output/'sensor_calibration.template.json').write_text(json.dumps(dict(schema_version=1,geometry_id=raw['geometry_id'],physical_sensor_calibration_accepted=False,physical_geometry_calibration_accepted=False,physical_actuator_calibration_accepted=False,evidence_files=[]),indent=2)+'\n')
    (output/'lidar_timing_calibration.template.json').write_text(json.dumps(dict(schema_version=1,accepted=False,usb_serial='',linux_boot_id='',driver_version='1.0.1',header_to_first_ray_s=None,uncertainty_s=None,evidence_files=[]),indent=2)+'\n')
    (output/'profile_paths.json').write_text(json.dumps(paths,indent=2)+'\n');return paths


def main():
    cli=argparse.ArgumentParser(description=__doc__);cli.add_argument('--parameters',type=Path,default=Path('models/minisegway/v1_hardware/hardware_parameters.json'))
    cli.add_argument('--output-dir',required=True,type=Path);args=cli.parse_args()
    print(json.dumps(export(args.parameters,args.output_dir),indent=2))
if __name__=='__main__':main()
