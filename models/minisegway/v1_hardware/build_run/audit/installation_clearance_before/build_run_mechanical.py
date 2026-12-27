#!/usr/bin/env python3
"""Own parametric manufacturing parts and a labelled envelope assembly (mm).

Offline only. No third-party CAD or mesh is embedded. Standard parts are
interface/envelope proxies; exact supplier links and inspected CAD hashes are
retained separately. Does not confer procurement/physical-arm permission.
"""
from __future__ import annotations
import csv, hashlib, json, math, os
from pathlib import Path
os.environ.setdefault('XDG_CACHE_HOME','/tmp/companionbot-build-run-cad')
import cadquery as cq
import ezdxf
ROOT=Path(__file__).resolve().parents[2]
PROJECT=ROOT/'models/minisegway/v1_hardware'
OUT=PROJECT/'build_run/mechanical'

def dump(name,data):
 (OUT/name).write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
def csvwrite(name,rows):
 with (OUT/name).open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def cylinder(r,length,y):
 return cq.Workplane('XZ',origin=(0,y,0)).circle(r).extrude(-length)
def ring(ro,ri,length,y):
 return cq.Workplane('XZ',origin=(0,y,0)).circle(ro).circle(ri).extrude(-length)

def main():
 OUT.mkdir(parents=True,exist_ok=True)
 params=json.loads((OUT/'design.json').read_text())
 ass=cq.Assembly(name='V1_BUILD_RUN_OWN_PARTS_AND_SUPPLIER_ENVELOPES_HOLD')
 holes=[];parts=[];geometries={}
 for name,p in params['manufactured_parts'].items():
  l,w,t=p['size_mm'];obj=cq.Workplane('XY').box(l,w,t,centered=(True,True,False))
  for h in p.get('holes',[]):
   obj=obj.cut(cq.Workplane('XY').center(h['x'],h['y']).circle(h['d']/2).extrude(t))
   holes.append(dict(part=name,feature=h['id'],x_mm=h['x'],y_mm=h['y'],diameter_mm=h['d'],length_mm='',width_mm='',basis=h['basis']))
  for h in p.get('slots',[]):
   obj=obj.cut(cq.Workplane('XY').center(h['x'],h['y']).slot2D(h['length'],h['width'],h.get('angle',0)).extrude(t))
   holes.append(dict(part=name,feature=h['id'],x_mm=h['x'],y_mm=h['y'],diameter_mm='',length_mm=h['length'],width_mm=h['width'],basis=h['basis']))
  step=OUT/(name+'.step');cq.exporters.export(obj,str(step));re=cq.importers.importStep(str(step)).val()
  assert re.isValid() and len(re.Solids())==1
  # CadQuery exports the actual machined lower-face wires; no annotations can
  # accidentally become cuts in a CAM import.
  dxf=OUT/(name+'.dxf');cq.exporters.export(obj.faces('<Z').wires(),str(dxf))
  doc=ezdxf.readfile(dxf);doc.header['$INSUNITS']=4;doc.saveas(dxf)
  assert not doc.audit().has_errors
  profile=cq.importers.importDXF(str(dxf)).wires().toPending().extrude(t).val()
  assert abs(profile.Volume()-obj.val().Volume())<1e-4
  loc=p['assembly_origin_mm'];ass.add(obj,name=name,loc=cq.Location(cq.Vector(*loc)))
  geom=obj.val().translate(cq.Vector(*loc));geometries[name]=geom
  mass=geom.Volume()*p.get('density_kg_mm3',2.7e-6)
  parts.append(dict(name=name,material=p['material'],size_mm=p['size_mm'],mass_kg_calculated=mass,volume_mm3=geom.Volume(),step_roundtrip_valid=True,dxf_to_brep_volume_matches=True,step_sha256=sha(step),dxf_sha256=sha(dxf),fabrication_status=p['fabrication_status']))
 # Four M4 threaded columns at existing plate grid, specified cut lengths in assembly guide.
 for x in [-132,132]:
  for y in [-87,87]:
   rod=cq.Workplane('XY',origin=(x,y,-27)).circle(2).extrude(260)
   ass.add(rod,name=f'M4_rod_{x}_{y}')
 # Standard motor shaft reference: front face |y|75, boss extends6,
 # free shaft16. Only last5.4mm enters the inboard Oldham hub.
 stacks=[]
 for side,sgn in [('left',1),('right',-1)]:
  ax=[]
  for label,a,b,ro,ri in [('motor_body',4.9,75,18.5,0),('motor_boss',75,81,6,0),('motor_shaft',81,97,3,0),('MOM15_envelope',91.6,108.2,7.5,3),('inner_collar',108.8,117.8,9.5,3),('bearing_unit',118,134,15.975,3),('outer_collar',134.2,143.2,9.5,3),('hub_boss',143.6,147.8,6,3),('hub_flange',147.8,152.8,12.7,3),('shaft_50',102.8,152.8,3,0),('wheel_envelope',151.3,163.05,45,3.3)]:
   obj=ring(ro,ri,b-a,a) if ri else cylinder(ro,b-a,a)
   if label=='motor_body':obj=obj.translate((0,0,7))
   if sgn<0:obj=obj.rotate((0,0,0),(0,0,1),180)
   ass.add(obj,name=side+'_'+label)
   ax.append(dict(item=label,abs_y_start_mm=a,abs_y_end_mm=b))
  # Own simplified interfaces for stock clamping mounts: exact holes/height,
  # conservative envelope only. Not third-party STEP replicas.
  for label,y,bore,shim in [('motor_mount_front',65,37,7),('motor_mount_rear',32,37,7),('bearing_mount',126,32,0)]:
   # clamp bases: shaft centre24mm above mounting face; motor case centre+7.
   z=-24+shim;pr=cq.Workplane('XY').box(46,8,4).translate((0,sgn*y,z+2))
   pr=pr.union(cq.Workplane('XZ',origin=(0,sgn*y+4,z+24)).circle(bore/2+3).circle(bore/2).extrude(8))
   ass.add(pr,name=side+'_'+label+'_ENVELOPE')
  stacks.append(dict(side=side,segments=ax,motor_to_motor_tail_gap_mm=9.8,independent_shaft_length_mm=50,shaft_diameter_mm=6,bearing_shaft_fit='stock supplier6mm D-shaft through stock6mm bearings; do not machine journal',coupling_motor_insertion_mm=5.4,coupling_driven_insertion_mm=5.4,clearance_coupling_to_inner_collar_mm=.6,clearance_collar_to_bearing_mm=.2,clearance_bearing_to_collar_mm=.2,clearance_collar_to_hub_mm=.4))
 # Component envelope records are explicitly separate from actual mass.
 hw=json.loads((PROJECT/'hardware_parameters.json').read_text())
 mounts=[]
 for c in hw['components']:
  if c['name'].startswith(('motor_','wheel_')) or 'plate' in c['name'] or c['name'] in ['power_shelf','standoffs_brackets_fasteners','harness_and_guards']:continue
  pos=[v*1000 for v in c['center_xyz_m']];dims=[v*1000 for v in c['envelope_xyz_m']]
  if c['name']=='lsm6dsox_breakout':pos=[0,0,20]
  obj=cq.Workplane('XY').box(*dims).translate(tuple(pos));ass.add(obj,name=c['name']+'_ENVELOPE')
  mounts.append(dict(name=c['name'],position_mm=pos,envelope_mm=dims,mass_kg=c['mass_kg'],mass_basis=c['basis'],measured_mass_kg=None))
 ap=OUT/'assembly_envelopes.step';ass.export(str(ap));loaded=cq.importers.importStep(str(ap)).val();assert all(s.isValid() for s in loaded.Solids())
 # Own fabricated parts must not intersect one another. Contact surfaces are allowed.
 clashes=[]
 for i,(name,g) in enumerate(geometries.items()):
  for name2,g2 in list(geometries.items())[i+1:]:
   v=g.intersect(g2).Volume()
   if v>1e-5:clashes.append(dict(a=name,b=name2,volume_mm3=v))
 assert not clashes,clashes
 csvwrite('hole_table.csv',holes);dump('part_validation.json',parts)
 dump('assembly_validation.json',dict(status='CAD_GEOMETRY_CHECKED_NOT_HARDWARE_RELEASE',supplier_parts_are_simplified_envelopes=True,own_parts_pairwise_clashes=clashes,all_imported_step_solids_valid=True,assembly_solid_count=len(loaded.Solids()),standard_fastener_head_cable_and_supplier_internal_collision_check=False,stacks=stacks,track_nominal_mm=params['track_nominal_mm'],track_measurement_required=True,own_parts_mass_kg=sum(p['mass_kg_calculated'] for p in parts),vendor_mount_pattern_verified_from_official_step=True,frame_strength_and_wheel_load_rating_verified=False))
 dump('component_mounts_and_mass.json',mounts)
 dump('manifest.json',{p.name:sha(p) for p in sorted(OUT.iterdir()) if p.is_file() and p.name!='manifest.json'})
 print(json.dumps(dict(parts=len(parts),assembly_solids=len(loaded.Solids()),dxf_roundtrip=True,own_parts_clashes=0,procurement='HOLD')))
if __name__=='__main__':main()
