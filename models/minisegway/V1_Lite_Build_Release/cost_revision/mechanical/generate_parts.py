"""Small stock-plate/printed-mount manufacturing files; no upstream CAD meshes."""
from pathlib import Path
import csv
import hashlib
import json
import os

os.environ.setdefault('XDG_CACHE_HOME', '/tmp/companionbot-lite-cad')
import cadquery as cq
import ezdxf

OUT = Path(__file__).resolve().parent
REV = OUT.parent


def main():
    stock_holes = [{'id':f'column_{x}_{y}', 'x':x, 'y':y, 'diameter':3.3}
                   for x in [-75, 75] for y in [-50, 50]]
    specs = {
        'lower_plate': {'size':[170,120,4], 'bottom_z':-22, 'holes':stock_holes,
            'slots':[{'id':f'motor_{s}_{x}','x':x,'y':s*53,'length':8,'width':3.5,'angle':90}
                     for s in [-1,1] for x in [-10,10]] +
                    [{'id':f'battery_strap_{y}','x':48,'y':y,'length':44,'width':3.2,'angle':0}
                     for y in [-24,24]] +
                    [{'id':f'IMU_{x}','x':x,'y':-24,'length':8,'width':2.5,'angle':90}
                     for x in [-33,-17]], 'windows':[]},
        'upper_plate': {'size':[170,120,4], 'bottom_z':92,
            'holes':stock_holes+[{'id':f'Pi_{x}_{y}','x':x,'y':y,'diameter':2.8}
                                for x in [-71,-13] for y in [-24.5,24.5]],
            'slots':[{'id':f'Nucleo_clip_{x}_{y}','x':x,'y':y,'length':8,'width':3.3,'angle':0}
                     for x in [9,77] for y in [-40,40]],
            'windows':[{'id':'Pi_access','x':-42,'y':0,'size':[70,30]},
                       {'id':'Nucleo_access','x':42,'y':0,'size':[65,38]}]},
    }
    rows=[]; validate=[]; ass=cq.Assembly(name='V1_LITE_STOCK_PLATES_AND_OWN_MOUNTS')
    for name,p in specs.items():
        l,w,t=p['size']; obj=cq.Workplane('XY').box(l,w,t,centered=(True,True,False))
        for h in p['holes']:
            obj=obj.cut(cq.Workplane('XY').center(h['x'],h['y']).circle(h['diameter']/2).extrude(t))
            rows.append(dict(part=name,feature=h['id'],x_mm=h['x'],y_mm=h['y'],diameter_mm=h['diameter'],length_mm='',width_mm='',angle_deg=''))
        for h in p['slots']:
            obj=obj.cut(cq.Workplane('XY').center(h['x'],h['y']).slot2D(h['length'],h['width'],h['angle']).extrude(t))
            rows.append(dict(part=name,feature=h['id'],x_mm=h['x'],y_mm=h['y'],diameter_mm='',length_mm=h['length'],width_mm=h['width'],angle_deg=h['angle']))
        for h in p['windows']:
            obj=obj.cut(cq.Workplane('XY').center(h['x'],h['y']).rect(*h['size']).extrude(t))
            rows.append(dict(part=name,feature=h['id'],x_mm=h['x'],y_mm=h['y'],diameter_mm='',length_mm=h['size'][0],width_mm=h['size'][1],angle_deg='rectangular access window; radius corners by hand'))
        cq.exporters.export(obj,str(OUT/f'{name}.step'))
        cq.exporters.export(obj.faces('<Z').wires(),str(OUT/f'{name}.dxf'))
        doc=ezdxf.readfile(OUT/f'{name}.dxf'); doc.header['$INSUNITS']=4; doc.saveas(OUT/f'{name}.dxf')
        reread=cq.importers.importStep(str(OUT/f'{name}.step')).val()
        dxf=cq.importers.importDXF(str(OUT/f'{name}.dxf')).wires().toPending().extrude(t).val()
        assert reread.isValid() and not doc.audit().has_errors
        assert abs(dxf.Volume()-obj.val().Volume())<.01
        validate.append(dict(part=name,step_valid=True,dxf_roundtrip=True,volume_mm3=obj.val().Volume(),acrylic_mass_kg=obj.val().Volume()*1.18e-6))
        ass.add(obj,name=name,loc=cq.Location(cq.Vector(0,0,p['bottom_z'])))
    # Own fallback when the inexpensive supplier bracket has a different shaft
    # height: motor face70mm, shaft centre18mm above lower plate,17mm screw pitch.
    foot=cq.Workplane('XY').box(32,25,3).translate((0,60,-16.5))
    wall=cq.Workplane('XY').box(32,2.5,34).translate((0,71.25,-1))
    bracket=foot.union(wall)
    for x in [-10,10]:
        bracket=bracket.cut(cq.Workplane('XY').center(x,53).circle(1.7).extrude(10).translate((0,0,-22)))
    for x in [0,-8.5,8.5]:
        radius=5 if x==0 else 1.65
        cut=cq.Solid.makeCylinder(radius,8,cq.Vector(x,68,0),cq.Vector(0,1,0))
        bracket=bracket.cut(cut)
        if x:
            bracket=bracket.cut(cq.Solid.makeCone(3.2,1.6,1.6,cq.Vector(x,72.6,0),cq.Vector(0,-1,0)))
    for x in [-15,12.5]:
        rib=cq.Workplane('YZ',origin=(x,0,0)).polyline([(50,-15),(70,-15),(70,9)]).close().extrude(2.5)
        bracket=bracket.union(rib)
    for sign,name in [(1,'motor_bracket_left'),(-1,'motor_bracket_right')]:
        piece=bracket if sign==1 else bracket.mirror('XZ')
        assert piece.val().isValid()
        # Export manufacturing coordinates at the local part origin.
        local=piece.translate((0,-sign*60,18))
        cq.exporters.export(local,str(OUT/f'{name}.step'))
        cq.exporters.export(local,str(OUT/f'{name}.stl'),tolerance=.05,angularTolerance=.1)
        ass.add(piece,name=name)
        validate.append(dict(part=name,step_valid=True,stl_exported=True,volume_mm3=piece.val().Volume(),PETG_mass_kg=piece.val().Volume()*1.27e-6))
    # Adjustable edge clips. These clamp PCB edges, never drill the Nucleo PCB.
    clip=cq.Workplane('XY').box(12,12,9,centered=(True,True,False))
    clip=clip.cut(cq.Workplane('XY').box(14,9,2.1).translate((0,-3,6.05)))
    clip=clip.cut(cq.Workplane('XY').center(0,3).circle(1.7).extrude(12))
    cq.exporters.export(clip,str(OUT/'nucleo_edge_clip.step'))
    cq.exporters.export(clip,str(OUT/'nucleo_edge_clip.stl'),tolerance=.05,angularTolerance=.1)
    validate.append(dict(part='nucleo_edge_clip',quantity=4,step_valid=clip.val().isValid(),volume_mm3=clip.val().Volume(),PETG_mass_kg_each=clip.val().Volume()*1.27e-6))
    # Parts shown here are OWN manufacturing parts. Purchased board/motor/wheel
    # visual envelopes are drawn in the SVG, not copied supplier CAD.
    ass.export(str(OUT/'own_parts_assembly.step'))
    (OUT/'design.json').write_text(json.dumps(specs,indent=2)+'\n')
    with (OUT/'hole_table.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    (OUT/'cad_validation.json').write_text(json.dumps(dict(own_part_checks=validate,hardware_verified=False,scope='Actual own STEP validity and plate DXF reimport/volume; no purchased mesh or bearing-life claim'),indent=2)+'\n')
    (OUT/'cad_manifest.json').write_text(json.dumps({f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(OUT.iterdir()) if f.is_file() and f.name!='cad_manifest.json'},indent=2)+'\n')
    print(json.dumps(dict(plate_DXF=2,own_STEP=6,printed_part_STL=3,valid=True)))


if __name__=='__main__':
    main()
