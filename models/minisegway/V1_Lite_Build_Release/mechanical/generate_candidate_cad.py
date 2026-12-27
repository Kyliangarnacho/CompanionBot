#!/usr/bin/env python3
"""Own Lite plate geometry; supplier parts remain explicitly unverified proxies.

No third-party CAD, STL or meshes. This offline export does not release a build.
"""
import csv
import hashlib
import json
import os
from pathlib import Path

os.environ.setdefault('XDG_CACHE_HOME', '/tmp/companionbot-lite-cad')
import cadquery as cq
import ezdxf

OUT = Path(__file__).resolve().parent


def main():
    source = json.loads((OUT/'candidate_parameters.json').read_text())
    parts = []
    rows = []
    objects = {}
    ass = cq.Assembly(name='LITE_CANDIDATE_HOLD_NOT_MANUFACTURING_RELEASE')
    common = [dict(id=f'column_{x}_{y}', x=x, y=y, d=4.5)
              for x in [-100, 100] for y in [-75, 75]]
    design = {
        'base': dict(size=[220, 320, 3], origin=[0, 0, -28], holes=common + [
            dict(id=f'KP08_{x}_{y}', x=x, y=y, d=4.5)
            for x in [-21, 21] for y in [-150, -125, 125, 150]],
            slots=[dict(id=f'motor_{x}_{y}', x=x, y=y, l=20, w=4.5)
                   for x in [-15, 15] for y in [-65, 65]]),
        'power': dict(size=[220, 180, 2], origin=[0, 0, 35], holes=common,
            slots=[dict(id=f'strap_{x}_{y}', x=x, y=y, l=20, w=4.5)
                   for x in [-75, 0, 75] for y in [-40, 40]]),
        'electronics': dict(size=[220, 180, 2], origin=[0, 0, 110], holes=common + [
            dict(id=f'Pi_{x}_{y}', x=x, y=y, d=2.8)
            for x in [-84, -26] for y in [-24.5, 24.5]],
            slots=[dict(id=f'clamp_{x}_{y}', x=x, y=y, l=25, w=3.2)
                   for x in [20, 80] for y in [-40, 40]]),
        'imu_carrier': dict(size=[60, 40, 2], origin=[0, 0, 20], holes=[],
            slots=[dict(id=f'IMU_{x}', x=x, y=0, l=18, w=3.2) for x in [-10, 10]]),
    }
    for s in [-1, 1]:
        for y in [125, 150]:
            design[f'bearing_shim_{s}_{y}'] = dict(size=[55, 13, 10], origin=[0, s*y, -25],
                holes=[dict(id=f'M4_{x}', x=x, y=0, d=4.5) for x in [-21, 21]], slots=[])
    for name, p in design.items():
        l, w, t = p['size']
        obj = cq.Workplane('XY').box(l, w, t, centered=(True, True, False))
        for h in p['holes']:
            obj = obj.cut(cq.Workplane('XY').center(h['x'], h['y']).circle(h['d']/2).extrude(t))
            rows.append(dict(part=name, feature=h['id'], x_mm=h['x'], y_mm=h['y'], diameter_mm=h['d'], length_mm='', width_mm=''))
        for h in p['slots']:
            obj = obj.cut(cq.Workplane('XY').center(h['x'], h['y']).slot2D(h['l'], h['w']).extrude(t))
            rows.append(dict(part=name, feature=h['id'], x_mm=h['x'], y_mm=h['y'], diameter_mm='', length_mm=h['l'], width_mm=h['w']))
        st = OUT/(name+'.step')
        dx = OUT/(name+'.dxf')
        cq.exporters.export(obj, str(st))
        cq.exporters.export(obj.faces('<Z').wires(), str(dx))
        doc = ezdxf.readfile(dx)
        doc.header['$INSUNITS'] = 4
        doc.saveas(dx)
        reload = cq.importers.importStep(str(st)).val()
        cut = cq.importers.importDXF(str(dx)).wires().toPending().extrude(t).val()
        assert reload.isValid() and len(reload.Solids()) == 1
        assert not doc.audit().has_errors
        assert abs(cut.Volume()-obj.val().Volume()) < .001
        ass.add(obj, name=name, loc=cq.Location(cq.Vector(*p['origin'])))
        objects[name] = obj.val().translate(cq.Vector(*p['origin']))
        parts.append(dict(name=name, material='6061 aluminum', size_mm=p['size'], origin_mm=p['origin'],
            calculated_mass_kg=obj.val().Volume()*2.7e-6, step_roundtrip=True, dxf_roundtrip=True,
            status='CANDIDATE: supplier interfaces and quote unresolved'))
    clashes = []
    for i, (name, obj) in enumerate(objects.items()):
        for name2, obj2 in list(objects.items())[i+1:]:
            vol = obj.intersect(obj2).Volume()
            if vol > .001:
                clashes.append(dict(a=name, b=name2, volume_mm3=vol))
    assert not clashes, clashes
    # Supplier-independent visual proxies only. These must not become toolpaths.
    for p in source['components']:
        if 'plate' in p['name'] or 'shims' in p['name'] or p['name']=='imu_carrier':
            continue
        dims = [v*1000 for v in p['envelope_xyz_m']]
        pos = [v*1000 for v in p['center_xyz_m']]
        proxy = cq.Workplane('XY').box(*dims).translate(tuple(pos))
        ass.add(proxy, name=p['name']+'_UNVERIFIED_ENVELOPE')
    ass.export(str(OUT/'assembly_envelopes_HOLD.step'))
    with (OUT/'hole_table.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (OUT/'design.json').write_text(json.dumps(design, indent=2)+'\n')
    (OUT/'cad_validation.json').write_text(json.dumps(dict(
        own_parts=parts, own_parts_pairwise_clashes=clashes,
        supplier_geometry_verified=False, full_assembly_interference_checked=False,
        manufacturing_release=False, total_stock_mass_kg=source['total_mass_kg'],
        checks='Own STEP solids valid; own DXF planar profiles roundtrip volume; no own-part clashes. Supplier proxies, fasteners, harness not verified.'), indent=2)+'\n')
    files = [p for p in OUT.iterdir() if p.is_file() and p.name!='cad_manifest.json']
    (OUT/'cad_manifest.json').write_text(json.dumps({p.name: hashlib.sha256(p.read_bytes()).hexdigest()
        for p in sorted(files)}, indent=2)+'\n')
    print(json.dumps(dict(own_parts=len(parts), own_part_clashes=0, all_own_roundtrips=True,
                          manufacturing_release=False)))


if __name__ == '__main__':
    main()
