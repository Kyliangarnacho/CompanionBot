#!/usr/bin/env python3
"""Post-hoc source-exact visibility/detection/native-reason accounting only."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path

import numpy as np

ROOT=Path(__file__).resolve().parents[2]


def rows(path):
    return [json.loads(x) for x in Path(path).read_text().splitlines() if x]


def box_actor_support(labels, bbox):
    h,w=labels.shape
    x,y,xx,yy=bbox
    region=labels[max(0,int(np.floor(y))):min(h,int(np.ceil(yy))),max(0,int(np.floor(x))):min(w,int(np.ceil(xx)))]
    return dict(Counter(int(v) for v in region[region>=0].flat))


def classify(frame, labels, detection, persons):
    """Diagnostic box-to-surface association, never permanent person identity.

    Match if a box covers over half of the actually visible actor's pixels and
    that actor owns the majority of person pixels in the box. Ambiguous boxes
    remain ambiguous. This post-hoc rule grants no observation/motion validity.
    """
    output=[]
    boxes=detection.get('boxes',[]) if detection else []
    box_counts=[box_actor_support(labels,b['bbox']) for b in boxes]
    for actor in frame['actors']:
        index=actor['actor_index'];pixels=actor['visible_pixels']
        matching=[]
        for box,counts in zip(boxes,box_counts):
            count=counts.get(index,0)
            if pixels and count>.5*pixels and count>.5*sum(counts.values()):
                matching.append(box['track_id'])
        observations=[o for p in persons for o in p.get('observations',[]) if o['track_id'] in matching]
        if not pixels:reason='occluded' if actor['inside_camera_frustum'] else 'out_of_view'
        elif not detection:reason='exact_source_detector_output_missing'
        elif not detection['raw_person_count']:reason='visible_but_no_yolo_person'
        elif not matching:reason='visible_but_no_uniquely_matching_tracked_box'
        elif not persons:reason='tracked_but_no_exact_source_native_array'
        elif any(o['position_valid'] for o in observations):reason='position_valid'
        elif observations:reason='native_position_rejected'
        else:reason='native_array_unavailable_or_no_matching_track'
        output.append(dict(actor_index=index,visible_pixels=pixels,diagnostic_matching_track_ids=matching,
            classification=reason,native_reasons=dict(Counter(o['reason'] for o in observations)),
            native_array_reasons=dict(Counter(p['reason'] for p in persons)),
            native_consumer_reasons=dict(Counter(p.get('consumer_reason','') for p in persons))))
    return output


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--project-dir',type=Path,default=ROOT/'models/minisegway/observable_encounter_v1')
    a=p.parse_args();root=a.project_dir
    accounting=[];summary=[]
    for case in sorted((root/'results/encounters').glob('*')):
        if not case.is_dir():continue
        frames=rows(case/'visibility.jsonl')
        detections={(r['source_epoch'],r['sequence']):r for r in rows(case/'detections.jsonl')}
        records=[]
        for frame in frames:
            key=(frame['source_epoch'],frame['sequence']);raw=np.load(case/frame['posthoc_file'])
            if int(raw['sequence'])!=frame['sequence'] or float(raw['source_time_s'])!=frame['source_time_s']:
                raise ValueError('posthoc_source_mismatch')
            result=classify(frame,raw['visible_actor_index'],detections.get(key),[])
            # Sensor campaign deliberately has no native output; don't relabel
            # that known absence as a geometry rejection.
            for r in result:
                if r['classification']=='tracked_but_no_exact_source_native_array':r['classification']='visible_with_original_yolo_bytetrack_box_offline_only'
            records.extend(result);accounting.append(dict(scene=case.name,sequence=frame['sequence'],source_time_s=frame['source_time_s'],actors=result))
        summary.append(dict(scene=case.name,person_source_samples=len(records),classifications=dict(Counter(r['classification'] for r in records))))
    history=root/'results/historical_visibility'
    hsummary=[]
    if (history/'visibility.jsonl').exists():
        grouped={}
        for frame in rows(history/'visibility.jsonl'):
            stem=Path(frame['run']).name+'_'+str(frame['sequence']).zfill(6)
            raw=np.load(history/(stem+'_posthoc.npz'))
            result=classify(frame,raw['visible_actor_index'],frame['original_detection'],frame['original_person_observations'])
            record=dict(run=frame['run'],sequence=frame['sequence'],source_time_s=frame['source_time_s'],actors=result)
            accounting.append(record);grouped.setdefault(frame['run'],[]).append(record)
        for run,frames in grouped.items():
            late=[p for f in frames if f['source_time_s']>10.626 for p in f['actors']]
            hsummary.append(dict(run=run,late_person_samples=len(late),classifications=dict(Counter(p['classification'] for p in late)),
                native_reasons=dict(sum((Counter(p['native_reasons']) for p in late),Counter()))))
    (root/'results/encounter_accounting.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in accounting))
    (root/'results/encounter_accounting_summary.json').write_text(json.dumps(dict(scenes=summary,historical=hsummary,
        meaning='Source-exact diagnostic surface/box association, not runtime identity certification; no GT enters perception',
        unresolved='If a visible actor has no uniquely matching tracked box but raw_person_count>0, these archived outputs cannot separate detector miss from tracker rejection for that particular actor.'),indent=2)+'\n')
    print(json.dumps(dict(scenes=summary,historical=hsummary),indent=2))

if __name__=='__main__':main()
