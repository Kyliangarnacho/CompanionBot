#!/usr/bin/env python3
"""Diagnostic design review: own draft plates, no procurement/fabrication release.

Uses the RC0 JSON as the sole inherited dimensional/mass source.  Editable new
features live in mechanical/design_parameters.json.  STEP is neutral BREP, DXF
is millimetres; neither file carries a claim that missing interfaces are known.
"""
from __future__ import annotations

import csv
import hashlib
import importlib.metadata
import json
import math
import os
from pathlib import Path

os.environ.setdefault("XDG_CACHE_HOME", "/tmp/companionbot-closure-cad-cache")
os.environ.setdefault("MPLCONFIGDIR", "/tmp/companionbot-closure-cad-cache/matplotlib")
import cadquery as cq
import ezdxf
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Circle, Rectangle
from scipy.optimize import brentq

ROOT = Path(__file__).resolve().parents[2]
PROJECT = ROOT / "models/minisegway/v1_hardware"
OUT = PROJECT / "design_closure/mechanical"


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def dump(name: str, value: object) -> None:
    (OUT / name).write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n")


def write_csv(name: str, rows: list[dict]) -> None:
    with (OUT / name).open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def build_plate(name: str, spec: dict, params: dict) -> tuple[cq.Workplane, dict]:
    """2D design features -> BREP/DXF -> reimport -> dimensional/area evidence."""
    length, width, thick = params["plate_dimensions_mm"]
    holes = spec["holes_mm"]
    slots = spec["rectangular_strap_slots_mm"]
    part = cq.Workplane("XY").box(length, width, thick, centered=(True, True, False))
    for h in holes:
        part = part.cut(cq.Workplane("XY").center(h["x"], h["y"])
                        .circle(h["diameter"]/2).extrude(thick))
    for s in slots:
        part = part.cut(cq.Workplane("XY").center(s["x"], s["y"])
                        .rect(s["length"], s["width"]).extrude(thick))
    step_path = OUT / f"{name}_DRAFT.step"
    cq.exporters.export(part, str(step_path))
    recovered = cq.importers.importStep(str(step_path))
    doc = ezdxf.new("R2013", units=ezdxf.units.MM)
    for layer, color in [("CUT", 7), ("DRILL_DESIGN", 3), ("DRILL_REFERENCE_HOLD", 1),
                         ("ANNOTATION_DO_NOT_CUT", 2)]:
        doc.layers.new(layer, dxfattribs={"color": color})
    model = doc.modelspace()
    model.add_lwpolyline([(-length/2,-width/2),(length/2,-width/2),
                         (length/2,width/2),(-length/2,width/2)],
                        close=True, dxfattribs={"layer":"CUT"})
    for h in holes:
        layer = "DRILL_REFERENCE_HOLD" if h["basis"] == "supplier_reference_only" else "DRILL_DESIGN"
        model.add_circle((h["x"],h["y"]),h["diameter"]/2,dxfattribs={"layer":layer})
    for s in slots:
        x,y,l,w = s["x"],s["y"],s["length"],s["width"]
        model.add_lwpolyline([(x-l/2,y-w/2),(x+l/2,y-w/2),
                             (x+l/2,y+w/2),(x-l/2,y+w/2)],close=True,
                            dxfattribs={"layer":"CUT"})
    model.add_text("DRAFT HOLD - INCOMPLETE INTERFACES - mm",dxfattribs={
        "layer":"ANNOTATION_DO_NOT_CUT","height":4,"insert":(-length/2,width/2+10)})
    dxf_path = OUT / f"{name}_DRAFT.dxf"
    doc.saveas(dxf_path)
    reread = ezdxf.readfile(dxf_path)
    audit = reread.audit()
    expected_area = length*width - sum(math.pi*(h["diameter"]/2)**2 for h in holes)
    expected_area -= sum(s["length"]*s["width"] for s in slots)
    original, reload_shape = part.val(), recovered.val()
    bb = reload_shape.BoundingBox()
    assert original.isValid() and reload_shape.isValid()
    assert len(reload_shape.Solids()) == 1
    assert abs(reload_shape.Volume()-expected_area*thick) < 1e-5
    assert not audit.has_errors
    assert reread.header["$INSUNITS"] == 4
    assert len(reread.modelspace().query("CIRCLE")) == len(holes)
    # Check the complete CUT/DRILL data flow, not just that files exist.
    imported_profile = cq.importers.importDXF(str(dxf_path),
        include=["CUT","DRILL_DESIGN","DRILL_REFERENCE_HOLD"])
    from_dxf = imported_profile.wires().toPending().extrude(thick).val()
    assert from_dxf.isValid() and len(from_dxf.Solids()) == 1
    assert abs(from_dxf.Volume() - original.Volume()) < 1e-5
    evidence = {
        "part":name,"released":False,"status":"HOLD",
        "volume_mm3":original.Volume(),"expected_volume_mm3":expected_area*thick,
        "mass_kg_at_2700kg_m3":original.Volume()*2.7e-6,
        "dimensions_mm":[bb.xlen,bb.ylen,bb.zlen],
        "step_valid_solid":True,"dxf_audit_errors":len(audit.errors),
        "dxf_to_brep_volume_matches":True,
        "hole_count":len(holes),"rectangular_slot_count":len(slots),
        "remaining_interface_ids":spec["remaining_interface_ids"],
        "step_sha256":sha(step_path),"dxf_sha256":sha(dxf_path),
    }
    return part, evidence


def load_calculations(hw: dict) -> dict:
    """Rigid statics and evaluated B stack only; no inferred gearbox rating."""
    total_mass = sum(c["mass_kg"] for c in hw["components"])
    y_moment = sum(c["mass_kg"]*c["center_xyz_m"][1] for c in hw["components"])
    track = hw["geometry"]["track_width_m"]
    face_to_contact = track/2-abs(hw["geometry"]["motor_output_face_y_m"][0])
    wheel_mass = {"left":sum(c["mass_kg"] for c in hw["components"]
                  if c["rotating"] and c["center_xyz_m"][1]>0),
                  "right":sum(c["mass_kg"] for c in hw["components"]
                  if c["rotating"] and c["center_xyz_m"][1]<0)}
    rows=[]
    for payload in [0,0.25,1]:
        mass=total_mass+payload
        left_kgf=mass/2+y_moment/track
        right_kgf=mass/2-y_moment/track
        for factor in [1,3]:
            # Shaft supports body, not the wheel's own local gravity/inertia.
            shaft_left=(left_kgf-wheel_mass["left"])*9.80665*factor
            shaft_right=(right_kgf-wheel_mass["right"])*9.80665*factor
            maxn=max(shaft_left,shaft_right)
            m=maxn*face_to_contact
            rows.append({"payload_kg":payload,"is_v1_rated":payload<=0.25,
                "vertical_load_factor":factor,"left_normal_n":left_kgf*9.80665*factor,
                "right_normal_n":right_kgf*9.80665*factor,
                "shaft_left_radial_n_gravity_only":shaft_left,
                "shaft_right_radial_n_gravity_only":shaft_right,
                "maximum_radial_n_gravity_only":maxn,
                "minimum_bending_at_selected_face_nm":m,
                "plain_round_6mm_bending_stress_lower_bound_mpa":32*m/(math.pi*0.006**3)/1e6,
                "ratio_to_pololu_practical_upper_1p5kgf":maxn/(1.5*9.80665)})
    g=hw["geometry"]
    bottom_z=g["plate_z_m"][0]-g["base_plate_dimensions_m"][2]/2
    halfx=g["base_plate_dimensions_m"][0]/2
    radius=g["wheel_radius_m"]
    clearance=lambda a: radius+bottom_z*math.cos(a)-halfx*math.sin(abs(a))
    ground_angle=brentq(clearance,0,math.pi/2)
    # B's half-space is counted from GEARBOX FACE, not the free shaft root.
    # Reference mounting side of the wheel is assumed to be its inner plane.
    # That interface remains HOLD; this evaluates exactly one specified stack.
    start=75.0
    segments=[]
    y=start
    for name,length in [("37D_front_boss",6.0),("clearance_1",0.5),
        ("NBK_MOM_15_6_6",16.6),("clearance_2",0.5),
        ("SKF_626_inboard",6.0),("clearance_3",0.5),
        ("SKF_626_outboard",6.0),("clearance_4",0.5),
        ("Pololu_1999_hub",9.2),("wheel_mount_to_tire_center_assumption",5.0)]:
        segments.append({"item":name,"y_start_mm":y,"y_end_mm":y+length})
        y+=length
    # A short, crowded support-span example: strength screen, not an install.
    # Actual installed bearing reactions must be recalculated after a design fits.
    b1=next(s for s in segments if s["item"]=="SKF_626_inboard")
    b2=next(s for s in segments if s["item"]=="SKF_626_outboard")
    p1=(b1["y_start_mm"]+b1["y_end_mm"])/2
    p2=(b2["y_start_mm"]+b2["y_end_mm"])/2
    rated_peak=next(r["maximum_radial_n_gravity_only"] for r in rows
                    if r["payload_kg"]==0.25 and r["vertical_load_factor"]==3)
    outer_reaction=rated_peak*(y-p1)/(p2-p1)
    return {"source_parameters_sha256":sha(PROJECT/"hardware_parameters.json"),
        "status":"HOLD","mass_kg":total_mass,"g_m_s2":9.80665,
        "load_rows":rows,
        "wheel_mass_kg":wheel_mass,
        "load_semantics":"normal includes wheel weight; shaft radial subtracts each rotating wheel's own local weight; shock factor represents effective3g on assembly",
        "pololu_37d_radial_axial_practical_advice_kgf":[1,1.5],
        "manufacturer_advice_is_not_a_characterized_rating":True,
        "source":"https://www.pololu.com/product/4753/faqs",
        "A_direct_mount":"REJECT: even static V1 empty/rated wheel loads exceed supplier practical upper advice",
        "face_to_contact_m":face_to_contact,
        "face_to_contact_note":"15mm from old named output_face; actual front bearing position unknown; 6mm boss semantic unresolved",
        "shaft_screen_warning":"round section omits D flat, stress concentration, material fatigue and gearbox bearing; cannot qualify shaft or bearing",
        "ground_clearance_mm_by_pitch_deg":{str(a):1000*clearance(math.radians(a)) for a in [0,2,5,8,9,10]},
        "first_base_corner_ground_contact_abs_pitch_deg":math.degrees(ground_angle),
        "ground_contact_omits_guards_fasteners_tire_compliance":True,
        "B_evaluated_coaxial_stack":{
            "gearbox_face_abs_y_mm":start,"motor_body_length_mm":70.1,
            "tail_to_tail_gap_mm":2*(start-70.1),"segments":segments,
            "calculated_tire_center_abs_y_mm":y,"existing_center_abs_y_mm":110,
            "axial_shortfall_per_side_mm":y-110,"required_track_for_this_stack_mm":2*y,
            "result":"REJECT for this specified stack at track220; not proof all possible custom B architectures are impossible",
            "inner_outer_bearing_center_span_mm":p2-p1,
            "illustrative_outboard_bearing_3g_radial_reaction_n":outer_reaction,
            "SKF_626_2RSH_C_n":2340,"SKF_626_2RSH_C0_n":950,
            "static_rating_to_illustrative_reaction_ratio":950/outer_reaction,
            "bearing_rating_not_complete_shaft_or_wheel_qualification":True,
            "motor_radial_reaction_not_qualified":True,
            "motor_coupler_shaft_insertion_and_retention_qualified":False,
            "bearing_housing_shoulder_and_axial_retentions_included":False,
            "wheel_mount_offset_is_explicit_unverified_assumption":True,
            "added_mass_adopted_kg":0,
        },
        "wheel_disc_tire_hub_load_rating_available":False,
        "mission_life_and_impact_spectrum_defined":False,
    }


def drawings(params: dict, calcs: dict) -> None:
    with PdfPages(OUT/"plate_drawings_DRAFT.pdf") as pdf:
        for name,spec in params["plates"].items():
            fig, ax = plt.subplots(figsize=(11.69,8.27))
            length,width,_=params["plate_dimensions_mm"]
            ax.add_patch(Rectangle((-length/2,-width/2),length,width,fill=False,lw=1.2))
            for h in spec["holes_mm"]:
                color="red" if h["basis"]=="supplier_reference_only" else "green"
                ax.add_patch(Circle((h["x"],h["y"]),h["diameter"]/2,fill=False,ec=color))
                ax.annotate(h["id"],(h["x"]+3,h["y"]+3),fontsize=8,color=color)
            for s in spec["rectangular_strap_slots_mm"]:
                ax.add_patch(Rectangle((s["x"]-s["length"]/2,s["y"]-s["width"]/2),
                                      s["length"],s["width"],fill=False))
                ax.annotate(s["id"],(s["x"]+9,s["y"]),fontsize=8)
            ax.annotate("",(-140,-107),(140,-107),arrowprops={"arrowstyle":"<->"})
            ax.text(0,-114,"280.0",ha="center")
            ax.annotate("",(-152,-95),(-152,95),arrowprops={"arrowstyle":"<->"})
            ax.text(-159,0,"190.0",ha="center",rotation=90)
            ax.axhline(0,color="gray",lw=.4,ls="--");ax.axvline(0,color="gray",lw=.4,ls="--")
            ax.set(xlim=(-175,175),ylim=(-125,125),aspect="equal",xlabel="+x forward / mm",ylabel="+y left / mm")
            ax.set_title(f"{name}: 6061-T6 280x190x3 mm | DRAFT HOLD",color="darkred")
            note="Origin: plate center. All hole/slot coordinates: hole_table.csv. Through all.\n"
            note+="Design dimensions only: outline +/-0.2 mm; holes +/-0.1 mm proposed, shop approval pending.\n"
            note+="Deburr edges 0.2-0.5 mm. Red holes are supplier reference only. NO FABRICATION RELEASE.\n"
            note+="Missing interfaces: "+", ".join(spec["remaining_interface_ids"])
            fig.text(.08,.03,note,fontsize=8)
            fig.tight_layout(rect=(0,.13,1,1));pdf.savefig(fig);plt.close(fig)
        fig,axs=plt.subplots(2,1,figsize=(11.69,8.27))
        ax=axs[0]
        for name,spec in params["plates"].items():
            z=spec["plate_center_z_mm"]
            ax.add_patch(Rectangle((-140,z-1.5),280,3,fill=False))
            ax.text(143,z,name,fontsize=8)
        ax.add_patch(Circle((0,0),45,fill=False,color="black"))
        ax.axhline(-45,color="black");ax.axvline(0,color="gray",ls="--",lw=.5)
        ax.set(xlim=(-180,235),ylim=(-60,260),aspect="equal",xlabel="x / mm",ylabel="z above axle / mm")
        ax.set_title("Nominal own-plate assembly: device/fastener installation incomplete - HOLD",color="darkred")
        ax=axs[1]
        for i,s in enumerate(calcs["B_evaluated_coaxial_stack"]["segments"]):
            if "clearance" in s["item"]:continue
            ax.broken_barh([(s["y_start_mm"],s["y_end_mm"]-s["y_start_mm"])],(i*.65,.5))
            ax.text(s["y_start_mm"],i*.65+.55,s["item"],fontsize=7)
        ax.axvline(110,color="red",ls="--",label="existing tire center |y|110")
        ax.set(xlim=(73,130),ylim=(-.2,7),xlabel="abs(y) / mm")
        ax.set_title("B: exactly evaluated serial coaxial stack exceeds220mm track; wheel mounting offset assumed",fontsize=10)
        ax.legend(fontsize=8)
        fig.tight_layout();pdf.savefig(fig);plt.close(fig)


def main() -> None:
    hw=json.loads((PROJECT/"hardware_parameters.json").read_text())
    params=json.loads((OUT/"design_parameters.json").read_text())
    dims=[v*1000 for v in hw["geometry"]["base_plate_dimensions_m"]]
    assert params["plate_dimensions_mm"]==dims
    results=[];assembly=cq.Assembly(name="CompanionBot_PLATES_ONLY_DRAFT_HOLD")
    hole_rows=[]
    for name,spec in params["plates"].items():
        part,result=build_plate(name,spec,params)
        results.append(result)
        assembly.add(part,name=name,loc=cq.Location(cq.Vector(0,0,spec["plate_center_z_mm"]-1.5)))
        for h in spec["holes_mm"]:
            hole_rows.append({"part":name,"id":h["id"],"x_mm":h["x"],"y_mm":h["y"],
                "type":"through_circle","diameter_or_width_mm":h["diameter"],"length_mm":"",
                "basis":h["basis"],"status":"HOLD"})
        for s in spec["rectangular_strap_slots_mm"]:
            hole_rows.append({"part":name,"id":s["id"],"x_mm":s["x"],"y_mm":s["y"],
                "type":"through_rectangle","diameter_or_width_mm":s["width"],"length_mm":s["length"],
                "basis":"own_design_unqualified_strap","status":"HOLD"})
    assembly_path=OUT/"plate_assembly_DRAFT.step"
    assembly.export(str(assembly_path))
    imported=cq.importers.importStep(str(assembly_path))
    assert len(imported.val().Solids())==4
    plate_solids=imported.val().Solids()
    for i,p in enumerate(plate_solids):
        for q in plate_solids[i+1:]:assert p.intersect(q).Volume()<1e-8
    write_csv("hole_table.csv",hole_rows)
    calcs=load_calculations(hw)
    dump("load_calculations.json",calcs)
    drawings(params,calcs)
    dump("cad_validation.json",{"source_parameters_sha256":sha(PROJECT/"hardware_parameters.json"),
        "design_parameters_sha256":sha(OUT/"design_parameters.json"),
        "tool_sha256":sha(Path(__file__)),"versions":{p:importlib.metadata.version(p)
            for p in ["cadquery","cadquery-ocp","ezdxf","numpy","scipy"]},
        "parts":results,"own_plate_assembly_solid_count":4,
        "own_plate_plate_intersection_volume_mm3":0,
        "full_robot_interference_checked":False,"fasteners_and_cables_checked":False,
        "proposed_cut_plate_total_mass_kg":sum(r["mass_kg_at_2700kg_m3"] for r in results),
        "mass_delta_not_adopted_in_canonical":True,"HARDWARE_VERIFIED":False})
    print(json.dumps({"parts":len(results),"step_valid":True,"dxf_brep_roundtrip":True,
        "A":"REJECT","B_evaluated_stack":"REJECT","DESIGN_READY":False,
        "base_corner_contact_deg":calcs["first_base_corner_ground_contact_abs_pitch_deg"]}),flush=True)
    manifest=[]
    for path in sorted(OUT.iterdir()):
        if path.name=="release_manifest.json" or not path.is_file():continue
        manifest.append({"artifact":path.name,"sha256":sha(path),"released":False,
            "status":"HOLD","reason":"A exceeds published practical radial-load advice; B evaluated stack fails packaging; full mechanical interfaces and strength unresolved"})
    dump("release_manifest.json",{"schema_version":1,"DESIGN_READY":False,
        "procurement_released":False,"full_robot_manufacturing_released":False,
        "primary_blocker":"Direct wheel load exceeds Pololu37D practical advice; no qualified load-decoupling structure fits the evaluated design",
        "artifacts":manifest})


if __name__=="__main__":main()
