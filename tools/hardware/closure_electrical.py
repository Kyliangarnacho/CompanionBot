#!/usr/bin/env python3
"""Offline electrical design calculations and editable connection drawings.

Diagnostic design artifact generator, never a motor/bench/production entry point.
No network, flash, GPIO, ROS or hardware operations. Unreleased parts stay HOLD.
"""
from __future__ import annotations

import csv
import hashlib
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "models/minisegway/v1_hardware/design_closure/electrical"
CANON = ROOT / "models/minisegway/v1_hardware/hardware_parameters.json"


def write_json(name, value):
    (OUT / name).write_text(json.dumps(value, indent=2, ensure_ascii=False) + "\n")


def write_csv(name, rows):
    with (OUT / name).open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def calculate(p):
    rcs = 2490.0
    vref = 1.8 * 10000 / (3400 + 10000)
    trip = vref / (rcs * 450e-6)
    driver = {
        "candidate_id": "drv8874-4035-ref3318-r1",
        "selected_for_detailed_design_not_procurement_release": True,
        "manufacturer": "Pololu/TI", "sku": "4035 / DRV8874PWPR",
        "supply_operating_v": [4.5, 37], "logic_v": 3.3,
        "pwm_hz": 20000, "carrier_continuous_room_open_air_a": 2.1,
        "control_mode": "PH/EN: PMODE soldered locally to GND before nSLEEP rises",
        "protection_mode": "IMODE Hi-Z: fixed-off-time chop; OCP latched; nFAULT excludes normal chopping",
        "board_changes": ["Remove R2 10k SLEEP-to-VREF", "Remove R4 20k IMODE-to-GND; IMODE no harness wire", "Replace R3 with verified 2490ohm 0.1%", "Solder PMODE directly to local GND", "Fit local REF3318 and 3.40k/10.0k 0.1% VREF divider", "Fit local 1k SLEEP pulldown; 10k EN/PH pulldowns"],
        "current_sense_offset_v": 0.0, "current_sense_v_per_a": rcs * 450e-6,
        "current_sense_semantics": "Low-side mirror magnitude; no signed torque or universal coverage; preserve sampling validity",
        "vref_v_nominal": vref, "vref_total_design_tolerance_fraction": .01,
        "current_mirror_spec_tolerance_1_to_2a_fraction": .06,
        "r_ipropi_ohm": rcs, "r_ipropi_tolerance_fraction": .001,
        "hardware_trip_nominal_a": trip,
        "hardware_trip_static_min_a": trip*.99/1.001/1.06,
        "hardware_trip_static_max_a": trip*1.01/.999/.94,
        "software_current_target_a_candidate": 1.1,
        "static_bound_is_absolute_peak_bound": False,
        "timing_typical_us_only": {"blanking": 1.1, "deglitch": .6, "sense_delay": 1.6},
        "dynamic_peak_bound_a": None,
        "dynamic_peak_boundary": "Motor inductance and max switching/current-regulation timing unavailable; measure overshoot before physical arm. No guarantee from typical delay.",
        "continuously_safe_motor_current_rating": False,
        "motor_current_basis": "1.375A is 25% stall general manufacturer recommendation, not certified winding thermal rating",
        "production_default_changed": False,
        "requires_hal_profile": "offset0/gain1.1205, PH/EN, current target1.1A, independent qualification; no default arm",
        "release": "HOLD: complete assembled motor current/thermal and board modification qualification required"
    }
    empty = sum(c["mass_kg"] for c in p["components"])
    radius = p["geometry"]["wheel_radius_m"]
    wheel_mass = sum(c["mass_kg"] for c in p["components"] if c["rotating"])/2
    jw = .5 * wheel_mass * radius**2
    cases = []
    # Rotor inertia bounds below are deliberately sensitivity assumptions, not
    # a published motor parameter range. Unknown rotor inertia prevents release.
    for payload in (0.0, .25, 1.0):
        mass = empty + payload
        com = (p["dynamics_experiment"]["body_mass_kg"]*p["dynamics_experiment"]["body_com_height_above_axle_m"] + payload*p["payload"]["center_xyz_m"][2])/(p["dynamics_experiment"]["body_mass_kg"]+payload)
        for speed in (.4, .6, p["motor"]["no_load_rpm"]*2*math.pi/60*radius):
            for brake_s in (.1, .5):
                for rotor_j in (0.0, 1e-6, 5e-6):
                    e_trans = .5*mass*speed**2
                    e_wheels = jw*(speed/radius)**2
                    e_rotors = rotor_j*(p["motor"]["gear_ratio"]*speed/radius)**2
                    # Body COM cannot end below the floor. Include axle height;
                    # using only COM above axle would not be a rigorous bound.
                    e_fall = (mass-2*wheel_mass)*9.80665*(com+radius)
                    e = e_trans+e_wheels+e_rotors
                    cap = 2*.0022
                    cases.append({"payload_kg":payload,"rated":payload<=.25,"speed_m_s":speed,"brake_time_s":brake_s,
                        "rotor_inertia_each_kg_m2_sensitivity_only":rotor_j,"translation_j":e_trans,"wheels_j":e_wheels,"rotors_j":e_rotors,
                        "upright_brake_energy_j":e,"fall_gravity_energy_upper_j":e_fall,"brake_plus_fall_upper_j":e+e_fall,
                        "upright_average_regen_w_upper":e/brake_s,"fall_plus_brake_average_w_upper":(e+e_fall)/brake_s,
                        "cap_voltage_full_battery_no_sink_v":math.sqrt(14.6**2+2*e/cap),
                        "one_driver_cap_all_energy_no_sink_v":math.sqrt(14.6**2+2*e/.0022),
                        "one_driver_cap_min_tolerance_all_energy_no_sink_v":math.sqrt(14.6**2+2*e/(.0022*.8)),
                        "all_mechanical_energy_to_bus_is_conservative_upper":True})
    energy = {"method":"Upper energy envelope. Brake/slow-decay dissipates winding energy locally, active reversal/coast diode conduction can return energy. Do not assume either zero regen or 100% measured regen.",
        "source_empty_mass_kg":empty,"wheel_inertia_each_kg_m2":jw,"rotor_inertia_manufacturer_value":None,
        "sensitivity_bounds_are_verified":False,"gravity_upper_assumes_body_com_can_descend_to_floor":True,"max_operating_speed_reference_m_s":.6,"hard_governed_speed_verified":False,
        "bus_capacitance_f_nominal":.0044,"capacitor_tolerance_fraction":.2,
        "both_caps_share_energy_is_guaranteed":False,"isolated_vm_asymmetric_regen_also_reported":True,
        "cap_headroom_14_6_to_16v_j_nominal":.5*.0044*(16**2-14.6**2),
        "shunt_3778_power_at16v_w_per_board":16**2/1.5,
        "shunt_3778_energy_guarantee_j":None,
        "converter_input_operating_max_v":18,"regen_can_reach_distribution_if_k1_closed":True,
        "bms_regen_acceptance_a_guaranteed":None,
        "brake_energy_release":"HOLD: no guaranteed pulse-SOA for3778 and no rotor inertia/regen acceptance bound; do not credit BMS as dump load",
        "cases":cases}
    # TPS259470 is evaluated as a protection path, not as a second DC/DC.
    # Worst-case input window must pass before releasing the whole power path.
    ov_min = 1.183*(1+32700*.999/(10000*1.001))
    ov_max = 1.223*(1+32700*1.001/(10000*.999))
    power = {"converter":"MeanWell SD-50A-5 retained", "converter_native_ovp_v":[5.75,6.75],
        "protection_candidate":"TI TPS259470LRPWR, input5.03V, independent Pi branch5A; sensor branch separate",
        "not_second_supply_topology":True,"sense_resistors_tolerance_fraction":.001,
        "ov_divider_top_bottom_ohm":[32700,10000],"ov_trip_static_min_v":ov_min,"ov_trip_static_max_v":ov_max,
        "uv_divider_top_bottom_ohm":[30900,10000],"uv_enable_nominal_v":1.2*(1+30900/10000),
        "uv_disable_nominal_v":1.09*(1+30900/10000),
        "r_on_max_ohm_over_temperature":.045,"pi_branch_at5a_drop_v_max":.225,
        "wire_connector_resistance_design_budget_ohm":.005,
        "pi_end_voltage_at5_03v_5a_worst_resistance_v":5.03-5*(.045+.005),
        "converter_ripple_spec_v_pp":.1,"converter_setpoint_calibration_error_budget_v":.01,
        "normal_input_peak_v":5.03+.01+.1/2,
        "normal_input_peak_below_min_ov_trip":5.03+.01+.1/2<ov_min,
        "protection_path_release":"HOLD: fails guaranteed no-nuisance-trip input window; steady voltage calculation alone does not qualify startup/inrush/UV transient. No automatic filter/threshold tuning.",
        "usb_supply":"GPIO primary feed is candidate only; never parallel USB-C primary supply; downstream external5V may backfeed Pi through data USB unless VBUS path qualified",
        "usb_pd_5a_source_negotiated":False,"pi5_usb_default_without_pd_a":.6,"pi5_usb_qualified_override_max_a":1.6,
        "usb_and_fan_shared":True,
        "usb_fan_budget_a":{"d435":.7,"a1":.6,"nucleo_vcp":.3,"active_cooler":.2},
        "usb_fan_sum_a":1.8,"usb_fan_budget_within1_6a":False,
        "usb_budget_boundary":"D4350.7A conservative envelope; A1 .6A and Nucleo .3A current budgets need startup measurement. Fan shares1.6A; existing1.6A USB sum leaves no fan margin.",
        "total5v_budget_a_conservative":6.8,"total5v_budget_w":34.68,
        "total5v_basis":"Existing Pi allocation5A plus USB1.6A plus fan.2A is conservative and may double-count part of Pi board total. Must measure board vs ports separately; never claim arithmetic proves boot.",
        "normal_measurements_before_pi":"Electronic load0→5A/USB enumeration simultaneous; Pi-end4.75..5.25V incl startup/dropout; OVP converter-fault injected into dummy load, reverse feed, fuse coordination, thermal envelope"}
    return driver, energy, power


def build_connections():
    """Known module terminals and own-design passives, with unresolved parts explicit."""
    parts = []
    def add(ref, value, pins, release="DESIGN_REVIEW", source="own design"):
        parts.append({"ref":ref,"value":value,"pins":{str(k):v for k,v in pins.items()},"release":release,"source":source})
    add("BAT1","Bioenno BLF1206A", {"+":"BAT+","-":"STAR_GND"},source="Bioenno product specification")
    add("F1","15A ATO0287015 fuse<100mm fromBAT+", {1:"BAT+",2:"FUSED_BAT"})
    add("S1","BlueSea6006 main disconnect", {"IN":"FUSED_BAT","OUT":"DISTRIBUTION+"},"HOLD_TERMINAL_DRAWING")
    add("F2","7.5A converter input", {1:"DISTRIBUTION+",2:"CONVERTER+"})
    add("PS1","MeanWell SD50A5", {"+VIN":"CONVERTER+","-VIN":"STAR_GND","FG":"CHASSIS","+VOUT":"RAW5V","-VOUT":"STAR_GND"},"HOLD_PROTECTION_INPUT_TRANSIENT")
    add("F3","5A Pi branch", {1:"RAW5V",2:"PI_EFUSE_IN"})
    add("U3","TPS259470LRPWR", {1:"PI_UV",2:"PI_OV",3:"PI_AUX_NC",4:"PI_EFUSE_FLT",5:"PI_EFUSE_IN",6:"PI5V",7:"PI_DVDT",8:"STAR_GND",9:"PI_ILM",10:"PI_TIMER_NC"},"HOLD_POWER_WINDOW", "TI TPS25947 RevC pin table")
    add("R31","30.9k0.1%", {1:"PI_EFUSE_IN",2:"PI_UV"})
    add("R32","10k0.1%", {1:"PI_UV",2:"STAR_GND"})
    add("R33","32.7k0.1%", {1:"PI_EFUSE_IN",2:"PI_OV"})
    add("R34","10k0.1%", {1:"PI_OV",2:"STAR_GND"})
    add("R35","665ohm0.1% ILIMapprox5A", {1:"PI_ILM",2:"STAR_GND"},"HOLD_CURRENT_WINDOW")
    add("C31","10nF50V dVdt", {1:"PI_DVDT",2:"STAR_GND"},"HOLD_STARTUP_SOA")
    add("C32","1uF25Vceramic input", {1:"PI_EFUSE_IN",2:"STAR_GND"})
    add("C33","470uF10V output", {1:"PI5V",2:"STAR_GND"},"HOLD_STARTUP_SOA")
    add("C34","1uF25Vceramic output", {1:"PI5V",2:"STAR_GND"})
    add("PI1","RaspberryPi5 4GB GPIO feed candidate", {2:"PI5V",4:"PI5V",6:"STAR_GND",9:"STAR_GND",14:"STAR_GND",20:"STAR_GND","USB_VBUS":"PI_USB_VBUS","USB3_DATA":"PI_USB3_DATA","USB2_A1":"PI_USB2_A1","USB2_MCU":"PI_USB2_MCU"},"HOLD_POWER_AND_USB_PATH")
    add("F4","2A sensors branch", {1:"RAW5V",2:"SENSOR5V"})
    add("USB1","D435 supplied USB3 cable; Pi USB3 downstream", {"VBUS":"PI_USB_VBUS","GND":"STAR_GND","DATA":"PI_USB3_DATA"},"HOLD_USB_PEAK_BUDGET")
    add("USB2","A1 factory USB adapter; Pi USB2 downstream", {"VBUS":"PI_USB_VBUS","GND":"STAR_GND","DATA":"PI_USB2_A1"},"HOLD_USB_PEAK_BUDGET")
    add("USB3","STLINK VCP USB no parallel Nucleo5V", {"VBUS":"PI_USB_VBUS","GND":"STAR_GND","DATA":"PI_USB2_MCU"},"HOLD_USB_PEAK_BUDGET")
    add("F5","7.5A motor branch", {1:"DISTRIBUTION+",2:"K1_SUPPLY"})
    add("K1","PanasonicCB1a12V NO main relay", {"CONTACT_IN":"K1_SUPPLY","CONTACT_OUT":"MOTOR+","COIL+":"K1_COIL+","COIL-":"STAR_GND"},"HOLD_SOCKET_AND_DC_INTERRUPT")
    add("F6","1A coils", {1:"DISTRIBUTION+",2:"ESTOP12_IN"})
    add("ES1","XB5AS8444 NC1", {"NC1_IN":"ESTOP12_IN","NC1_OUT":"RESET12"},"HOLD_TERMINAL_DRAWING")
    add("ES2","XB5AS8444 NC2", {"NC2_IN":"MCU3V3","NC2_OUT":"INTERLOCK"},"HOLD_TERMINAL_DRAWING")
    add("S2","XB5AA31 manual reset NO", {"NO_IN":"RESET12","NO_OUT":"K2_COIL+"},"HOLD_TERMINAL_DRAWING")
    add("K2","OmronMY2N-GS-R DC12/PYF08AE", {"COIL+":"K2_COIL+","COIL-":"STAR_GND","NO1_IN":"RESET12","NO1_OUT":"K2_COIL+","NO2_IN":"RESET12","NO2_OUT":"K1_COIL+"},"HOLD_SOCKET_TERMINAL_DRAWING")
    add("D1","1N4007 cathode+coil", {"K":"K1_COIL+","A":"STAR_GND"},"HOLD_DROPOUT_DELAY")
    add("D2","1N4007 cathode+coil", {"K":"K2_COIL+","A":"STAR_GND"},"HOLD_DROPOUT_DELAY")
    add("R1","10k interlock local pulldown", {1:"INTERLOCK",2:"STAR_GND"})
    add("U2","SN74LVC2G08DCTR", {1:"REQ_L",2:"INTERLOCK",3:"SLEEP_R",4:"STAR_GND",5:"REQ_R",6:"INTERLOCK",7:"SLEEP_L",8:"MCU3V3"},source="TI SCES198N DCT pin table")
    add("C2","100nF U2 bypass", {1:"MCU3V3",2:"STAR_GND"})
    add("MCU1","NUCLEOG474RE unchanged authority", {"CN10-25/PB10":"REQ_L","CN10-18/PB11":"REQ_R","CN10-23/PA8":"PWM_L","CN10-21/PA9":"PWM_R","CN7-34/PB0":"DIR_L","CN10-24/PB1":"DIR_R","CN10-4/PC6":"FLT_L","CN10-19/PC7":"FLT_R","CN7-38/PC0":"CS_L","CN7-36/PC1":"CS_R","CN10-2/PC8":"INTERLOCK","CN7-28/PA0":"ENC_L_A3","CN7-30/PA1":"ENC_L_B3","CN10-13/PA6":"ENC_R_A3","CN10-15/PA7":"ENC_R_B3","CN10-30/PB13":"SPI_SCK","CN10-28/PB14":"SPI_MISO","CN10-26/PB15":"SPI_MOSI","CN10-16/PB12":"SPI_CS","CN10-34/PC4":"IMU_DRDY","CN7-35/PC2":"BUS_ADC","3V3":"MCU3V3","GND":"STAR_GND"},source="existing pinout.md/STUM2505")
    add("U1","SN74LVC14AD encoder level translation", {1:"ENC_L_A5",2:"ENC_L_A3",3:"ENC_L_B5",4:"ENC_L_B3",5:"ENC_R_A5",6:"ENC_R_A3",7:"STAR_GND",8:"ENC_R_B3",9:"ENC_R_B5",10:"U1_5Y_NC",11:"STAR_GND",12:"U1_6Y_NC",13:"STAR_GND",14:"MCU3V3"},source="TI SN74LVC14A D package/previous pinout")
    add("C1","100nF U1 bypass", {1:"MCU3V3",2:"STAR_GND"})
    add("IMU1","Adafruit4438 LSM6DSOX SPI", {"VIN":"MCU3V3","GND":"STAR_GND","SCK":"SPI_SCK","SDO":"SPI_MISO","SDI":"SPI_MOSI","CS":"SPI_CS","INT1":"IMU_DRDY"},"HOLD_MOUNT_AXES_LATENCY", "existing pinout/Adafruit4438")
    add("R51","100k1%", {1:"MOTOR+",2:"BUS_DIVIDER"})
    add("R52","20k1%", {1:"BUS_DIVIDER",2:"STAR_GND"})
    add("R53","1k ADCseries", {1:"BUS_DIVIDER",2:"BUS_ADC"})
    add("C51","100nF ADCfilter", {1:"BUS_ADC",2:"STAR_GND"})
    for side in ("L","R"):
        add("U"+side,"Pololu4035 DRV8874 modified", {"VIN":"MOTOR+","VM":"VM_"+side,"GND":"STAR_GND","OUT1":"MOTOR_"+side+"_A","OUT2":"MOTOR_"+side+"_B","EN/IN1":"PWM_"+side,"PH/IN2":"DIR_"+side,"PMODE":"STAR_GND","SLEEP":"SLEEP_"+side,"FAULT":"FLT_"+side,"CS":"CS_"+side,"VREF":"VREF_"+side,"IMODE":"IMODE_"+side+"_NC"},"HOLD_MODIFIED_BOARD_ASSEMBLY", "Pololu0J1862 removeR2/R4 replaceR3")
        add("M"+side,"Pololu4753 50:1 DC motor", {"M+":"MOTOR_"+side+"_A","M-":"MOTOR_"+side+"_B","ENC_VCC":"SENSOR5V","ENC_GND":"STAR_GND","ENC_A":"ENC_"+side+"_A5","ENC_B":"ENC_"+side+"_B5"},"HOLD_MECHANICAL_AND_MOTOR_IDENTIFICATION")
        add("UR"+side,"REF3318AIDBZR", {1:"MCU3V3",2:"REF1V8_"+side,3:"STAR_GND"},source="TI SBOS392I DBZ pin table")
        add("RT"+side,"3.40k0.1%", {1:"REF1V8_"+side,2:"VREF_"+side})
        add("RB"+side,"10.0k0.1% local to driver", {1:"VREF_"+side,2:"STAR_GND"})
        add("RS"+side,"2.49k0.1% replaces carrierR3", {1:"CS_"+side,2:"STAR_GND"})
        add("RP"+side,"1k local SLEEP pulldown", {1:"SLEEP_"+side,2:"STAR_GND"})
        add("RE"+side,"10k local EN pulldown", {1:"PWM_"+side,2:"STAR_GND"})
        add("RD"+side,"10k local PH pulldown", {1:"DIR_"+side,2:"STAR_GND"})
        add("RQ"+side,"10k REQ pulldown atU2", {1:"REQ_"+side,2:"STAR_GND"})
        add("RF"+side,"10k nFAULT pullup atMCU", {1:"FLT_"+side,2:"MCU3V3"})
        add("CR"+side,"1uF REF output", {1:"REF1V8_"+side,2:"STAR_GND"})
        add("CI"+side,"100nF REF input", {1:"MCU3V3",2:"STAR_GND"})
        add("CB"+side,"2200uF35V FR capacitor", {"+":"VM_"+side,"-":"STAR_GND"})
        add("CC"+side,"100nF50V local bypass", {1:"VM_"+side,2:"STAR_GND"})
        add("SH"+side,"Pololu3778 at16V NOT RELEASED", {"+":"VM_"+side,"-":"STAR_GND"},"HOLD_NO_PULSE_SOA")
    return parts


def netlist(parts):
    nets = {}
    for part in parts:
        for pin, net in part["pins"].items():
            nets.setdefault(net, []).append((part["ref"], pin))
    write_json("connection_design.json", {"schema_version":1,"release":"HOLD_NOT_FOR_FABRICATION", "scope":"Power, interlock, motor channels, encoder translation, SPI IMU and USB connection-level design; no missing socket cavity is inferred", "parts":parts,"explicit_no_connect_nets":[n for n in nets if n.endswith("_NC")]})
    export = ET.Element("export", version="D")
    comps = ET.SubElement(export,"components")
    for part in parts:
        c = ET.SubElement(comps,"comp",ref=part["ref"])
        ET.SubElement(c,"value").text=part["value"]
        ET.SubElement(c,"description").text=part["release"]
    nodes = ET.SubElement(export,"nets")
    for code, (name, members) in enumerate(sorted(nets.items()), 1):
        n = ET.SubElement(nodes,"net",code=str(code),name=name)
        for ref,pin in members:
            ET.SubElement(n,"node",ref=ref,pin=pin)
    ET.indent(export)
    ET.ElementTree(export).write(OUT/"power_safety.net",encoding="utf-8",xml_declaration=True)
    write_csv("net_connections.csv", [{"net":net,"ref":ref,"pin_or_module_pad":pin} for net,members in sorted(nets.items()) for ref,pin in members])
    return nets


def schematic(parts):
    """Self-contained legacy Eeschema editable sheet + custom cache symbols.

    All custom symbols represent complete purchased modules or individual own
    parts. Labels connect pins electrically; no asserted PCB layout/ERC result.
    Pin names of modules are labels printed on manufacturer boards, not cavities.
    """
    lib=["EESchema-LIBRARY Version 2.4", "#encoding utf-8"]
    sch=["EESchema Schematic File Version 4", "LIBS:power_safety-cache", "EELAYER 29 0", "EELAYER END", "$Descr A0 46811 33110", "encoding utf-8", "Sheet 1 1", 'Title "CompanionBot electrical connection design / HOLD"', 'Date "2026-11-01"', 'Rev "closure-r1-unreleased"', 'Comp "CompanionBot"', 'Comment1 "NOT FOR FABRICATION: red HOLD list is authoritative in audit.md"', 'Comment2 "Editable own module symbols. Module pad names are not harness cavities."', "$EndDescr"]
    for i,p in enumerate(parts):
        x=2500+(i%8)*5500
        y=2100+(i//8)*3000
        name="CB_"+p["ref"]
        half=max(200,len(p["pins"])*60)
        lib += ["#", "# "+name, "#", f"DEF {name} {p['ref'][0]} 0 40 Y Y 1 F N",f'F0 "{p["ref"]}" 0 {half+200} 50 H V C CNN',f'F1 "{p["value"]}" 0 {half+100} 40 H V C CNN', "DRAW",f"S -600 {half} 600 {-half} 0 1 10 f"]
        for j,(pin,net) in enumerate(p["pins"].items()):
            py=(len(p["pins"])-1)*50-j*100
            # Board module pad labels can contain punctuation; cache pin names
            # use tilde instead of whitespace, as required by legacy format.
            pin=pin.replace(" ","~")
            lib.append(f"X {pin} {pin} -900 {py} 300 R 35 35 1 1 P")
        lib += ["ENDDRAW","ENDDEF"]
        val=p["value"].replace('"', "'")
        sch += ["$Comp",f"L power_safety-cache:{name} {p['ref']}","U 1 1 %08X"%(0x50000000+i),f"P {x} {y}",f'F 0 "{p["ref"]}" H {x} {y-half-200} 50 0000 C CNN',f'F 1 "{val}" H {x} {y-half-100} 35 0000 C CNN',f"\t1 {x} {y}","\t1 0 0 -1", "$EndComp"]
        for j,(pin,net) in enumerate(p["pins"].items()):
            py=y-((len(p["pins"])-1)*50-j*100)
            sch += ["Wire Wire Line",f"\t{x-1600} {py} {x-900} {py}",f"Text Label {x-1600} {py} 2 35 ~ 0",net]
        sch += [f"Text Notes {x-1800} {y+half+250} 0 35 ~ 0",p["release"]]
    lib += ["#","#End Library"]
    sch += ["$EndSCHEMATC"]
    (OUT/"power_safety-cache.lib").write_text("\n".join(lib)+"\n")
    (OUT/"power_safety.sch").write_text("\n".join(sch)+"\n")


def harness():
    rows=[]
    # Circuit numbering is explicitly our design assignment. Face view of
    # receptacle is independently reviewed against430250000-SD. Plug face is
    # still HOLD until original43020 drawing is available; never mirror by guess.
    schedules={
        "JEL":(6,["SENSOR5V","STAR_GND","ENC_L_A5","ENC_L_B5","NC","NC"]),
        "JER":(6,["SENSOR5V","STAR_GND","ENC_R_A5","ENC_R_B5","NC","NC"]),
        "JIM":(8,["MCU3V3","STAR_GND","PB13_SPI2_SCK","PB14_SPI2_MISO","PB15_SPI2_MOSI","PB12_CS","PC4_INT1","NC"]),
        "JDL":(10,["PWM_L","DIR_L","SLEEP_L","FLT_L","CS_L","STAR_GND","MCU3V3","NC","NC","NC"]),
        "JDR":(10,["PWM_R","DIR_R","SLEEP_R","FLT_R","CS_R","STAR_GND","MCU3V3","NC","NC","NC"])}
    for label,(count,signals) in schedules.items():
        for pin,signal in enumerate(signals,1):
            rows.append({"connector":label,"circuit_design_number":pin,"signal":signal,"receptacle":"43025-%02d00"%count,"socket_terminal":"43030-0007","plug":"43020-%02d00"%count,"pin_terminal":"43031-0007","wire":"24AWG stranded copper 0.20mm2; insulation OD1.42..1.85mm","strip_mm":"2.54..2.92","tool":"Molex63819-0000 nest22-24","conductor_crimp_height_mm_reference":"0.83..0.93","conductor_crimp_width_mm_reference":"1.40","pull_force_min_n":22.2,"manufacturing_release":"HOLD: plug43020 mating-face/terminal orientation drawing pending; no mirrored face assumption; unused NC cavity empty","length_mm":"HOLD: route CAD/strain relief measurement; SPI<=150mm"})
    write_csv("connector_cavity_terminal_crimp.csv",rows)
    write_csv("power_connector_schedule.csv", [{"connector":name,"housing":"AndersonstandardPP15/45 red1327 + black1327G6;1330G4 is assembled blackconnector not barehousing","contact":"1331 silver12..16AWG","wire_awg":16,"crimp_tool":"Anderson1309G2 or1309G8 perCAT-PPMP","cavity":"single pole each; paired polarity key arrangement design drawing HOLD","endpoint":ep,"release":"HOLD: battery factory PP interface key/relay socket lug lengths and route not released"} for name,ep in [("JBAT","battery to main fuse"),("JMB","motorbus"),("JPS","converter input"),("JML","left motor"),("JMR","right motor")]])


def truth():
    cases=[
        ("normal, locally armed, valid reference","1","1","1","drive; PWM0 brake","MCU remains sole control authority"),
        ("MCU reset","0 via10k","may1","0","Hi-Z after driver sleep propagation","No software action needed; local pulls fitted"),
        ("3.3V completely absent; battery remains","Hi-Z","0","0 by1k+internalPD","Hi-Z; rotor can diode-feed VM","U2 Ioff is high impedance, never active low; external pulls essential"),
        ("3.3V brownout/ramp below logic operating minimum","unknown","unknown","unknown until pulls dominate","HOLD supply-ramp/BOR ordering; can glitch","U2 spec atVCC0 or>=1.65V doesnotprove intermediate supply behavior; noBOR option-byte evidence"),
        ("Pi power lost and MCU loses its USB5V supply","0/Hi-Z","0","0 bylocalpulls","Hi-Z; no balance torque","Normal candidate Nucleo isPiUSB-powered. No independentMCU power invented."),
        ("Pi tasks lost while MCU3.3V remains powered","maystay1","1","maystay1","originalMCU BRAKING thenSAFE_HOLD cankeep balancing","hard_disarmed ismotionresume barrier, notphysical-output disable; no fakeheartbeat"),
        ("UART disconnected with MCU powered","maystay1","1","maystay1","originalMCU BRAKING thenSAFE_HOLD cankeep balancing","No timeoutincrease; linkloss doesnot itselfopenrelay orforceSLP0"),
        ("E-stop pressed","any","0","0","sleep and mainrelay opens after dropout","Clamp/cap remain driver side; no balance torque => body falls"),
        ("E-stop released without manual reset/physical arm","0 under safety latch","1","0","Hi-Z","relay selfhold reset and local arm separate permissions"),
        ("REQ wire broken before U2","0 via10k","1","0","Hi-Z","pulldown must be at receiver U2"),
        ("SLEEP wire broken at driver","any","1","0 driver-local","Hi-Z","receiver-local1k pulldown not only U2-side"),
        ("PWM wire broken at driver","1","1","1","EN pulled0 -> brake","No claim that brake preserves upright balance"),
        ("DIR wire broken at driver","1","1","1","PH pulled0 -> one direction while PWM high","Direction break is not diagnosed; reverse impulse possible; not all-single-fault safe"),
        ("nFAULT wire broken","1","1","1 unless another fault detected","hardware OCP/TSD still local; MCU sees pulled-high healthy","not detected by open-drain one-wire fault path"),
        ("CS wire broken","1","1","1 unless firmware diagnostic catches","HW regulation remains local ifR3 stays on board","ADC current validity cannot be assumed; no motor protection dependency on wire"),
        ("interlock wire broken to U2","any","0 via10k","0","Hi-Z","receiver-local pull; PC8 branch break separately forces software fault"),
        ("signal-ground wire broken, power return remains","unknown","unknown","unknown","ground shifts/backfeed possible","HOLD EMC/backfeed; logic pins are not isolation"),
        ("driver power return broken","unknown","unknown","unknown","backfeed through logic/diodes possible","HOLD; no claim of benign open circuit"),
        ("VREF top feed open afterR2 removed","any","any","any","VREF local10k pulls0 -> no intentional drive current","Regulation/comparator behavior at0V and motor backdrive requires fixture confirmation"),
    ]
    write_csv("safety_truth_table.csv",[{"driver_profile":"DRV8874 modified candidate; G2 remains unqualified","condition":a,"mcu_request":b,"interlock":c,"driver_sleep":d,"expected_output":e,"boundary":f,"evidence_kind":"datasheet+source reasoning; not hardware tested"} for a,b,c,d,e,f in cases])


def verify(parts,nets):
    pins={(p["ref"],pin):net for p in parts for pin,net in p["pins"].items()}
    xml=ET.parse(OUT/"power_safety.net")
    read={(node.attrib["ref"],node.attrib["pin"]):net.attrib["name"] for net in xml.findall("./nets/net") for node in net.findall("node")}
    assert read==pins
    assert len({p["ref"] for p in parts})==len(parts)
    assert next(p for p in parts if p["ref"]=="U2")["pins"]["7"]=="SLEEP_L"
    assert all(next(p for p in parts if p["ref"]=="U"+side)["pins"]["PMODE"]=="STAR_GND" for side in ("L","R"))
    # Connectivity check only. This is not KiCad ERC or electrical simulation.
    report={"status":"PASS_ARTIFACT_CONSISTENCY_ONLY","components":len(parts),"nets":len(nets),"pins":len(pins),"xml_roundtrip_matches_json":True,"schematic_component_count":(OUT/"power_safety.sch").read_text().count("$Comp\n"),"kicad_import_or_erc_executed":False,"circuit_simulation_executed":False,"physical_measurements":False,"procurement_release":"HOLD"}
    assert report["schematic_component_count"]==len(parts)
    write_json("verification.json",report)


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    p=json.loads(CANON.read_text())
    driver,energy,power=calculate(p)
    write_json("candidate_parameters.json", {"schema_version":1,"generated_from":str(CANON.relative_to(ROOT)),"source_sha256":hashlib.sha256(CANON.read_bytes()).hexdigest(),"driver":driver,"power":power,"production_default_unchanged":True})
    write_json("braking_energy.json",energy)
    parts=build_connections()
    nets=netlist(parts)
    schematic(parts)
    harness()
    truth()
    verify(parts,nets)
    write_csv("BOM_delta.csv",[
        {"id":"M02","action":"candidate_replace","part":"2xPololu4035 DRV8874","qualification":"HOLD modifiedcarrier1.1988Atrip; no procurement authorization","source":"https://www.pololu.com/product/4035"},
        {"id":"I06","action":"candidate_add","part":"2xTI REF3318AIDBZR","qualification":"HOLD assembly/fault/inrush review","source":"https://www.ti.com/product/REF33"},
        {"id":"I07","action":"candidate_add","part":"2each3.40k/10k/2.49k0.1% resistors;1uF100nF localbypass","qualification":"exact resistorordercodes/BOM quote pending;not family substitutes","source":"own circuit;TIREF33/DRV8874"},
        {"id":"P14","action":"reviewed_not_released","part":"TPS259470LRPWR+divider/protectionpassives","qualification":"REJECT_AS_RELEASED: guaranteed ripple/OV/inrush window unclosed; keepBOM HOLD","source":"https://www.ti.com/product/TPS25947"},
        {"id":"P04","action":"retain_HOLD","part":"2xPololu3778","qualification":"no guaranteed pulseSOA; cannot be sole approvedbraking absorber","source":"https://www.pololu.com/product/3778"},
        {"id":"W01","action":"clarify_bare_parts_vs_assembled_kit","part":"5matedpairs=10xred1327+10xblack1327G6+20x1331 contacts;1309G2or1309G8tool","qualification":"HOLD actualbatteryconnector key/route;1330G4assembledblack mustnotdoublecountcontact","source":"AndersonDS-PP1545/CAT-PPMP"},
        {"id":"W02","action":"specify_subparts","part":"430250600x2/430200600x2;430250800x1/430200800x1;430251000x2/430201000x2;430300007/430310007x29eachplusspares;638190000tool","qualification":"HOLD plugface and actualwireOD/route;socket strip/pull specification read","source":"Molex430250000-SD;ATS638190000-G"}
    ])
    write_json("artifact_release_manifest.json",{"overall":"HOLD","manufacturing_released":False,"driver_candidate":"component-level hardware current regulation has published tolerance; board assembly and dynamic/thermal checks pending","power_protection":"HOLD: quantitative input window failure","regen":"HOLD: no3778pulseSOA/rotor/BMS bound","harness":"HOLD: plugface/route/socket terminal drawings","schematic":"editable connection-level KiCad legacy with cached symbols; not verified by KiCad import/ERC or complete PCB/layout","all_single_signal_breaks_safe":False,"HARDWARE_VERIFIED":False})
    print(json.dumps({"output":str(OUT.relative_to(ROOT)),"trip_a":[driver["hardware_trip_static_min_a"],driver["hardware_trip_static_max_a"]],"regen_case_count":len(energy["cases"]),"release":"HOLD"}))


if __name__=="__main__":
    main()
