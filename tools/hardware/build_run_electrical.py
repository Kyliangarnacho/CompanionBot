#!/usr/bin/env python3
"""Generate current module/pad wiring using existing connection exporter.
Does not rerun historical energy/dynamics campaigns or overwrite their evidence.
"""
from pathlib import Path
import hashlib, json
import closure_electrical as old
ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'models/minisegway/v1_hardware/build_run/electrical'
def main():
 OUT.mkdir(parents=True,exist_ok=True);old.OUT=OUT
 parts=old.build_connections()
 mcu=next(p for p in parts if p['ref']=='MCU1')
 mcu['pins']['CN10-1/PC9']='MAINTENANCE_BOOT'
 parts.extend([
  dict(ref='JM1',value='removable keyed maintenance jumper; fit only with wheels suspended and motor supply disconnected',pins={'1':'MCU3V3','2':'MAINTENANCE_BOOT'},release='MAINTENANCE_ONLY_NOT_AGENT_CONTROL',source='own guarded maintenance entry'),
  dict(ref='RM1',value='10k receiver-local PC9 pulldown',pins={'1':'MAINTENANCE_BOOT','2':'STAR_GND'},release='DESIGN_REVIEW',source='own design')])
 nets=old.netlist(parts);old.schematic(parts);old.harness();old.truth();old.verify(parts,nets)
 # Pad-to-pad list is the authority for a preliminary loom. Connector logical
 # numbers must be confirmed against the actual keyed shell, never mirrored.
 old.write_csv('mcu_driver_wiring.csv',[dict(wheel=s,signal=signal,mcu_pin=pin,module_pad=pad,wire='24AWG twisted signal/ground',condition=cond) for s,pwm,ph,en,flt,cs in [('left','PA8/TIM1_CH1','PB0','PB10','PC6','PC0/ADC1_IN6'),('right','PA9/TIM1_CH2','PB1','PB11','PC7','PC1/ADC1_IN7')] for signal,pin,pad,cond in [('PWM',pwm,'EN/IN1','20kHz;local10k GND;zero at boot'),('direction',ph,'PH/IN2','local10k GND;polarity calibration'),('enable',en,'U2 AND→SLEEP','receiver-local1k GND;independent E-stop interlock'),('fault',flt,'FAULT','open drain;10k3.3V at MCU;open wire undetected'),('current magnitude',cs,'CS/IPROPI','gain1.1205V/A offset0;drive-window validity;not actualNm')]])
 old.write_json('release_status.json',dict(configuration_id='v1-build-run-r1',driver='Pololu4035 DRV8874 modified per driver_configuration.md',firmware_profile_selected=True,physical_output_authorized=False,procurement_release='HOLD',critical_open_items=[dict(id='PI_5V_WINDOW',component='SD-50A-5 + TPS259470L candidate',issue='5.09V normal input peak exceeds5.04368V minimumOV trip; worst5A output4.78V; previous candidate rejected',required='protected5V module or revised guaranteed circuit within4.75..5.25V at Pi incl startup/OV/reverse; dummy-load qualification before Pi'),dict(id='REGEN_SOA',component='Pololu3778 1.5ohm15W x2',issue='no guaranteed pulse SOA for~171W at16V; battery full-charge absorption unknown',required='manufacturer allowable pulse/energy/repetition envelope or rated absorber; do not connect motors pending approval'),dict(id='DRV_PROTECTION',component='modified4035+REF3318',issue='static trip1.11854..1.28939A is not dynamic peak or winding thermal qualification',required='verify removal/mode/refs first, limited inductive dummy-load peak/thermal test; then guarded motor test'),dict(id='USB_FAN_BUDGET',component='Pi5 USB+activecooler/D435/A1/Nucleo',issue='existing1.8A exceeds1.6A sharedUSB/fan budget',required='qualified separately powered nonbackfeeding USBhub or documented revised budget including startup; no simple GPIO current override'),dict(id='LOOM_TERMINATION',component='43020 plug/keyed shells and relay sockets',issue='actual shell matingface,relay socket terminal and finished cable routes not qualified',required='continuity against net_connections.csv and actual OEM terminal drawing before any power')]))
 old.write_json('artifact_sha256.json',{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(OUT.iterdir()) if p.is_file() and p.name!='artifact_sha256.json'})
 print(json.dumps(dict(parts=len(parts),nets=len(nets),configuration='v1-build-run-r1',release='HOLD')))
if __name__=='__main__':main()
