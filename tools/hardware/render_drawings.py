"""Generate review drawings from the canonical hardware budget; no CAD import.

Geometry dimensions are real selected-device envelopes. Holes, connectors and
load ratings explicitly remain HOLD where supplier/interface evidence is absent.
These sheets are not fabrication drawings or electrical safety certification.
"""
from __future__ import annotations
import argparse,hashlib,json
from pathlib import Path
from xml.sax.saxutils import escape
ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'models/minisegway/v1_hardware'
CHECK=False
class Sheet:
 def __init__(self,title,sha,w=1600,h=1350):
  self.s=[f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}"><title>{escape(title)}</title><metadata>hardware_parameters.json SHA256 {sha}</metadata><defs><marker id="arrow" markerWidth="6" markerHeight="6" refX="3" refY="3" orient="auto"><path d="M6,0L0,3L6,6" fill="none" stroke="#333"/></marker></defs><rect width="100%" height="100%" fill="white"/><g font-family="Arial, sans-serif" fill="#15202b">']
  self.text(30,35,title,24);self.text(30,60,'DESIGN HOLD / NOT FOR FABRICATION OR LIVE WIRING. Dimensions in mm; nominal mounting locations.',15,'#a00');self.text(30,83,'Source SHA256: '+sha,12)
 def text(self,x,y,t,size=13,color='#15202b'):
  self.s.append(f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}" fill="{color}">{escape(str(t))}</text>')
 def rect(self,x,y,w,h,color='#e7eef8',stroke='#385373',dash=False):
  self.s.append(f'<rect x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}" fill="{color}" fill-opacity=".8" stroke="{stroke}" stroke-width="1.2"'+(' stroke-dasharray="5,4"' if dash else '')+'/>')
 def line(self,x,y,xx,yy,color='#333',dash=False):
  self.s.append(f'<line x1="{x:.2f}" y1="{y:.2f}" x2="{xx:.2f}" y2="{yy:.2f}" stroke="{color}" stroke-width="1.4"'+(' stroke-dasharray="5,4"' if dash else '')+'/>')
 def dim(self,x,y,xx,yy,label):
  self.s.append(f'<line x1="{x}" y1="{y}" x2="{xx}" y2="{yy}" stroke="#333" marker-start="url(#arrow)" marker-end="url(#arrow)"/>');self.text((x+xx)/2+4,(y+yy)/2-6,label,12)
 def circle(self,x,y,r,color='#ddd'):
  self.s.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{r:.2f}" fill="{color}" fill-opacity=".55" stroke="#333"/>')
 def write(self,path):
  content=''.join(self.s)+'</g></svg>\n'
  if CHECK:
   if not path.exists() or path.read_text()!=content:raise SystemExit('Drawing differs from source: '+str(path))
  else:path.write_text(content)

def assembly(p,sha):
 s=Sheet('CompanionBot V1 RC0 — dimensioned envelope / mounting review',sha)
 by={c['name']:c for c in p['components']};scale=1.65
 labels={'motor_left':'37D left','motor_right':'37D right','battery':'BLF-1206A','dc_converter':'SD-50A-5','pi5_and_cooler':'Pi5 + cooler','nucleo_g474re':'NUCLEO-G474RE','lsm6dsox_breakout':'LSM6DSOX','drivers_and_shunt':'G2 x2 + shunt','contactors_estop_fuses':'Relays / E-stop / fuses'}
 panels=[(35,125,'A. Axle / base top view (x forward right; +y left up)',['motor_left','motor_right','lsm6dsox_breakout']),
 (825,125,'B. Power shelf top view, plate center z=45',['battery','dc_converter']),
 (35,555,'C. Electronics shelf top view, plate center z=130',['pi5_and_cooler','nucleo_g474re','drivers_and_shunt','contactors_estop_fuses'])]
 for ox,oy,title,names in panels:
  s.text(ox,oy,title,17);cx=ox+280;cy=oy+210
  s.rect(cx-140*scale,cy-95*scale,280*scale,190*scale,'#f3f3f3','#555')
  s.line(cx-150*scale,cy,cx+150*scale,cy,'#aaa',True);s.line(cx,cy-110*scale,cx,cy+110*scale,'#aaa',True)
  for name in names:
   c=by[name];x,y,z=[v*1000 for v in c['center_xyz_m']];dx,dy,dz=[v*1000 for v in c['envelope_xyz_m']]
   s.rect(cx+(x-dx/2)*scale,cy-(y+dy/2)*scale,dx*scale,dy*scale,'#e5f1e9' if name=='lsm6dsox_breakout' else '#e7eef8')
   s.text(cx+(x-dx/2)*scale+3,cy-y*scale-2,labels[name],11)
   s.text(cx+(x-dx/2)*scale+3,cy-y*scale+12,f'{dx:g} x {dy:g}; ({x:g},{y:g})',10)
  s.dim(cx-140*scale,cy+115*scale,cx+140*scale,cy+115*scale,'280')
  s.dim(cx+160*scale,cy-95*scale,cx+160*scale,cy+95*scale,'190')
  if names[0]=='motor_left':
   for yy in [-110,110]:s.rect(cx-45*scale,cy-(yy+5)*scale,90*scale,10*scale,'#555','#333')
   s.dim(cx-165*scale,cy-110*scale,cx-165*scale,cy+110*scale,'track 220')
   s.text(ox,oy+415,'Wheel: 90 x 10; output face y=+/-95; 6mm D-shaft extends16.',12)
  elif names[0]=='battery':s.text(ox,oy+415,'Battery/converter x clearance7.5. Cable bends and terminal cover not certified.',12)
  else:s.text(ox,oy+415,'Nucleo/relay/driver envelopes are budget lumps. Hole and carrier layout HOLD.',12)
 # Side view; correct support geometry and actual shell clearances.
 ox,oy=825,555;s.text(ox,oy,'D. Side view — body x/z, floor z=-45',17);cx=ox+280;floor=oy+590
 sx=1.65;sz=1.35
 X=lambda x:cx+x*1000*sx
 Z=lambda z:floor-(z+.045)*1000*sz
 for name in ['base_plate','power_shelf','electronics_plate','tray_plate']:
  c=by[name];x,y,z=c['center_xyz_m'];dx,dy,dz=c['envelope_xyz_m'];s.rect(X(x-dx/2),Z(z+dz/2),dx*1000*sx,dz*1000*sz,'#777','#333');s.text(X(.145),Z(z),f'z={z*1000:g}',11)
 for name in ['battery','dc_converter','pi5_and_cooler','lsm6dsox_breakout','d435_and_mount','rplidar_a1','lidar_mast_vertical','lidar_mast_arm']:
  c=by[name];x,y,z=c['center_xyz_m'];dx,dy,dz=c['envelope_xyz_m'];s.rect(X(x-dx/2),Z(z+dz/2),dx*1000*sx,dz*1000*sz,'#e5f1e9' if 'mast' in name else '#dfeaf5');s.text(X(x-dx/2)+3,Z(z),name.replace('_',' '),10)
 s.circle(X(0),Z(0),45*sz,'#aaa');s.line(X(-.18),Z(-.045),X(.18),Z(-.045),'#222')
 s.line(X(-.16),Z(.365),X(.16),Z(.365),'#d55',True);s.text(X(-.15),Z(.365)-6,'Nominal scan plane z365 — actual optical height to verify',11,'#a00')
 s.rect(X(-.06),Z(.3115),.12*1000*sx,.08*1000*sz,'#fff0cc','#a80',True);s.text(X(-.055),Z(.28),'0.25kg payload envelope',11)
 s.dim(X(-.17),Z(-.045),X(-.17),Z(.385),'overall nominal430')
 s.text(825,1185,'Mast: rear x=-110; tube20x20x1, L93.5; arm130x60x2.',12)
 s.text(825,1205,'IMU center z20, rigid mount41.5 above baseplate center; SPI route ~145.',12)
 s.text(35,1060,'Verified interfaces / missing release evidence',18)
 notes=['37D/#1995 bracket: supplier drawing0J653; 3xM3 base holes14.8 spacing.',
 '#1999 hub:6mm bore;6xM3 wheel holes;90x10 #1435 compatibility stated by Pololu.',
 'Each custom plate280x190x3. Axle-to-bracket stack and mounting holes NOT released.',
 'Wheel bearing radial load / tire rating missing: CAD envelopes cannot certify strength.',
 'D435:90x25x25 body, 1/4-20 mount; A1 shell98.5x98.5x60 conservative envelope.',
 'CoM and inertia are mass-budget estimates, not measured CAD. No gain qualification.',
 'No third-party CAD mesh is copied here. Supplier references are in hardware_design.md.']
 for i,n in enumerate(notes):s.text(35,1090+i*23,n,13)
 s.write(OUT/'assembly_layout.svg')

def electrical(p,sha):
 s=Sheet('CompanionBot V1 RC0 — power / interlock / board signal wiring',sha,w=1600,h=1350)
 def box(x,y,w,h,title,lines,fill='#eef3fa'):
  s.rect(x,y,w,h,fill);s.text(x+10,y+23,title,16)
  for i,t in enumerate(lines):s.text(x+10,y+47+19*i,t,12)
 def wire(points,label,x,y,color='#ad2929'):
  for a,b in zip(points,points[1:]):s.line(*a,*b,color)
  s.text(x,y,label,12,color)
 box(35,125,220,130,'BAT1 BLF-1206A',['12V6Ah LiFePO4 PCM','12A continuous;24A2s','14.6V fully charged','PP30 polarized pair'])
 box(300,125,280,130,'F1 + S1 + distribution',['F1 15A within100mm ofBAT+','BlueSea6006 master','BAT- star: motor + logic returns','16AWG paired high-current loom'])
 wire([(255,170),(300,170)],'BAT+',263,160)
 box(640,125,265,150,'Logic branch',['F2 7.5A -> SD-50A-5','9.2..18V input, output5.10V','Dummy-load/OVP validation HOLD','F3 5A Pi5;F4 2A sensors','No parallel USB-C supply'])
 wire([(580,170),(640,170)],'12V',594,160)
 box(960,125,255,150,'5V loads',['Pi5 GPIO2/4 + GND (fused)','D435 directUSB3 / A1 USB2','Nucleo via STLINKUSB only','IMU + buffers: Nucleo3.3V','USB aggregate <=1.6A: verify'])
 wire([(905,180),(960,180)],'5.10V',910,166)
 box(300,330,280,150,'Motor branch / K1',['F5 7.5A -> K1 NO main contact','PanasonicCB1a-12V','NO contact opens on E-stop','Coil power requires manual reset','Opening response / weld test HOLD'])
 wire([(440,255),(440,330)],'12V',450,295)
 box(640,330,265,150,'Switched motor bus',['Motorbus downsteam ofK1','2xShunt#3778, eachset16.0V','2200uF35V at each G2 VM/GND','One shunt perdriver VM node*','Brief pulse only; regen HOLD'])
 wire([(580,400),(640,400)],'SW_VM',590,389)
 box(960,330,255,150,'Left / right G2#2992',['VIN <- switched motor bus','OUTA/OUTB -> individual PP30','PWM20kHz, DIR, gatedSLP','FLT pullup3.3V;CS toADC','VREF10k provisional ~3A HOLD'])
 wire([(905,400),(960,400)],'16AWG',910,389)
 box(1260,330,285,150,'2xPololu37D#4753',['12V,50:1;5.5A stall each','64motor counts already x4','3200counts per output rev','Motor wires separate fromencoder','Default motor outputs inhibited'])
 wire([(1215,400),(1260,400)],'PP30',1220,389)
 s.text(35,515,'*G2 VM is after reverse protection. Each shunt connects to its own VM/GND; do NOT parallel VM outputs. Pulse energy/relay opening still require bench verification.',13,'#a00')
 box(35,565,500,180,'Hardwired reset / E-stop coils',['12V -> F6 1A -> E-stopNC1 -> (RESET NO || K2 NO1) -> K2coil -> starGND','K2 NO2 switches K1coil. K2 MY2N-GS-R DC12 / PYF08A-E.','Diode across each coil: cathode to coil+. Drop-out delay must be measured.','Power-on / E-stop release never reenergizes K1 without RESET.','RESET only restores bus: firmware physical arm remains separate.','Relay socket terminal numbers / contact opening capability: HOLD.'])
 box(585,565,630,180,'Hardware SLP interlock (3.3V only)',['3.3V -> E-stopNC2 -> INTERLOCK;10k pulldown toGND;INTERLOCK -> PC8','U2 SN74LVC2G08DCTR,3.3V;100nF bypass;SM8adapter (notSOIC14).','U2:pin8VCC,4GND;1A=pin1 leftPB10;1B=pin2 INTERLOCK;1Y=pin7 ->leftSLP','U2:2A=pin5 rightPB11;2B=pin6 INTERLOCK;2Y=pin3 ->rightSLP','1k pulldown at each SLP;10k pulldown on PB10/PB11 gate inputs.','Ioff means outputHiZ when3.3Voff: verify actual SLP staysLOW against driver pullup.'])
 box(1260,565,285,180,'Software stop vs E-stop',['STOP may still produce torque','to maintain balance.','E-stop cuts driver energy;','robot can fall immediately.','Catch stand + clear fall space','required before motor power.'],'#fff0cc')
 box(35,800,500,260,'MCU peripheral nets (physical Morpho pins: pinout.md)',['USART2 PA2/PA3 <->STLINKVCP,9216008N1;no secondUARTowner','SPI2 PB13SCK/PB14MISO/PB15MOSI;PB12CS;PC4IMUINT1','LSM6DSOX3.3V/GND, INT1 digital;SPI routed short away frommotors','TIM2PA0/PA1 leftA/B;TIM3PA6/PA7 rightA/B','Encoder5V A/B -> SN74LVC14AD@3.3V ->TIM;invert BOTH channels','TIM1PA8/PA9 PWM;PB0/PB1DIR;PB10/PB11SLP-enable inputs','PC6/PC7FLT open-drain pullup10k;PC8INTERLOCK;PC13B1physicalarm','PC0/PC1CS diagnostics;PC2busADC:100k/20k divider+100nF','ADCreference3.3V is candidate, measured calibration required.','Motor/encoder signs are separate measured parameters; do not alter LQR signs.'])
 box(585,800,630,260,'Harness / termination release boundary',['PP30 16AWG for battery, converter, motorbus and eachmotor; no Dupont power.','SignalMicroFit3.0 family:6pinencoder x2;8pinIMU;10pindriverlogic x2.','Use actual43025receptacle/43020plug and matching43030/43031 contacts.','24AWG signals; do not put16AWG into24AWG signalcrimps.','Logicalnetlist.csv lists net endpoints; cavity numbering/crimp drawings remain HOLD.','Never infer a mating-face pin number from a wire-side drawing.','3.3V G2 output is NOT tied to Nucleo/Pi external3.3V rail.','CS:50mVoffset+40mV/A,drive-window indication only;NO capacitor onCS.','Unused Schmitt inputs toGND;all boards decoupled;short SPI/pairedencoderreturn.','Encoder and IMU returns meet logicstar; motor current does not traverse USBshield.'])
 s.text(35,1105,'Not a safety-rated circuit: remaining procurement blocks include low-current chopping tolerance, relay interruption/weld monitoring,',15,'#a00')
 s.text(35,1130,'Pi GPIO overvoltage/transient protection, exact connector cavities, shunt pulse energy and power-off SLP state. No hardware evidence exists.',15,'#a00')
 s.text(35,1170,'Schematic records only selected components and actual firmware nets. K1 is not a software motion authority and does not create auto-arm.',14)
 s.text(35,1200,'Source facts: Pololu#2992/#3778 manuals;TI SN74LVC2G08 and SN74LVC14A datasheets;ST NucleoUM2505. See upstream_decisions.md.',13)
 s.write(OUT/'electrical_wiring.svg')

def main():
 global CHECK
 c=argparse.ArgumentParser(description=__doc__);c.add_argument('--check',action='store_true');a=c.parse_args();CHECK=a.check;path=OUT/'hardware_parameters.json';raw=path.read_bytes();p=json.loads(raw);sha=hashlib.sha256(raw).hexdigest();assembly(p,sha);electrical(p,sha);print(('Checked' if CHECK else 'Wrote')+' two review SVGs from '+sha)
if __name__=='__main__':main()
