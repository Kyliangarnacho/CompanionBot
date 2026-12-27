"""Explicit module-to-Morpho and power wiring; diagrams are own SVG, not screenshots."""
from pathlib import Path
import csv,json,xml.etree.ElementTree as ET
from html import escape
O=Path(__file__).resolve().parent
rows=[]
def add(scope,src,pad,dst,to,header='',wire='24AWG signal',note=''):
 rows.append(dict(scope=scope,from_module=src,from_pad=pad,to_module=dst,to_pad=to,nucleo_header=header,wire=wire,assembly_note=note))
add('A+B','2S protected battery','P+ / discharge+','F1 main fuse','5A DC input',wire='18AWG red',note='BMS common charge/discharge port; fuse close to battery; never substitute3S')
add('A+B','F1 main fuse','output','S1 main switch','common',wire='18AWG red')
add('A+B','S1 main switch','RUN output','motor branch fuse F3','2A DC input',wire='18AWG red')
add('A+B','F3 motor fuse','output','DRV8833 module','VCC',wire='20AWG red',note='2S6.4..8.4V only, module max10V; VM is not logic3.3V')
add('A+B','S1 main switch','RUN output','5V5A DC-DC','IN+',wire='18AWG red')
add('A+B','battery','P- / discharge-','star ground','GND',wire='18AWG black',note='One common reference; motor return goes directly here, not through MCU ground')
for module,pad in [('DRV8833 module','GND'),('5V5A DC-DC','IN-'),('5V5A DC-DC','OUT-')]:add('A+B','star ground','GND',module,pad,wire='20AWG black')
add('A+B','DRV8833 module','VCC','C1 low-ESR capacitor','2200uF16V +',wire='20AWG red',note='Directly at driver; observe polarity; not on far side of a disconnect diode')
add('A+B','C1 low-ESR capacitor','-','star ground','GND',wire='20AWG black')
add('A+B','DRV8833 module','VCC','Rbleed','10k0.25W end1',wire='24AWG',note='Rbleed end2 GND; wait2min and measure before touching after switchOFF')
add('A','5V5A DC-DC','OUT+ fixed5V','F2 logic fuse','4A DC input',wire='2x20AWG red')
add('A','F2 logic fuse','output','Pi5 2x20 terminal cap','physical pins2 AND4 (+5V)',wire='2x20AWG red',note='Keyed/screwed terminal cap; do not power USB-C simultaneously')
add('A','DC-DC OUT- / star','GND','Pi5 2x20 terminal cap','physical pins6 AND9 (GND)',wire='2x20AWG black')
add('A','Pi5','USB-A data port','NUCLEO-G474RE','CN1 ST-LINK USB',wire='USB-A to micro-B data cable',note='9216008N1 VCP; JP5[1-2], no second E5V supply')
add('A','Pi5','dedicated FAN connector','SC1148','factory4pin fan plug',wire='supplied cable',note='Do not shift plug onto GPIO')
add('B only','DC-DC','OUT+ through1A logic fuse','NUCLEO-G474RE','E5V','CN7-6','22AWG red','JP5[5-6] only; JP6 ON; Pi/USB host supply absent during movement')
add('B only','DC-DC','OUT-','NUCLEO-G474RE','GND','CN7-8','22AWG black')
for source,pad,pin,head in [('3V3','VCC','3V3','CN7-16'),('GND','GND','GND','CN10-9')]:
 add('A+B','NUCLEO-G474RE',source,'GY-521 MPU6050',pad,head,note='Module supply3.3V; verify actual chip rail and pullup voltage before first read')
for pad,pin,head in [('SCL','PB8 I2C1 AF4','CN10-3'),('SDA','PB9 I2C1 AF4','CN10-5'),('INT','PC4 EXTI4','CN10-34')]:
 add('A+B','GY-521 MPU6050',pad,'NUCLEO-G474RE',pin,head,note='I2C400kHz, short<100mm; SCL/SDA each2.2k pullup3.3V; INT pushpull DRDY; SB33ON/JP7OFF')
add('A+B','GY-521 MPU6050','AD0','star ground','GND',note='7bit I2C0x68; XDA/XCL unconnected; no SPI')
for s,pins,heads,out in [('left',['PA0 TIM2_CH1 AF1','PA1 TIM2_CH2 AF1'],['CN7-28','CN7-30'],['OUT1','OUT2']),('right',['PA6 TIM3_CH1 AF2','PA7 TIM3_CH2 AF2'],['CN10-13','CN10-15'],['OUT3','OUT4'])]:
 add('A+B','NUCLEO-G474RE','3V3',f'{s} JGA25 encoder','VCC / blue','CN7-16',note='Selected3.3V-encoder variant only; do not feed5V A/B into these wires')
 add('A+B','star ground','GND',f'{s} JGA25 encoder','GND / green')
 for pad,pin,head in zip(['A / yellow','B / white'],pins,heads):add('A+B',f'{s} JGA25 encoder',pad,'NUCLEO-G474RE',pin,head,note='Verify supplied cable drawing/continuity;12 singlechannel cycles ×4×21.3 nominal1022.4/outputrev; actual1turn calibrates')
 for motor,pad in zip(['M+ / red','M- / black'],out):add('A+B','DRV8833 module',pad,f'{s} JGA25 motor',motor,wire='22AWG twisted motor pair',note='Polarity is a starting wiring convention; stand test verifies left/right signs')
for pad,pin,head in [('IN1','PA8 TIM1_CH1 AF6','CN10-23'),('IN2','PA9 TIM1_CH2 AF6','CN10-21'),('IN3','PA10 TIM1_CH3 AF6','CN10-33'),('IN4','PA11 TIM1_CH4 AF11','CN10-14')]:
 add('A+B','NUCLEO-G474RE',pin,'DRV8833 module',pad,head,note='20kHz; samebridge bothCCR0 before reversal; inputs are3.3V, no PH/EN4035 wiring')
add('A+B','NUCLEO-G474RE','PB10 enable request','Renable','100ohm','CN10-25',note='Renable output -> S2A common; receiver1k GND always fitted')
add('A+B','Renable','output','S2 independent kill poleA','common2',note='Harness numbers are assigned after multimeter continuity test, not assumed switch embossing')
add('A+B','S2 poleA','RUN1','DRV8833 module','SLEEP',note='OFF opens2-1; pin3 unused. Receiver SLEEP has1k toGND; factory33k pullup remains')
add('A+B','DRV8833 module','SLEEP','star ground','through1k pulldown',note='At8.4V max factory33k gives<=0.247V OFF/reset; MCU3.3V ON via100ohm gives~3.01V')
add('A+B','NUCLEO-G474RE','3V3','S2 independent kill poleB','common5','CN7-16',note='Same mechanically linked switch as poleA')
add('A+B','S2 poleB','RUN4','NUCLEO-G474RE','PC8','CN10-2',note='OFF opens5-4; pin6 unused; PC8 has10kGND; feedback does not replace poleA disconnection')
add('A+B','DRV8833 module','FAULT','NUCLEO-G474RE','PC6','CN10-4',note='Open-drain, external10k pullup3.3V; no ADC current output exists; PB11/PC7/PC0/PC1 not driverfeedback')
add('A+B','battery bus','after main switch','Rtop','100k end1',note='100k -> divider node; node ->20kGND; node ->1k ->PC2;100nF PC2-GND')
add('A+B','divider node','through1k','NUCLEO-G474RE','PC2 ADC1_IN8','CN7-35',note='Divider ratio6; never battery directly intoADC; JP8[2-3]VDD and actual ADC reference measured')
add('A+B','NUCLEO-G474RE','PC13 local arm','onboard B1','USER','CN7-23 / B1',note='SB16ON/SB21OFF; human fresh press; no ROS arm command')
add('A+B','NUCLEO-G474RE','PC9 maintenance boot','normallyopen jumper','3V3','CN10-1',note='PC9 has10kGND; normally absent; only boot maintenance, never a remote motion switch')
for key,pin,head in [('forward','PB0','CN7-34'),('turn_left','PB1','CN10-24')]:
 add('B only','3V3','through momentary NO button '+key,'NUCLEO-G474RE',pin,head,note='Each input10kGND;B LOCAL_OPERATOR firmware only;max2s per newpress, release/expirySTOP;A leave unconnected')
with (O/'pin_schedule.csv').open('w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
# Compact readable drawing; detailed exact module pad names remain in the CSV.
s=['<svg xmlns="http://www.w3.org/2000/svg" width="1300" height="980" viewBox="0 0 1300 980"><style>text{font-family:Arial,"Noto Sans CJK SC",sans-serif;font-size:17px} .box{fill:#eef4f7;stroke:#193b50;stroke-width:2}.p{fill:none;stroke:#c73636;stroke-width:4}.g{fill:none;stroke:#222;stroke-width:3}.sig{fill:none;stroke:#2878a0;stroke-width:2}</style><rect width="1300" height="980" fill="white"/>']
def text(x,y,t,size=17):s.append(f'<text x="{x}" y="{y}" font-size="{size}">{escape(t)}</text>')
def box(x,y,w,h,lines):
 s.append(f'<rect class="box" x="{x}" y="{y}" width="{w}" height="{h}" rx="6"/>')
 for k,l in enumerate(lines):text(x+12,y+26+k*24,l)
def line(cls,pts):s.append(f'<polyline class="{cls}" points="{pts}"/>')
text(30,35,'V1-Lite A/B actual wiring — common ground, default DISARMED',24)
box(30,70,230,100,['2S protected battery','6.4..8.4V; common BMS','P+ red / P- black'])
box(320,70,200,100,['F1 5A DC + S1','main power switch','Battery → fuse → switch'])
box(610,70,250,100,['F3 2A → DRV8833 VCC','2200uF16V at driver','GND + 10k bleed'])
box(960,70,290,125,['5V5A fixed DC-DC','IN+ afterS1 / IN- starGND','A F2 4A → Pi pins2+4','GND → Pi pins6+9'])
line('p','260,100 320,100');line('p','520,100 610,100');line('p','550,100 550,45 960,45 960,105')
box(30,245,280,160,['NUCLEO-G474RE MB1367','A: PiUSB → CN1; JP5[1-2]','B: DC5V → CN7-6 E5V','GND CN7-8; JP5[5-6]','Never parallel 5V sources','JP6 ON; JP8[2-3]'])
box(380,245,250,160,['GY-521 MPU6050','3V3 / GND / AD0=GND','SCL PB8 CN10-3','SDA PB9 CN10-5','INT PC4 CN10-34','SCL/SDA2.2k →3.3V'])
line('sig','310,290 380,290')
box(720,245,520,180,['DRV8833 12pad Baud-Dance version','IN1 PA8 CN10-23 / IN2 PA9 CN10-21','IN3 PA10 CN10-33 / IN4 PA11 CN10-14','TIM1 CH1/2/3 AF6; CH4 PA11 AF11','OUT1/2 →left motor; OUT3/4 →right motor','FAULT PC6 CN10-4 +10k pullup3.3V','No current mirror, actualNm unavailable'])
box(30,475,600,160,['Independent latching kill S2 DPDT, two linked poles','PB10 CN10-25 →100ohm →S2A common2','RUN1 →SLEEP; OFF3 unused. SLEEP →1kGND','3V3 →S2B common5; RUN4 →PC8 CN10-2','PC8 →10kGND; OFF6 unused. Probe contact mapping','SwitchOFF independently disconnects sleep request'])
line('sig','630,520 685,520 685,380 720,380')
box(720,475,520,160,['Encoder3.3V variant; never assume wire colours','Left A/B →PA0/PA1 CN7-28/30 TIM2','Right A/B →PA6/PA7 CN10-13/15 TIM3','Both encoderVCC →3V3; GND →star reference','Nominal12 cycles×4×21.3=1022.4/outputrev','Verify one wheel turn and both signs before arm'])
box(30,705,600,150,['Common ground star at battery negative','Driver motor return and DC-DC return directly to star','MCU/IMU ground is reference, never motor power return','Bus ADC:100k/20k; node→1k→PC2 CN7-35','100nF PC2-GND. No battery-to-ADC direct wire'])
box(720,705,520,150,['A finite request uses same Pi authority/UART','B only: buttons3V3 →PB0 CN7-34 /PB1 CN10-24','Each10kGND; independent Bfirmware, max2s press','B1 PC13 localARM / PC9 maintenance boot','STOP may balance; kill removes torque →tip protection'])
text(30,915,'Use named module silk pads, not a guessed connector order. Check CSV and incoming revision.',18)
text(30,945,'Physical power/overvoltage/temperature and balance remain unverified until first protected tests.',18)
s.append('</svg>');(O/'wiring.svg').write_text(''.join(s));ET.parse(O/'wiring.svg')
(O/'validation.json').write_text(json.dumps(dict(pin_rows=len(rows),svg_XML_valid=True,hardware_verified=False,source_manual='ST UM2505 Rev7 Table16; selected module schematic and manufacturer motor cable drawing',no_fake_current_or_actual_torque=True),indent=2)+'\n')
print(json.dumps(dict(pin_rows=len(rows),SVG_valid=True)))
