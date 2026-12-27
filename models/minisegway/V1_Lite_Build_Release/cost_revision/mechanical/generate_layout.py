from pathlib import Path
from html import escape
import xml.etree.ElementTree as ET
O=Path(__file__).resolve().parent
s=['<svg xmlns="http://www.w3.org/2000/svg" width="1300" height="1040" viewBox="0 0 1300 1040"><style>text{font-family:Arial,"Noto Sans CJK SC",sans-serif;font-size:16px}.dim{stroke:#333;stroke-width:1;fill:none}.axis{stroke:#d43;stroke-width:1.5;stroke-dasharray:5 4}</style><rect width="1300" height="1040" fill="white"/>']
def txt(x,y,t,size=16):s.append(f'<text x="{x}" y="{y}" font-size="{size}">{escape(t)}</text>')
def rect(x,y,w,h,c,stroke='#243a49',op=1):s.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="{c}" stroke="{stroke}" opacity="{op}"/>')
def line(x,y,x2,y2,cls='dim'):s.append(f'<line x1="{x}" y1="{y}" x2="{x2}" y2="{y2}" class="{cls}"/>')
def circle(x,y,r,c='white'):s.append(f'<circle cx="{x}" cy="{y}" r="{r}" fill="{c}" stroke="#243a49"/>')
txt(25,32,'CompanionBot V1-Lite — final light stock-plate assembly (all dimensions mm)',23)
txt(25,60,'65x26mm rubber wheels +4mm clamping hex hubs / JGA25-371 / track180 / assembled mass <=1.0kg',18)
# Top view, x forward right, y left up.
ox,oy,k=320,310,1.7
def topbox(cx,cy,l,w,col,op=1):rect(ox+(cx-l/2)*k,oy-(cy+w/2)*k,l*k,w*k,col,op=op)
def topcirc(x,y,r):circle(ox+x*k,oy-y*k,r*k)
txt(50,108,'TOP VIEW (+x forward right, +y left up)',19)
topbox(0,0,170,120,'#d7e4eb')
for y in [-90,90]:topbox(0,y,65,26,'#505b63');topbox(0,y/90*87,14,30,'#dfb665')
for y in [-44,44]:topbox(0,y,25,52,'#a2bcd0')
for y in [-61,61]:topbox(0,y,32,25,'#a4c98e',.7)
for x in [-75,75]:
 for y in [-50,50]:topcirc(x,y,1.65)
topbox(48,0,66,40,'#b8dc98',.85);topbox(-55,0,32,26,'#e0bd96');topbox(-55,30,18.1,15.5,'#d5b5d9');topbox(-25,-24,20,16,'#a4d4d4')
# upper boards translucent above lower components
topbox(-42,0,85,56,'#a8b2ff',.35);topbox(43,0,83,70,'#f6e58c',.4)
for x in [-71,-13]:
 for y in [-24.5,24.5]:topcirc(x,y,1.4)
line(ox,oy-190,ox,oy+190,'axis')
line(ox+205,oy-153,ox+205,oy+153);line(ox+195,oy-153,ox+215,oy-153);line(ox+195,oy+153,ox+215,oy+153)
txt(ox+218,oy+5,'180 track')
line(ox-144.5,oy+195,ox+144.5,oy+195);txt(ox-60,oy+218,'170 stock plate')
txt(100,oy-160,'65x26 wheel');txt(154,oy-108,'gearface +70');txt(100,oy+176,'same mirrored wheel')
txt(185,oy-17,'Pi USB to -x');txt(338,oy+2,'G474 CN1 to +x')
txt(395,oy-55,'battery');txt(154,oy+25,'DC-DC');txt(162,oy-50,'driver');txt(215,oy+60,'IMU')
# front view y horizontal, z up
a,b,sc=940,440,1.6
txt(700,108,'FRONT VIEW (+y left, +z up)',19)
for y in [-90,90]:
 circle(a-y*sc,b,32.5*sc,'#cbd1d5');circle(a-y*sc,b,7*sc,'#dfb665')
rect(a-60*sc,b+18*sc,120*sc,4*sc,'#d7e4eb')
rect(a-60*sc,b-96*sc,120*sc,4*sc,'#d7e4eb')
for y in [-50,50]:rect(a-y*sc-2.5,b-92*sc,5,110*sc,'#bfc1c5')
rect(a-35*sc,b-121*sc,70*sc,20*sc,'#f4de86',op=.7)
line(a-123*sc,b,a+123*sc,b,'axis');line(a-125*sc,b+32.5*sc,a+125*sc,b+32.5*sc)
line(a+115*sc,b+22*sc,a+115*sc,b+32.5*sc);txt(1028,502,'10.5 ground gap')
txt(815,254,'PCB+cooler; airflow open');txt(805,300,'upper plate bottom z92');txt(810,394,'110mm clear columns');txt(815,479,'lower plate bottom z-22')
# Axial stack, schematic cross section around positive y wheel.
txt(40,605,'RIGHT-SIDE AXIAL STACK — mirrored for left wheel',20)
q0,z0,q=130,760,11
pos=lambda y:q0+(y-65)*q
rect(pos(58),z0-30,12*q,60,'#a2bcd0');txt(28,707,'gearbox')
rect(pos(70),z0-42,2.5*q,88,'#a4c98e');txt(pos(70)-5,z0+74,'face70')
line(pos(70),z0,pos(82),z0);rect(pos(70),z0-4,12*q,8,'#a6a6a6');txt(pos(73),z0-62,'4mm shaft:70..82')
rect(pos(73),z0-14,30*q,28,'#dfb665');rect(pos(73),z0-4,8.5*q,8,'#a6a6a6');txt(pos(73),z0+103,'clamp >=8mm; no extended hub')
rect(pos(77),z0-95,26*q,190,'#505b63',op=.27)
line(pos(90),z0-122,pos(90),z0+125,'axis')
txt(pos(84),z0-140,'65x26 wheel')
txt(pos(77)-3,z0+146,'inner77');txt(pos(90)-10,z0+146,'force90');txt(pos(103)-15,z0+146,'outer103')
line(pos(70),z0+48,pos(90),z0+48);txt(pos(73),z0+43,'20mm force lever')
txt(735,642,'Build sequence',20)
for i,t in enumerate(['1. Verify matching motor/wheel/hub; use metal18mm-axis L mount','   or supplied PETG bracket (17mm face screw pitch).','2. Align two axes, clamp >=8mm, check >=2mm dynamic gap.','3. Mount battery/IMU/power below; two straps and insulation.','4. Fit110mm columns, upper boards, keyed power terminal cap.','5. Weigh <=1kg. Test wheels suspended before first balance.','Motor M3x5 countersunk: <=3mm thread engagement.','Tip restraint required; normal floor-contact angle is only ~7deg.']):txt(735,675+i*28,t,15)
txt(35,1010,'Own manufacturing CAD and supplier-independent envelopes. No physical assembly, shaft-life or hardware balance verification yet.',16)
s.append('</svg>');(O/'assembly.svg').write_text(''.join(s));ET.parse(O/'assembly.svg')
print('assembly SVG XML valid')
