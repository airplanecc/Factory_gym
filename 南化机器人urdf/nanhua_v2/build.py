"""python build.py [wheel_diameter_mm]. Geometry in mm, URDF in SI."""
from math import *
from pathlib import Path
from collections import defaultdict
import sys, xml.etree.ElementTree as ET
from xml.etree.ElementTree import SubElement as E
root=Path(__file__).resolve().parent
(root/'meshes').mkdir(exist_ok=True)
k=float(sys.argv[1])/280 if len(sys.argv)>1 else 1
assert k>0
def fmt(a):return ' '.join('%.9g'%x for x in a)
def mm(a):return fmt(x*k*.001 for x in a)
robot=ET.Element('robot',name='nanhua')
colors=dict(red='ce1029',deck='343b45',black='181b21',steel='bec4c8',rim='a56438',rubber='29292d',blue='064584',green='00ba67',yellow='ffa610',white='edf2fa')
parts=defaultdict(lambda:[[],[]])
def solid(c,rings):
    v,f=parts[c]
    n=len(rings[0]); a=len(v)+1
    for row in rings:v.extend(row)
    for j in range(1,n-1):f.append((a,a+j+1,a+j))
    for row in rings[1:]:
        for i in range(n):
            p,q=a+i,a+(i+1)%n
            f.extend([(p,q,q+n),(p,q+n,p+n)])
        a+=n
    for j in range(1,n-1):f.append((a,a+j,a+j+1))
def cyl(c,p,r,h,axis='z',n=48):
    def point(t,z):
        x,y=r*cos(t),r*sin(t)
        return tuple(a+b for a,b in zip(p,dict(x=(z,x,y),y=(y,z,x),z=(x,y,z))[axis]))
    solid(c,[[point(i*tau/n,z) for i in range(n)] for z in (-h/2,h/2)])
def box(c,p,d,b=0,angle=0,top=0):
    x,y,z=p;w,l,h=d
    rows=[]
    for s in [-1,1]:
        a=w/2-(top if s>0 else 0);e=l/2-(top if s>0 else 0)
        pts=[(-a,-e),(a,-e),(a,e),(-a,e)] if not b else [(-a+b,-e),(a-b,-e),(a,-e+b),(a,e-b),(a-b,e),(-a+b,e),(-a,e-b),(-a,-e+b)]
        rows.append([(x+i*cos(angle)-j*sin(angle),y+i*sin(angle)+j*cos(angle),z+s*h/2) for i,j in pts])
    solid(c,rows)
def mesh(c,name):
    v,f=parts.pop(c)
    path='meshes/'+name+'.obj'
    (root/path).write_text(''.join('v '+mm(x)+'\n' for x in v)+''.join('f %d %d %d\n'%x for x in f))
    return path
def finish(link,prefix):
    for c in list(parts):
        vis=E(link,'visual')
        E(E(vis,'geometry'),'mesh',filename=mesh(c,prefix+'_'+c))
        E(E(vis,'material',name=c),'color',rgba=fmt([i/255 for i in bytes.fromhex(colors[c])]+[1]))
def body(name,m,com,I):
    l=E(robot,'link',name=name);a=E(l,'inertial')
    E(a,'origin',xyz=mm(com));E(a,'mass',value=str(m))
    x,y,z=[str(i*k*k) for i in I]
    E(a,'inertia',ixx=x,iyy=y,izz=z,ixy='0',ixz='0',iyz='0')
    return l
def collision(l,p,d):
    a=E(l,'collision');E(a,'origin',xyz=mm(p))
    if isinstance(d,str):E(E(a,'geometry'),'mesh',filename=d)
    else:E(E(a,'geometry'),'box',size=mm(d))
def joint(name,parent,child,p,axis,eff,vel,limit=None):
    a=E(robot,'joint',name=name,type='revolute' if limit else 'continuous')
    E(a,'parent',link=parent);E(a,'child',link=child)
    E(a,'origin',xyz=mm(p));E(a,'axis',xyz=axis)
    e=E(a,'limit',effort=str(eff),velocity=str(vel))
    if limit:e.attrib.update(lower=str(-limit),upper=str(limit))
    E(a,'dynamics',damping='0.15',friction='0')
# base at axle height
base=body('base_link',104,(0,0,222),(5.1,10.3,12.6))
box('black',(0,0,137),(934,460,328),42)
box('deck',(0,0,423),(1000,646,114),30,top=9)
box('red',(142,0,515),(640,408,70),43,top=39)
collision(base,(0,0,157),(936,460,368))
collision(base,(0,0,411),(994,644,138))
collision(base,(142,0,515),(610,383,70))
for s in (-1,1):
    box('red',(0,s*287,256),(298,136,213),22,top=-10)
    collision(base,(0,s*291,264),(968,129,208))
    box('deck',(s*544,0,62),(47,488,58),9)
    collision(base,(s*535,0,62),(65,666,58))
    for t in (-1,1):
        x,y=s*330,t*297
        box('deck',(s*525,t*290,62),(46,124,58),6,s*t*.34)
        box('red',(x,y,248),(317,121,192),26)
        box('red',(x,y,356),(314,120,24),22,top=10)
        box('deck',(s*358,t*360,285),(253,24,57),9)
        cyl('steel',(s*509,y,228),18,48,'x')
        cyl('green',(s*534,y,228),13,3,'x')
        cyl('black',(x,t*379,166),16,133,'x')
        for u in (-1,1):
            box('black',(x+u*68,t*367,189),(14,43,70))
            cyl('steel',(x+u*68,t*390,207),5,6,'y',8)
        cyl('black',(x,t*228,0),51,84,'y')
        for a in (180,430) if s<0 else ():
            cyl('black',(-a,t*334,498),8,260)
            cyl('steel',(-a,t*334,381),13,24)
            cyl('steel',(-a,t*334,487),9,4)
        cyl('steel',(s*461,t*171,491),12,22,'z',8)
    for i in range(7):cyl('steel',(-133+i*93,s*179,522),5,9,'z',8)
box('black',(487,0,169),(73,373,200),18)
collision(base,(491,0,169),(66,373,200))
for y,z in [(-78,256),(78,256),(0,127)]:
    cyl('black',(-485,y,z),54,50,'x')
    cyl('deck',(-511,y,z),46,4,'x')
collision(base,(-486,0,213),(54,258,210))
for i in range(16):
    a=i*tau/16
    cyl('steel',(-470,204*cos(a),166+144*sin(a)),6,12,'x',6)
# Split top cover, fasteners and rear lifting eyes
box('deck',(142,0,550),(559,1.6,1))
for t in (-1,1):
    for x in (-117,117,176,268,359):
        cyl('steel',(x,t*11,551),5,3,'z',12)
        cyl('deck',(x,t*11,552.7),2,1,'z',6)
    cyl('steel',(-392,t*269,487),10,14)
    for i in range(24):
        a=tau*i/24
        cyl('steel',(-392+14*cos(a),t*269,505+14*sin(a)),3.4,6,'y',10)
    cyl('rim',(442,t*338,373),24,10)
    cyl('deck',(442,t*338,379),13,4)
    cyl('steel',(442,t*338,382),6,3)
cyl('red',(389,0,534),78,32)
for c,z,r,h in [('black',563,78,26),('steel',580,71,9),('blue',617,63,65),('black',654,68,9)]:
    cyl(c,(389,0,z),r,h)
collision(base,(389,0,604),(141,141,108))
# Beacon cage with tapered crown
bx,by=-315,-201
for c,z,r,h in [('black',484,81,8),('steel',502,76,28),('green',536,39,39),('yellow',575,39,38),('red',614,39,38)]:
    cyl(c,(bx,by,z),r,h)
for i in range(8):
    a=i*tau/8
    cyl('white',(bx+67*cos(a),by+67*sin(a),563),2.6,96,'z',8)
    solid('white',[[(bx+r*cos(a)+2.6*cos(j*tau/10),by+r*sin(a)+2.6*sin(j*tau/10),z) for j in range(10)] for r,z in [(67,610),(58,634),(30,654)]])
for z,r in [(518,67),(562,67),(610,67),(654,30)]:
    for i in range(32):
        a=i*tau/32
        box('white',(bx+r*cos(a),by+r*sin(a),z),(4,r*.21,4),angle=a)
solid('guard', [[(r*cos(j*tau/32),r*sin(j*tau/32),z) for j in range(32)] for z,r in [(0,81),(36,77),(130,70),(156,61),(177,33)]])
collision(base,(bx,by,480),mesh('guard','beacon_convex'))
box('steel',(-270,218,482),(128,54,4),18)
for x,c in [(-237,'green'),(-303,'red')]:
    cyl('yellow' if c=='red' else 'black',(x,218,494),23,20)
    cyl(c,(x,218,510),20,13)
cyl('black',(0,0,560),92,20)
finish(base,'base')
cyl('hull',(0,0,0),140,99,'y',48)
wheelmesh=mesh('hull','wheel_convex')
for s,end in [(1,'front'),(-1,'rear')]:
    for t,side in [(1,'left'),(-1,'right')]:
        name=end+'_'+side+'_wheel'
        l=body(name,7,(0,0,0),(.047,.081,.047))
        joint(name+'_joint','base_link',name,(330*s,300*t,0),'0 1 0',65,14)
        collision(l,(0,0,0),wheelmesh)
        for c,r,w,y in [('rubber',134,95,0),('black',115,102,0),('rim',104,5,53),('black',91,9,59),('deck',79,4,65)]:
            cyl(c,(0,t*y,0),r,w,'y',64)
        for i in range(12):
            a=tau*i/12
            cyl('steel',(98*cos(a),t*57,98*sin(a)),4,5,'y',6)
        for i in range(32):
            for j in (-1,1):
                a=tau*(i+.19*j)/32
                solid('black', [[(r*cos(a+u+j*v*.022),j*24+v*22,r*sin(a+u+j*v*.022)) for u,v in [(.066,-1),(-.066,-1),(-.066,1),(.066,1)]] for r in (132,139.9)])
        finish(l,name)
pan=body('turret_link',11,(0,0,154),(.12,.12,.047))
joint('pan_joint','base_link','turret_link',(0,0,570),'0 0 1',22,1.5,3.14159)
for z,r,h in [(9,101,18),(161,84,290),(316,88,31)]:cyl('steel',(0,0,z),r,h)
cyl('steel',(0,0,165),25,318,'y')
collision(pan,(0,0,166),(168,168,332))
for i in range(8):
    a=i*tau/8
    cyl('steel',(93*cos(a),93*sin(a),21),5,6,'z',6)
for t in (-1,1):
    cyl('black',(t*35,0,331.6),2.5,1)
    cyl('steel',(0,t*106,165),28,29,'y')
finish(pan,'mast')
head=body('sensor_link',8,(12,0,0),(.35,.079,.31))
joint('tilt_joint','turret_link','sensor_link',(0,0,165),'0 1 0',16,1,.785398)
for t in (-1,1):
    y=186*t
    cyl('steel',(0,y,0),60,278)
    cyl('steel',(0,y,142),62,6)
    for j in (-1,1):
        cyl('black',(j*34,y,145.2),2.1,1)
        box('steel',(45,y+j*50,0),(61,3,284),angle=-j*.59)
    box('steel',(70,y,0),(3,68,284))
    cyl('deck',(72,y,83),4,3,'x')
    cyl('steel',(86,y,-31),13,34,'x')
    cyl('steel',(135,y,-31),43,78)
    cyl('deck',(135,y,-71),36,3)
    collision(head,(5,y,0),(130,122,290))
    collision(head,(125,y,-31),(106,86,82))
finish(head,'pod')
ET.indent(robot)
ET.ElementTree(robot).write(root/'nanhua.urdf',encoding='utf-8',xml_declaration=True)
