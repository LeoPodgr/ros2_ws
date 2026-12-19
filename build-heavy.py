"""Generate matched SDF and RViz URDF from the same dimensions, SI units."""
import xml.etree.ElementTree as ET
from pathlib import Path
from math import pi
pkg=Path(__file__).resolve().parent/'src/basic_robot'
out=pkg/'models/heavy'
out.mkdir(exist_ok=True)
def add(p,t,v=None,**attrs):
    a=ET.SubElement(p,t,**attrs)
    if v is not None: a.text=str(v)
    return a
def s(seq):return ' '.join(map(str,seq))
def save(e,f):
    ET.indent(e)
    ET.ElementTree(e).write(out/f,encoding='utf-8',xml_declaration=True)
sdf=ET.Element('sdf',version='1.9')
model=add(sdf,'model',name='wildthumper')
robot=ET.Element('robot',name='wildthumper')
add(robot,'link',name='base_footprint')
zero=(0,)*6
def ur_joint(name,parent,child,pose,axis=None,limit=pi):
    j=add(robot,'joint',name=name,type='fixed' if not axis else 'revolute')
    add(j,'parent',link=parent)
    add(j,'child',link=child)
    add(j,'origin',xyz=s(pose[:3]),rpy=s(pose[3:]))
    if axis:
        add(j,'axis',xyz=s(axis))
        add(j,'limit',lower=str(-limit),upper=str(limit),effort='1000',velocity='20')
ur_joint('root_fixed','base_footprint','base_link',zero)
def link(name,mass,shape,com=zero,parent=None,joint=None,pose=zero,axis=None,limit=pi):
    a=add(model,'link',name=name)
    b=add(robot,'link',name=name)
    if parent:
        j=add(model,'joint',name=joint,type='revolute' if axis else 'fixed')
        add(j,'parent',parent)
        add(j,'child',name)
        add(j,'pose',s(pose),relative_to=parent)
        add(a,'pose',s(zero),relative_to=joint)
        if axis:
            ax=add(j,'axis')
            add(ax,'xyz',s(axis))
            lim=add(ax,'limit')
            add(lim,'lower',-limit)
            add(lim,'upper',limit)
            add(add(ax,'dynamics'),'damping',0.02)
        ur_joint(joint,parent,name,pose,axis,limit)
    i=add(a,'inertial')
    add(i,'mass',mass)
    add(i,'pose',s(com))
    tensor=add(i,'inertia')
    if len(shape)==3:
        x,y,z=shape
        moments=[mass*(u*u+v*v)/12 for u,v in [(y,z),(x,z),(x,y)]]
    else:
        r,h=shape
        moments=[mass*(3*r*r+h*h)/12]*2+[mass*r*r/2]
    for k,v in zip(('ixx','iyy','izz','ixy','ixz','iyz'),moments+[0]*3):add(tensor,k,v)
    return a,b
def part(pair,shape,pose=zero,color='.15 .28 .35',mesh=None,visual=True,collision=True):
    a,b=pair
    for kind,enabled in [('visual',visual),('collision',collision)]:
        if not enabled:continue
        el=add(a,kind,name=kind+str(len(a)))
        add(el,'pose',s(pose))
        g=add(el,'geometry')
        if kind=='visual':
            mat=add(el,'material')
            for key in ['ambient','diffuse']:add(mat,key,color+' 1')
            vis=add(b,'visual')
            add(vis,'origin',xyz=s(pose[:3]),rpy=s(pose[3:]))
            ug=add(vis,'geometry')
            add(add(vis,'material',name=a.get('name')+str(len(a))),'color',rgba=color+' 1')
        if mesh:
            path='basic_robot/meshes/puma_link%d.stl'%mesh
            mg=add(g,'mesh')
            add(mg,'uri','model://'+path)
            add(mg,'scale','.0254 .0254 .0254')
            add(ug,'mesh',filename='package://'+path,scale='.0254 .0254 .0254')
        elif len(shape)==3:
            add(add(g,'box'),'size',s(shape))
            if kind=='visual':add(ug,'box',size=s(shape))
        else:
            c=add(g,'cylinder')
            add(c,'radius',shape[0])
            add(c,'length',shape[1])
            if kind=='visual':add(ug,'cylinder',radius=str(shape[0]),length=str(shape[1]))
base=link('base_link',44,(1,.65,.2))
part(base,(1,.65,.2))
plate=link('top_chassis_link',3.85,(.60,.56,.02),parent='base_link',joint='top_chassis_joint',pose=(0,0,.11,0,0,0))
part(plate,(.60,.56,.02),color='.72 .75 .78')
q=pi/2
for pos,x in [('front',.34),('mid',0),('rear',-.34)]:
    for side,sign in [('left',1),('right',-1)]:
        n=pos+'_'+side+'_wheel'
        rot=(0,0,0,q,0,0)
        wheel=link(n+'_link',2,(.15,.105),rot,'base_link',n+'_joint',(x,sign*.392,-.07,0,0,0),(0,1,0),1e16)
        part(wheel,(.15,.105),rot,'.075 .085 .095')
        part(wheel,(.087,.108),rot,'.94 .48 .08',collision=False)
        part(wheel,(.055,.011,.016),(.04,sign*.055,0,0,0,0),'.15 .19 .23',collision=False)
        friction=add(add(add(wheel[0].find('collision'),'surface'),'friction'),'ode')
        for key,value in [('mu',.45),('mu2',1.1),('fdir1','0 0 1')]:
            add(friction,key,value)
# Wheel cylinder's local Z is the lateral axis.
orig=ET.parse(pkg/'models/wildthumper/model.sdf').find('model')
imu=link('imu_link',.15,(.04,.04,.02),parent='base_link',joint='imu_joint')
imu[0].append(orig.find("link[@name='imu_link']/sensor"))
# Original Puma joint frames and visual offsets, no virtual world slides.
arm=[
 (8,(.08,.59),(0,0,.295,0,0,0),(0,0,0,0,0,q),(0,0,.01,0,0,0)),
 (4.5,(.07,.25),(0,0,.035,0,0,0),(0,0,-.1,0,0,0),(0,0,.6718,q,0,0)),
 (2.5,(.432,.14,.10),(.216,0,.09,0,0,0),(0,0,.0435,0,0,0),(0,0,.1501,0,0,0)),
 (2.5,(.50,.12,.06),(.114,0,-.0406,0,0,0),(0,0,-.0406,0,0,0),(.4318,0,.0406,0,0,-q)),
 (.6,(.044,.10),(0,0,.055,0,0,0),(0,0,0,0,0,q),(.3621,0,-.0406,q,0,q)),
 (.3,(.03,.02),zero,(0,0,0,pi,0,q),(0,0,.071,q,0,0)),
 (.1,(.025,.01),(0,0,-.005,0,0,0),(0,0,-.01,0,0,0),(0,.0558,0,-q,0,0))]
for i,(mass,shape,com,vis,pose) in enumerate(arm):
    axis=None if i==0 else ((0,1,0) if i==1 else (0,0,1))
    pair=link('link'+str(i+1),mass,shape,com,'link'+str(i) if i else 'top_chassis_link',
              'j'+str(i) if i else 'puma_mount',pose,axis,pi if i==1 else q)
    if i:part(pair,shape,com,visual=False)
    else:part(pair,(.08,.565),(0,0,.3075,0,0,0),visual=False)
    if not i:part(pair,(.195,.025),(0,0,.0125,0,0,0),visual=False)
    part(pair,shape,vis,['.12 .52 .45','.85 .23 .1','.12 .35 .72'][i%3],i+1,collision=False)
for plugin in orig.findall('plugin'):
    for ctrl in plugin.findall('control'):
        for key,value in dict(multiplier=16,p_gain=3,i_gain=.2,d_gain=.001,cmd_min=-25,cmd_max=25).items():
            ctrl.find(key).text=str(value)
    if plugin.find('topic') is not None:plugin.find('topic').text='/joint_states'
    model.append(plugin)
for i in range(1,7):
    p=add(model,'plugin',filename='gz-sim-joint-position-controller-system',name='gz::sim::systems::JointPositionController')
    add(p,'joint_name','j%d'%i)
    add(p,'topic','/arm/j%d/cmd_pos'%i)
    add(p,'use_velocity_commands','true')
    add(p,'cmd_max',.5)
    add(p,'cmd_min',-.5)
save(sdf,'model.sdf')
save(robot,'display.urdf')
