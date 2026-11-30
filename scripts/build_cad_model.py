"""Build STEP-derived simulation meshes and driven CAD part joints.
Run in the local CAD environment (VTK / numpy). STEP meshes are in metres.
"""
from pathlib import Path
import xml.etree.ElementTree as E
import json,math,shutil
import numpy as np
import vtk
from vtk.util.numpy_support import vtk_to_numpy
E.register_namespace('gz','http://gazebosim.org/schema')
R=Path(__file__).resolve().parents[1];P=R/'ros2_ws/src/jar_gazebo';D=P/'models/jar_robot';C=D/'meshes/cad'
legacy=D/'model_before_cad.sdf'
if not legacy.exists():shutil.copy2(D/'model.sdf',legacy)
tree=E.parse(legacy);m=tree.getroot().find('model');base=m.find("link[@name='base_link']")
def sub(e,t,text=None,**a):
 x=E.SubElement(e,t,a)
 if text is not None:x.text=str(text)
 return x
def inertial(link,mass=.005):
 q=sub(link,'inertial');sub(q,'mass',mass);j=sub(q,'inertia')
 for k,v in [('ixx',.00001),('iyy',.00001),('izz',.00001),('ixy',0),('ixz',0),('iyz',0)]:sub(j,k,v)
def mesh(link,i,center=(0,0,0),wheel=False):
 v=sub(link,'visual',name='cad_%02d'%i);sub(v,'pose',' '.join(str(-x) for x in center)+' 0 0 0');g=sub(v,'geometry');s=sub(g,'mesh');sub(s,'uri','model://jar_robot/meshes/cad/lowered/solid_%03d.stl'%i);mat=sub(v,'material');col='.18 .48 .36 1' if wheel else ('.65 .32 .07 1' if i>=26 else '.5 .55 .59 1');sub(mat,'ambient',col);sub(mat,'diffuse',col)
def box(link,name,lo,hi,relative=(0,0,0)):
 c=sub(link,'collision',name=name);sub(c,'pose',' '.join(str((a+b)/2-o) for a,b,o in zip(lo,hi,relative))+' 0 0 0');g=sub(c,'geometry');sub(sub(g,'box'),'size',' '.join(str(max(.001,b-a)) for a,b in zip(lo,hi)))
def points(state,i):
 rd=vtk.vtkSTLReader();rd.SetFileName(str(C/state/('solid_%03d.stl'%i)));rd.Update();return vtk_to_numpy(rd.GetOutput().GetPoints().GetData()).astype(float)
def joint(name,parent,child,axis,kind='prismatic',limit=1):
 j=sub(m,'joint',name=name,type=kind);sub(j,'parent',parent);sub(j,'child',child);a=sub(j,'axis');sub(a,'xyz',axis);marg=sub(a,'limit');sub(marg,'lower',-limit);sub(marg,'upper',limit);sub(marg,'effort',100);sub(marg,'velocity',2)
def controller(name):
 p=sub(m,'plugin',filename='gz-sim-joint-position-controller-system',name='gz::sim::systems::JointPositionController');sub(p,'joint_name',name);sub(p,'topic','/model/jar_robot/cad/'+name);sub(p,'p_gain',200);sub(p,'d_gain',5);sub(p,'cmd_max',100);sub(p,'cmd_min',-100)
for e in list(base):
 if e.tag in ('visual','collision'):base.remove(e)
wheels={13:'front_right_wheel',14:'rear_right_wheel',15:'front_left_wheel',17:'rear_left_wheel'}
for i,name in wheels.items():
 l=m.find("link[@name='%s']"%name);pose=list(map(float,l.find('pose').text.split()));pose[0]=.0825 if 'front' in name else -.0825;l.find('pose').text=' '.join(map(str,pose))
 g=l.find('collision/geometry');g.clear();c=sub(g,'cylinder');sub(c,'radius','.0325');sub(c,'length','.001')
 for v in list(l.findall('visual')):l.remove(v)
 # Mesh is in model coordinates; inverse wheel-link rotation is applied to visual.
 v=sub(l,'visual',name='cad_wheel');sub(v,'pose','0 0 0 0 0 0',relative_to='__model__');g=sub(v,'geometry');sub(sub(g,'mesh'),'uri','model://jar_robot/meshes/cad/lowered/solid_%03d.stl'%i);mat=sub(v,'material');sub(mat,'ambient','.18 .48 .36 1');sub(mat,'diffuse','.18 .48 .36 1')
for name,pose in [('laser','0.10819 -0.0049 0.094 0 0 0'),('camera','0.1476 -0.005 0.1219 0 -0.12 0')]:
 l=m.find("link[@name='%s']"%name);l.find('pose').text=pose
 for e in list(l):
  if e.tag in ('visual','collision'):l.remove(e)
lift=m.find("link[@name='lift_platform']");lift.find('pose').text='0 0 0 0 0 0'
for e in list(lift):
 if e.tag in ('visual','collision'):lift.remove(e)
# Platform mesh in lower-state base coordinates, driven vertically by lift_joint.
mesh(lift,42)
# Bearing plate only: raised guide tabs are not a solid support plane.
box(lift,'cad_platform',np.array([-.03223826736211777,-.04999667778611183,.13773382723331451]),
    np.array([.11776081472635269,.050003327429294586,.14273382723331451]))
m.find("joint[@name='lift_joint']/axis/limit/upper").text='.10006'
kin=[]
for i in range(52):
 if i in wheels or i==42:continue
 a=points('lowered',i);b=points('raised',i);lo,hi=a.min(0),a.max(0);ca=(lo+hi)/2;cb=(b.min(0)+b.max(0))/2
 moved=np.linalg.norm(cb-ca)>.001
 if not moved:
  mesh(base,i)
  # Boxes for plates/supports/electronics; wheel shapes have their own contacts.
  if i<=25 or i in [28,29,44,45,46,47,51]:box(base,'cad_body_%02d'%i,lo,hi)
  continue
 # Independent driven joints reproduce rigid-part endpoint translation and rotation.
 # These are a kinematic surrogate, not a force/torque model of the mechanism.
 def angle(p):
  q=p[:,[0,2]];q-=q.mean(0);_,v=np.linalg.eigh(q.T@q);u=v[:,-1];return math.atan2(u[1],u[0])
 theta=angle(b)-angle(a);theta=(theta+math.pi/2)%math.pi-math.pi/2
 if i in [27,32,34,36,41,43,48,49,50]:theta=0.
 prev='base_link'
 for k,axis in [('x','1 0 0'),('z','0 0 1'),('r','0 1 0')]:
  name='cad_%02d_%s'%(i,k);l=sub(m,'link',name=name);sub(l,'pose',' '.join(map(str,ca))+' 0 0 0');inertial(l)
  if k=='r':mesh(l,i,ca)
  joint(name+'_joint',prev,name,axis,'revolute' if k=='r' else 'prismatic',math.pi if k=='r' else .2);controller(name+'_joint');prev=name
 kin.append(dict(index=i,delta_x=float(cb[0]-ca[0]),delta_z=float(cb[2]-ca[2]),delta_pitch=-theta))
for p in m.findall('plugin'):
 if p.find('wheelbase') is not None:
  p.find('wheelbase').text='.165';p.find('wheel_separation').text='.225'
(D/'cad_kinematics.json').write_text(json.dumps(kin,indent=2));E.indent(tree,space='  ');tree.write(D/'model.sdf',encoding='utf-8',xml_declaration=True)
bridge=P/'config/bridge.yaml';import yaml
items=yaml.safe_load(bridge.read_text())
items=[x for x in items if not x['ros_topic_name'].startswith('/cad/')]
for part in kin:
 for k in ['x','z','r']:
  name='cad_%02d_%s_joint'%(part['index'],k);items.append(dict(ros_topic_name='/cad/'+name,gz_topic_name='/model/jar_robot/cad/'+name,ros_type_name='std_msgs/msg/Float64',gz_type_name='gz.msgs.Double',direction='ROS_TO_GZ',lazy=False))
bridge.write_text(yaml.safe_dump(items,sort_keys=False));print('CAD model generated:',len(kin),'moving part joint chains')
