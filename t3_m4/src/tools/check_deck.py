from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np, trimesh, cv2
from scipy.ndimage import distance_transform_edt, label
from shapely.geometry import Polygon
from shapely.ops import unary_union
P=Path(__file__).resolve().parents[1]/'t3_m4_gazebo/models';f=P/'ebon_hawk/model.sdf';t=ET.parse(f)
res=.04;x0=-20;y0=-22;W=1125;H=1000

def p(e):return np.array([float(x) for x in (e.findtext('pose') or '0 0 0 0 0 0').split()])
def tf(p):m=trimesh.transformations.euler_matrix(*p[3:],axes='sxyz');m[:3,3]=p[:3];return m
def pix(x):return np.round((x[:,:2]-[x0,y0])/res).astype(np.int32)
def mesh(c):
 g=c.find('geometry')[0];a=g.tag
 if a=='box':m=trimesh.creation.box(extents=list(map(float,g.findtext('size').split())))
 elif a=='cylinder':m=trimesh.creation.cylinder(radius=float(g.findtext('radius')),height=float(g.findtext('length')),sections=48)
 elif a=='mesh':m=trimesh.load(P/g.findtext('uri').removeprefix('model://'),force='mesh')
 else:raise ValueError(a)
 return m

def mask_section(m,z):
 out=np.zeros((H,W),np.uint8)
 if not(m.bounds[0,2]<z<m.bounds[1,2]):return out
 section=m.section(plane_origin=[0,0,z],plane_normal=[0,0,1])
 if section is not None:
  pts=[pix(a) for a in section.discrete if len(a)>=4]
  if pts:cv2.fillPoly(out,pts,1)
 return out
floor=mask_section(trimesh.load(P/'ebon_hawk/meshes/main_deck.stl',force='mesh'),1.3)
obs=np.zeros((H,W),np.uint8)
for l in t.findall('.//link'):
 for c in l.findall('collision'):
  m=mesh(c);m.apply_transform(tf(p(l))@tf(p(c)));obs|=mask_section(m,2.30)
free=(floor>0)&(obs==0)
clear=distance_transform_edt(free)*res
for radius in (.20,.30,.35,.40,.45,.50):
 nav=clear>=radius;components,_=label(nav);get=lambda x,y:components[round((y-y0)/res),round((x-x0)/res)]
 origin=get(0,0); rooms={'cockpit':(18,-3.1),'comms':(12,-4.1),'storage':(5.5,-5.5),'main':(0,0),'port_dorm':(5,12.9),'starboard_dorm':(5,-18.0),'medbay':(-3.1,-.2),'cargo':(-5,6),'garage':(-6,-11),'engine':(-13.5,-2.4),'turret':(-3.2,-2.8),'ramp_top':(7.8,-10.925)}
 print(f'Radius {radius:.2f} m, spawn component {origin}: '+', '.join(f'{k}={"yes" if origin and get(*v)==origin else "no"}' for k,v in rooms.items()))
