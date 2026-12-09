import math, pathlib, re, collections, xml.etree.ElementTree as ET, shutil, json
import numpy as np, trimesh
from PIL import Image, ImageDraw, ImageFont
from scipy.ndimage import gaussian_filter
ROOT=pathlib.Path(__file__).resolve().parents[1]/'t3_m4_gazebo'; M=ROOT/'models'; OUT=ROOT.parent/'editable_source'
rng=np.random.default_rng(329);N=512
import os
fontpath=os.environ.get('HAWK_FONT', '/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf')
def font(n):return ImageFont.truetype(fontpath,n)
def e(p,t,v=None,**a):q=ET.SubElement(p,t,a);q.text=None if v is None else str(v);return q
def fmt(x):return ' '.join(f'{a:.6g}' for a in x)
def pose(v):return np.array([float(x) for x in (v.findtext('pose') or '0 0 0 0 0 0').split()])
def trans(p):return trimesh.transformations.euler_matrix(*p[3:],axes='sxyz') @ np.eye(4) + np.array([[0,0,0,p[0]],[0,0,0,p[1]],[0,0,0,p[2]],[0,0,0,0]])
def geom(v):
 g=v.find('geometry');s=g[0];typ=s.tag
 if typ=='box':me=trimesh.creation.box(extents=list(map(float,s.findtext('size').split())))
 elif typ=='cylinder':me=trimesh.creation.cylinder(radius=float(s.findtext('radius')),height=float(s.findtext('length')),sections=24)
 elif typ=='sphere':me=trimesh.creation.icosphere(radius=float(s.findtext('radius')),subdivisions=2)
 elif typ=='mesh':me=trimesh.load(M/s.findtext('uri').removeprefix('model://'),force='mesh');sc=s.findtext('scale');me.apply_scale(list(map(float,sc.split()))) if sc else None
 else:raise ValueError(typ)
 me.apply_transform(trans(pose(v)));return me
# Weathered, tileable maps. Noise fields are periodic, generated locally (no game textures).
def texture(path,base,family):
 base=np.array(base)*255;noise=rng.normal(0,1,(N,N));large=gaussian_filter(noise,18,mode='wrap');large/=max(1e-6,large.std());fine=gaussian_filter(noise,.65,mode='wrap');fine/=fine.std();
 yy,xx=np.mgrid[:N,:N];delta=large*5+fine*2.8
 if family in ('metal','brushed','hull','paint','bulkhead','deck','concrete','fabric','glass'):
  if family in ('hull','paint','bulkhead'):delta+=np.maximum(0,large-1.05)*-10
  if family=='brushed':delta+=np.sin(yy*2.8)*1.6
  if family=='concrete':delta+=large*4+fine*4
  if family=='fabric':delta+=3*np.sin(xx*math.pi/2)*np.sin(yy*math.pi/2)
  if family=='glass':delta=large*2+np.cos(yy/34)*3
  if family=='deck':
   # low contrast embossed grating, no raised contact geometry
   a=((xx+yy)//20)%2;mask=(np.abs((xx+yy)%20-10)<1.5)&(np.abs((xx-yy)%42-21)<6)&(a==0);delta+=mask*9
  rgb=np.uint8(np.clip(base+delta[...,None],0,255));im=Image.fromarray(rgb);d=ImageDraw.Draw(im)
  if family in ('hull','paint','bulkhead','metal','brushed','deck'):
   for i in range(125 if family=='hull' else 60):
    x,y=rng.integers(3,N-3,2);L=int(rng.integers(2,24));val=tuple(np.uint8(np.clip(base+rng.choice([-26,-15,15,26]),0,255)));d.line((int(x),int(y),int(min(N-1,x+L)),int(y+1)),fill=val,width=1)
  if family=='hull':
   for i in range(12):
    x,y=rng.integers(5,N-5,2);rr=int(rng.integers(1,4));d.ellipse((x-rr,y-rr,x+rr,y+rr),fill=tuple(np.uint8(np.clip(base-28,0,255))))
  im.save(path)
 elif family in ('galaxy','console'):
  im=Image.new('RGB',(N,N),(5,15,24));d=ImageDraw.Draw(im);d.rectangle((9,9,502,502),outline=(38,112,150),width=4)
  for i in range(20,500,32):d.line((i,30,i,480),fill=(11,35,50));d.line((30,i,480,i),fill=(11,35,50))
  d.text((25,20),'NAV / ASTROGATION' if family=='galaxy' else 'SYSTEMS / DIAGNOSTIC',font=font(25),fill=(111,221,247))
  if family=='galaxy':
   for j in range(65):
    x,y=rng.integers(42,470,2);d.ellipse((x,y,x+2,y+2),fill=(90,146,178))
   for r in (45,90,135,180):d.ellipse((256-r,260-r,256+r,260+r),outline=(23,91,124),width=2)
   pts=[(102,178),(190,309),(262,212),(359,280),(411,129)]
   d.line(pts,fill=(72,199,231),width=3)
   for j,(x,y) in enumerate(pts):d.ellipse((x-8,y-8,x+8,y+8),outline=(240,175,78),width=3);d.text((x+11,y-10),f'{j+1:02}',font=font(15),fill=(119,223,255))
  else:
   for j in range(7):
    y=92+j*49;d.text((28,y),f'BUS {j+1:02}',font=font(20),fill=(100,198,222));d.rectangle((152,y+2,470,y+19),outline=(38,115,143));d.rectangle((155,y+5,155+int(rng.integers(90,307)),y+16),fill=(29,151,166))
  d.text((25,469),'LINK ACTIVE   00:17:42',font=font(19),fill=(110,214,234));im.save(path)
 else:raise ValueError(family)
# SDF fallback material + PBR map. UV-mapped Collada uses one mesh per material per link.
def dae(path,tri,uv):
 n=len(tri);vertices=tri.reshape(-1,3);normal=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]);normal/=np.maximum(np.linalg.norm(normal,axis=1,keepdims=True),1e-15);normal=np.repeat(normal,3,axis=0);uv=uv.reshape(-1,2);q=lambda a:' '.join(f'{x:.6g}' for x in a.ravel());count=len(vertices);idx=np.arange(count);indices=' '.join(str(i) for i in np.repeat(idx,3))
 def src(name,a,params):return f'<source id="{name}"><float_array id="{name}-array" count="{a.size}">{q(a)}</float_array><technique_common><accessor source="#{name}-array" count="{count}" stride="{len(params)}">'+''.join(f'<param name="{p}" type="float"/>' for p in params)+'</accessor></technique_common></source>'
 txt='<?xml version="1.0" encoding="utf-8"?>\n<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1"><asset><contributor><authoring_tool>Procedural environment build</authoring_tool></contributor><created>2026-12-08T00:00:00Z</created><modified>2026-12-08T00:00:00Z</modified><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset><library_geometries><geometry id="mesh" name="mesh"><mesh>'+src('positions',vertices,'XYZ')+src('normals',normal,'XYZ')+src('uvs',uv,'ST')+f'<vertices id="vertices"><input semantic="POSITION" source="#positions"/></vertices><triangles count="{n}"><input semantic="VERTEX" source="#vertices" offset="0"/><input semantic="NORMAL" source="#normals" offset="1"/><input semantic="TEXCOORD" source="#uvs" offset="2" set="0"/><p>{indices}</p></triangles></mesh></geometry></library_geometries><library_visual_scenes><visual_scene id="Scene"><node id="model"><instance_geometry url="#mesh"/></node></visual_scene></library_visual_scenes><scene><instance_visual_scene url="#Scene"/></scene></COLLADA>'
 path.write_text(txt)
def get_uv(t,family):
 if family in ('galaxy','console'):
  spans=np.ptp(t.reshape(-1,3),axis=0);axes=np.argsort(spans)[-2:];axes=sorted(axes);u=t[:,:,axes];lo=u.reshape(-1,2).min(0);hi=u.reshape(-1,2).max(0);return (u-lo)/np.maximum(hi-lo,1e-6)
 norm=np.abs(np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]));dominant=np.argmax(norm,axis=1);u=np.zeros((len(t),3,2));scale={'concrete':3.0,'hull':1.5,'deck':.65,'bulkhead':1.4,'fabric':.3,'glass':1.8}.get(family,1.0)
 for a,axes in enumerate(((1,2),(0,2),(0,1))):
  mask=dominant==a;u[mask]=t[mask][:,:,list(axes)]/scale
 return u
stats={};preview={}
for f in sorted(M.glob('*/model.sdf')):
 n=f.parent.name;t=ET.parse(OUT/n/'geometry.xml');meshdir=f.parent/'meshes';meshdir.mkdir(exist_ok=True);texdir=f.parent/'materials'/'textures';texdir.mkdir(parents=True,exist_ok=True);old=0;new=0;nt=0;preview[n]=[]
 for l in t.findall('.//link'):
  vs=l.findall('visual');old+=len(vs);groups=collections.defaultdict(list)
  for v in vs:
   name=v.get('name');family=v.attrib.pop('_family','metal');c=tuple(round(float(a),3) for a in (v.findtext('material/diffuse') or '.5 .5 .5 1').split()[:3]);em=tuple(round(float(a),3) for a in (v.findtext('material/emissive') or '0 0 0 1').split()[:3]);
   if max(em)>0:family='emissive'
   if family=='metal' and ('luminaire' in name or 'fixture' in name or 'column_light' in name):family='emissive';em=c
   # screens separated so their UV bounds do not span multiple props
   key=(c,em,family,name if family in ('console','galaxy') else '')
   groups[key].append(geom(v).triangles.copy());l.remove(v)
  for i,((c,em,family,unique),meshes) in enumerate(groups.items()):
   tr=np.concatenate(meshes);valid=np.linalg.norm(np.cross(tr[:,1]-tr[:,0],tr[:,2]-tr[:,0]),axis=1)>1e-10;tr=tr[valid];
   if not len(tr):continue
   name=f'batch_{l.get("name")}_{i:03d}';fn=name+'.dae';dae(meshdir/fn,tr,get_uv(tr,family));v=e(l,'visual',name=name);e(e(e(v,'geometry'),'mesh'),'uri',f'model://{n}/meshes/{fn}');m=e(v,'material');e(m,'ambient',fmt((*c,1)));e(m,'diffuse',fmt((*c,1)));e(m,'specular','0.20 0.20 0.20 1');
   if family=='emissive':e(m,'emissive',fmt((*em,1)))
   else:
    tex='{}_{}.png'.format(family,'_'.join(str(int(a*255)) for a in c));p=texdir/tex
    if not p.exists():texture(p,c,family)
    # The scalar values are deliberately less metallic on painted surfaces.
    metal=e(e(m,'pbr'),'metal');e(metal,'albedo_map',f'model://{n}/materials/textures/{tex}');e(metal,'metalness',{'hull':.28,'paint':.16,'concrete':.03,'fabric':.0,'glass':.20,'bulkhead':.24,'deck':.32,'galaxy':.0,'console':.0}.get(family,.48));e(metal,'roughness',{'hull':.53,'paint':.64,'concrete':.88,'fabric':.91,'glass':.24,'bulkhead':.65,'deck':.74,'galaxy':.40,'console':.40}.get(family,.50))
    if family in ('console','galaxy'):e(m,'emissive','0.04 0.11 0.16 1')
   new+=1;nt+=len(tr);preview[n].append((tr+pose(l)[:3],c,em))
  # Existing lights must follow visual children? SDFormat parser accepts elements regardless order.
 t.getroot().set('version','1.10');ET.indent(t,space='  ');t.write(f,encoding='utf-8',xml_declaration=True)
 config=ET.parse(f.parent/'model.config');config.find('sdf').set('version','1.10');config.find('version').text='2.0';ET.indent(config);config.write(f.parent/'model.config',encoding='utf-8',xml_declaration=True)
 stats[n]={'input_visuals':old,'batched_visuals':new,'triangles':nt,'collisions':len(t.findall('.//collision')),'lights':len(t.findall('.//light'))}
 print(n,stats[n],flush=True)
# save preview input for geometry inspection outside simulation
import pickle
# Preview data is deliberately not written during asset rebuild.
(ROOT.parent/'geometry_statistics.json').write_text(json.dumps(stats,indent=2))
