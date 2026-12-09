import pathlib, xml.etree.ElementTree as E
import numpy as np
from PIL import Image
from scipy.ndimage import gaussian_filter
P=pathlib.Path(__file__).resolve().parents[1]/'t3_m4_gazebo/models';N=512;Y,X=np.mgrid[:N,:N];rng=np.random.default_rng(737)
for f in P.glob('*/model.sdf'):
 t=E.parse(f);d=f.parent/'materials/textures';families=set()
 for metal in t.findall('.//pbr/metal'):
  uri=metal.findtext('albedo_map');family=pathlib.Path(uri).name.split('_')[0]
  if family not in ('hull','bulkhead','deck','concrete','brushed','paint','fabric'):continue
  if family not in families:
   families.add(family);noise=rng.normal(0,1,(N,N));coarse=gaussian_filter(noise,9,mode='wrap');coarse/=coarse.std();fine=gaussian_filter(noise,1.3,mode='wrap');fine/=fine.std();h=.10*fine+.06*coarse
   if family=='deck':
    # Subtle raised, alternating lozenge tread; periodic in both UV axes.
    u=(X+Y)%32;v=(X-Y)%64;mask=((np.abs(u-16)<3)&(np.abs(v-32)<10));h+=gaussian_filter(mask.astype(float),1.15,mode='wrap')*1.8
   elif family=='brushed':h+=.09*np.sin(Y*2*np.pi/8)
   elif family=='fabric':h+=.16*np.sin(X*2*np.pi/8)*np.sin(Y*2*np.pi/8)
   gy=(np.roll(h,-1,0)-np.roll(h,1,0))/2;gx=(np.roll(h,-1,1)-np.roll(h,1,1))/2;n=np.dstack((-gx,gy,np.ones_like(gx)));n/=np.linalg.norm(n,axis=2,keepdims=True);Image.fromarray(np.uint8(np.clip((n*.5+.5)*255,0,255))).save(d/f'{family}_normal.png')
   rough={'hull':.53,'bulkhead':.65,'deck':.74,'concrete':.88,'brushed':.5,'paint':.64,'fabric':.91}[family];r=np.uint8(np.clip((rough+.035*coarse+.012*fine)*255,0,255));Image.fromarray(r).convert('RGB').save(d/f'{family}_roughness.png')
  for tag,suffix in [('normal_map','normal'),('roughness_map','roughness')]:E.SubElement(metal,tag).text=f'model://{f.parent.name}/materials/textures/{family}_{suffix}.png'
 E.indent(t,space='  ');t.write(f,encoding='utf-8',xml_declaration=True)
