#!/usr/bin/env python3
from pathlib import Path
from xml.etree import ElementTree as ET
from collections import Counter
import math, struct, sys, re

root = Path(__file__).resolve().parent / 't3_m4_gazebo'
models = root / 'models'
ns = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}
errors = []
counts = Counter()

def check(condition, message):
    if not condition:
        errors.append(message)

def local_uri(uri, parent):
    if uri.startswith('model://'):
        return models / uri[len('model://'):]
    return parent / uri

for file in sorted(list(models.glob('*/model.sdf')) + list((root / 'worlds').glob('*.sdf'))):
    tree = ET.parse(file)
    counts['sdf_documents'] += 1
    for tag in ('uri', 'albedo_map', 'normal_map', 'roughness_map', 'metalness_map'):
        for element in tree.findall(f'.//{tag}'):
            uri = element.text.strip()
            if uri.startswith('model://'):
                p = local_uri(uri, file.parent)
                check(p.exists(), f'{file}: missing {uri}')
                if p.is_dir():
                    check((p / 'model.config').exists() and (p / 'model.sdf').exists(), f'{file}: incomplete model {uri}')
                counts['local_references'] += 1
    for node in tree.iter():
        by_tag = Counter((child.tag, child.get('name') or child.findtext('name')) for child in node if child.get('name') is not None or (child.tag == 'include' and child.findtext('name')))
        for name, n in by_tag.items():
            check(n == 1, f'{file}: duplicate name {name}')
        if node.tag == 'pose':
            try:
                numbers = [float(v) for v in node.text.split()]
                check(len(numbers) == 6 and all(math.isfinite(v) for v in numbers), f'{file}: invalid pose {node.text}')
            except Exception:
                errors.append(f'{file}: malformed pose')
        if node.tag in ('visual', 'collision'):
            counts[node.tag] += 1
            check(node.find('geometry') is not None, f'{file}: geometry missing in {node.get("name")}')
    if file.name == 'model.sdf':
        cfg = ET.parse(file.parent / 'model.config').getroot()
        check(cfg.findtext('sdf') == 'model.sdf', f'{file}: invalid model.config')
    elif file.name.startswith('hangar'):
        check(tree.find('world').get('name') == file.stem, f'{file}: launch world name mismatch')
        plugins = {p.get('filename') for p in tree.findall('.//world/plugin')}
        for name in ('physics', 'user-commands', 'scene-broadcaster', 'imu', 'sensors'):
            check(f'gz-sim-{name}-system' in plugins, f'{file}: missing plugin {name}')
        check(tree.findtext('.//render_engine') == 'ogre2', f'{file}: incorrect rendering engine')

for file in models.rglob('*.dae'):
    d = ET.parse(file).getroot()
    counts['collada_meshes'] += 1
    check(d.findtext('c:asset/c:up_axis', namespaces=ns) == 'Z_UP', f'{file}: up axis')
    for source in d.findall('.//c:source', ns):
        a = source.find('c:float_array', ns)
        ac = source.find('c:technique_common/c:accessor', ns)
        check(a is not None and ac is not None, f'{file}: missing array/accessor')
        if a is None or ac is None:
            continue
        values = a.text.split()
        check(len(values) == int(a.get('count')) == int(ac.get('count')) * int(ac.get('stride')), f'{file}: inconsistent array lengths')
        check(all(math.isfinite(float(x)) for x in values), f'{file}: nonfinite vertex data')
    tr = d.find('.//c:triangles', ns)
    n = int(tr.get('count'))
    indices = [int(x) for x in tr.findtext('c:p', namespaces=ns).split()]
    check(len(indices) == n * 9 and min(indices) >= 0 and max(indices) < n * 3, f'{file}: invalid triangle indices')
    counts['visual_triangles'] += n

for file in models.rglob('*.stl'):
    data = file.read_bytes()
    n = struct.unpack('<I', data[80:84])[0]
    check(len(data) == 84 + n * 50, f'{file}: invalid binary STL')
    counts['stl_meshes'] += 1

for file in models.rglob('*.png'):
    data = file.read_bytes()
    check(data[:8] == b'\x89PNG\r\n\x1a\n' and len(data) > 100, f'{file}: invalid PNG')
    counts['textures'] += 1

for k, v in sorted(counts.items()):
    print(f'{k}: {v}')
if errors:
    print('\nFAIL:\n' + '\n'.join(errors))
    sys.exit(1)
print('\nPASS: XML, resource references, local mesh arrays, texture headers, world names and plugin declarations.')
print('Not a substitute for gz sdf -k or live Gazebo physics / rendering tests.')
