#!/usr/bin/env python3
"""Download Ubuntu 24.04 mesa/GL packages and extract them into runs/ubuntu2404."""
import gzip
import io
import os
import re
import subprocess
import sys
import urllib.request

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
ROOT = os.path.join(REPO, 'runs', 'ubuntu2404')
CACHE = os.path.join(REPO, 'runs', 'deb-cache')
os.makedirs(CACHE, exist_ok=True)
BASE = 'http://archive.ubuntu.com/ubuntu/'
POCKETS = [
    ('noble', 'main'), ('noble-updates', 'main'),
    ('noble', 'universe'), ('noble-updates', 'universe'),
]

installed = set(re.findall(r'^Package: (\S+)', open(os.path.join(ROOT, 'var/lib/dpkg/status')).read(), re.M))
available = {}
for pocket, comp in POCKETS:
    url = f'{BASE}dists/{pocket}/{comp}/binary-amd64/Packages.gz'
    try:
        data = gzip.decompress(urllib.request.urlopen(url, timeout=60).read()).decode('utf-8', 'replace')
    except Exception as exc:
        print('skip', url, exc)
        continue
    for stanza in data.split('\n\n'):
        fields = {}
        key = None
        for line in stanza.splitlines():
            if line.startswith(' ') and key:
                fields[key] += '\n' + line.strip()
            elif ': ' in line:
                key, val = line.split(': ', 1)
                fields[key] = val
        name = fields.get('Package')
        if not name:
            continue
        # update -> higher version wins; keep later pockets as overrides
        old = available.get(name)
        if old is None or (pocket.endswith('updates')):
            available[name] = {
                'name': name, 'version': fields.get('Version', ''),
                'filename': fields.get('Filename', ''),
                'depends': (fields.get('Pre-Depends', '') + ', ' + fields.get('Depends', '')).strip(', '),
                'provides': fields.get('Provides', ''),
            }

def dep_names(text):
    out = []
    for part in text.split(','):
        part = part.strip()
        if not part:
            continue
        alts = []
        for alt in part.split('|'):
            alt = alt.strip().split('(')[0].strip().split(':')[0].strip()
            if alt:
                alts.append(alt)
        if alts:
            out.append(alts)
    return out

# include Provides mapping
providers = {}
for p in available.values():
    for prov in p['provides'].split(','):
        pn = prov.strip().split('(')[0].strip().split(':')[0].strip()
        if pn:
            providers.setdefault(pn, p['name'])

targets = ['libglx-mesa0', 'libegl-mesa0', 'libgl1-mesa-dri', 'libglapi-mesa', 'libgbm1', 'libglx0', 'libegl1', 'libglvnd0']
selected = {}
queue = list(targets)
seen = set()
while queue:
    name = queue.pop(0)
    if name in seen:
        continue
    seen.add(name)
    if name in installed:
        continue
    pkg = available.get(name)
    if pkg is None and name in providers:
        pkg = available[providers[name]]
    if pkg is None:
        print('WARNING: cannot resolve package', name)
        continue
    if pkg['name'] in installed:
        continue
    selected[pkg['name']] = pkg
    for alts in dep_names(pkg['depends']):
        choice = None
        for alt in alts:
            if alt in installed or alt in selected or alt in available or alt in providers:
                choice = alt
                break
        if choice:
            if choice not in installed and choice not in selected:
                queue.append(choice)

print('selected', len(selected), 'packages:', sorted(selected))
for name in sorted(selected):
    pkg = selected[name]
    deb = os.path.join(CACHE, os.path.basename(pkg['filename']))
    if not os.path.exists(deb):
        url = BASE + pkg['filename']
        print('fetch', url)
        urllib.request.urlretrieve(url, deb + '.part')
        os.replace(deb + '.part', deb)
    members = subprocess.check_output(['ar', 't', deb], text=True).split()
    data_member = next(m for m in members if m.startswith('data.tar'))
    data = subprocess.check_output(['ar', 'p', deb, data_member])
    if data_member.endswith('.zst'):
        dec = subprocess.run(['/cm/shared/apps/anaconda3/bin/zstd', '-dc'], input=data, stdout=subprocess.PIPE, check=True).stdout
    elif data_member.endswith('.xz'):
        dec = subprocess.run(['xz', '-dc'], input=data, stdout=subprocess.PIPE, check=True).stdout
    elif data_member.endswith('.gz'):
        dec = gzip.decompress(data)
    else:
        dec = data
    subprocess.run(['tar', '-xf', '-', '-C', ROOT], input=dec, check=True)

# EGL vendor json for Mesa
vdir = os.path.join(ROOT, 'usr/share/glvnd/egl_vendor.d')
os.makedirs(vdir, exist_ok=True)
with open(os.path.join(vdir, '50_mesa.json'), 'w') as fh:
    fh.write('{\n    "file_format_version" : "1.0.0",\n    "ICD" : {\n        "library_path" : "libEGL_mesa.so.0"\n    }\n}\n')
print('done')
