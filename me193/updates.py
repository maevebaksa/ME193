"""GitHub release distribution: check automatically, install gaits atomically.

Release assets: manifest.json and gaits.json. Gaits are data, never code.
Software source updates are staged separately by scripts/update-software.sh.
"""
import hashlib
import json
import os
from pathlib import Path
import re
import ssl
import tempfile
import urllib.request
from .shared import validate_gait

MAX_BYTES = 2_000_000

def _get(url):
    if not url.startswith('https://'):
        raise ValueError('HTTPS required')
    headers = {'Accept': 'application/vnd.github+json', 'User-Agent': 'ME193-Updater/1'}
    token = os.environ.get('ME193_GITHUB_TOKEN')
    if token and url.startswith('https://api.github.com/'):
        headers['Authorization'] = 'Bearer ' + token
    try:
        import truststore
        context=truststore.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
    except ImportError:
        context=ssl.create_default_context()
    with urllib.request.urlopen(urllib.request.Request(url, headers=headers), timeout=15, context=context) as response:
        data = response.read(MAX_BYTES + 1)
    if len(data) > MAX_BYTES:
        raise ValueError('Release asset exceeds 2 MB limit')
    return data

def check_release(repo):
    if not re.fullmatch(r'[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+', repo):
        raise ValueError('Repository must be owner/name')
    release = json.loads(_get(f'https://api.github.com/repos/{repo}/releases/latest'))
    return {'tag':release['tag_name'], 'url':release['html_url'], 'assets':
            {a['name']:a['browser_download_url'] for a in release.get('assets',[])}}

def download_gaits(repo, destination, model_id):
    release = check_release(repo)
    assets = release['assets']
    for name in ('manifest.json', 'gaits.json'):
        expected = f'https://github.com/{repo}/releases/download/'
        if not assets.get(name, '').startswith(expected):
            raise ValueError(f'Missing or invalid release asset {name}')
    manifest = json.loads(_get(assets['manifest.json']))
    filename=manifest.get('models',{}).get(model_id,'gaits.json')
    if not isinstance(filename,str) or not re.fullmatch(r'[A-Za-z0-9_-]+\.json',filename):
        raise ValueError('Invalid model bundle filename')
    if not assets.get(filename,'').startswith(f'https://github.com/{repo}/releases/download/'):
        raise ValueError('Missing model gait bundle')
    data = _get(assets[filename])
    if hashlib.sha256(data).hexdigest() != manifest.get('sha256',{}).get(filename):
        raise ValueError('Gait checksum mismatch')
    bundle = json.loads(data)
    if bundle.get('schema_version') != 1 or not isinstance(bundle.get('gaits'), list) or not 1 <= len(bundle['gaits']) <= 100:
        raise ValueError('Invalid gait bundle')
    gaits = [validate_gait(g) for g in bundle['gaits']]
    if any(g['model_id'] != model_id for g in gaits):
        raise ValueError('Gait model does not match robot')
    if len({g['id'] for g in gaits}) != len(gaits):
        raise ValueError('Duplicate gait IDs')
    destination = Path(destination)
    destination.mkdir(parents=True, exist_ok=True)
    paths = []
    for gait in gaits:
        target = destination / (gait['id']+'.json')
        fd, temp = tempfile.mkstemp(dir=destination, suffix='.tmp')
        try:
            with os.fdopen(fd,'w',encoding='utf-8') as stream:
                json.dump(gait, stream, indent=2)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temp, target)
        finally:
            if os.path.exists(temp): os.unlink(temp)
        paths.append(target)
    return paths

def build_bundle(paths, destination, additional_paths=()):
    destination = Path(destination)
    destination.mkdir(parents=True, exist_ok=True)
    gaits = [validate_gait(json.loads(Path(p).read_text(encoding='utf-8'))) for p in paths]
    if not gaits or len({g['id'] for g in gaits}) != len(gaits):
        raise ValueError('Supply one or more uniquely named gaits')
    data = json.dumps({'schema_version':1,'gaits':gaits}, indent=2).encode()
    (destination/'gaits.json').write_bytes(data)
    manifest={'schema_version':1,'sha256':{'gaits.json':hashlib.sha256(data).hexdigest()},'models':{g['model_id']:'gaits.json' for g in gaits}}
    groups={}
    for p in additional_paths:
        gait=validate_gait(json.loads(Path(p).read_text(encoding='utf-8')))
        groups.setdefault(gait['model_id'],[]).append(gait)
    for model_id,group in groups.items():
        if model_id in manifest['models'] or len({g['id'] for g in group})!=len(group):
            raise ValueError('Additional model bundles must be distinct with unique gait IDs')
        filename=model_id+'-gaits.json'
        payload=json.dumps({'schema_version':1,'gaits':group},indent=2).encode()
        (destination/filename).write_bytes(payload)
        manifest['models'][model_id]=filename
        manifest['sha256'][filename]=hashlib.sha256(payload).hexdigest()
    (destination/'manifest.json').write_text(json.dumps(manifest,indent=2))

if __name__ == '__main__':
    import argparse
    p=argparse.ArgumentParser(description='Build a versioned data-only gait release')
    p.add_argument('gaits',nargs='+'); p.add_argument('--output',default='dist')
    p.add_argument('--additional',nargs='*',default=[])
    args=p.parse_args(); build_bundle(args.gaits,args.output,args.additional)
