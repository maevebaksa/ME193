"""Publish a separate prerelease; never change the original latest gait channel."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import ssl
import urllib.error
import urllib.parse
import urllib.request


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--tag',required=True);p.add_argument('--notes',required=True)
    p.add_argument('--repo',default='maevebaksa/ME193');p.add_argument('assets',nargs='+')
    a=p.parse_args()
    if not a.tag.startswith('research-timed-6v-'): raise ValueError('Use a separate research tag')
    paths=[Path(x) for x in a.assets]
    if len({x.name for x in paths})!=len(paths) or not all(x.is_file() for x in paths):
        raise ValueError('Assets must exist and have unique filenames')
    token=os.environ.get('GH_TOKEN')
    if not token:
        result=subprocess.run(['git','credential','fill'],input='protocol=https\nhost=github.com\n\n',text=True,capture_output=True,check=True,
            env=dict(os.environ,GIT_TERMINAL_PROMPT='0',GCM_INTERACTIVE='Never'))
        credentials=dict(line.split('=',1) for line in result.stdout.splitlines() if '=' in line)
        token=credentials.get('password')
    if not token: raise RuntimeError('No GitHub credential available')
    try:
        import truststore
        context=truststore.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
    except ImportError:
        context=ssl.create_default_context()
    headers={'Authorization':'Bearer '+token,'Accept':'application/vnd.github+json','X-GitHub-Api-Version':'2022-11-28'}
    def request(url,body=None,method=None,content_type='application/json'):
        parsed=urllib.parse.urlparse(url)
        if parsed.scheme!='https' or parsed.hostname not in ('api.github.com','uploads.github.com'):
            raise ValueError('Unexpected GitHub endpoint')
        data=json.dumps(body).encode() if isinstance(body,dict) else body
        req=urllib.request.Request(url,data=data,method=method,headers=dict(headers,**{'Content-Type':content_type}))
        with urllib.request.urlopen(req,timeout=300,context=context) as response: return json.load(response)
    base='https://api.github.com/repos/'+a.repo
    commit=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip()
    try: release=request(base+'/releases/tags/'+urllib.parse.quote(a.tag,safe=''))
    except urllib.error.HTTPError as exc:
        if exc.code!=404: raise
        release=request(base+'/releases',dict(tag_name=a.tag,target_commitish=commit,
            name='ME193: separate 6 V timed-command research',body=Path(a.notes).read_text(encoding='utf-8'),
            draft=False,prerelease=True,make_latest='false'))
    if not release['prerelease']: raise ValueError('Refuse to alter a normal release')
    if release['target_commitish']!=commit: raise ValueError('Existing release refers to another commit; use a new tag')
    existing={x['name']:x for x in release['assets']}
    for path in paths:
        digest='sha256:'+hashlib.sha256(path.read_bytes()).hexdigest()
        if path.name in existing:
            if existing[path.name].get('digest')!=digest: raise ValueError('Existing asset differs; use a new tag')
            print('Already backed up:',path.name);continue
        uploaded=request(release['upload_url'].split('{')[0]+'?name='+urllib.parse.quote(path.name),path.read_bytes(),method='POST',content_type='application/zip' if path.suffix=='.zip' else 'application/octet-stream')
        if uploaded['size']!=path.stat().st_size or uploaded.get('digest')!=digest:
            raise ValueError('Uploaded asset digest/size failed verification')
        print('Verified upload:',path.name,uploaded['browser_download_url'])
    print('Separate prerelease:',release['html_url'])


if __name__=='__main__': main()
