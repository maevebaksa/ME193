"""Preserve historical release notes while clearly withdrawing obsolete physics."""
import json
import os
import urllib.request

def main():
    repo=os.environ['GITHUB_REPOSITORY'];token=os.environ['GH_TOKEN']
    headers={'Authorization':'Bearer '+token,'Accept':'application/vnd.github+json','X-GitHub-Api-Version':'2022-11-28'}
    for tag,reason in [('v0.3.1','This version held the feet rigidly.'),('v0.4.0','This version omitted bracket interference and allowed the rear feet to invert.')]:
        url=f'https://api.github.com/repos/{repo}/releases/tags/{tag}'
        with urllib.request.urlopen(urllib.request.Request(url,headers=headers),timeout=30) as response:release=json.load(response)
        marker='> **Superseded simulation physics.**'
        body=release.get('body') or ''
        if body.startswith(marker):continue
        note=f'{marker} {reason} Its gait speeds are historical simulation measurements, not current evidence for the physical robot. Use [v0.5.0 and the corrected Milestone downloads](https://github.com/{repo}/releases/tag/v0.5.0), which model gravity-aligned feet and CAD-derived bracket limits.'
        request=urllib.request.Request(f'https://api.github.com/repos/{repo}/releases/{release["id"]}',headers=headers,
            data=json.dumps({'body':note+'\n\n'+body}).encode(),method='PATCH')
        with urllib.request.urlopen(request,timeout=30) as response:response.read()
        print('Marked historical physics:',tag)

if __name__=='__main__':main()
