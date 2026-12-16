"""Numbered fixed-foot library shared by the Pi and Deck."""
import hashlib
import json
from pathlib import Path

from me193.foot_diagnostics import LEGS
from me193.shared import validate_gait

WALKS = {
    'supported-crawl': '01  Supported crawl',
    'recovered-crawl': '02  Recovered crawl',
    'manual-baseline': '03  Slow crawl',
    'four-leg-fast': '04  Straight trot',
    'four-leg-speed': '05  Speed trot',
    'four-leg-high-clearance': '06  Supported trot',
    'tall-trot': '07  Tall trot',
    'quick-trot': '08  Quick trot',
    'pivot-left': '09  Pivot left',
    'pivot-right': '10  Pivot right',
    'bank-left': '11  Bank left',
    'bank-right': '12  Bank right',
    'banked-pivot': '13  Banked pivot',
    'low-roll': '14  Low roll',
    'split-trot': '15  Split trot',
    'level-trot': '16  Level trot',
    'stride-trot': '17  Stride trot',
    'simple-crawl': '18  Simple crawl',
    'dog-paddle': '19  Dog paddle',
    'inverted-trot': '20  Inverted trot',
    'inverted-d': '21  Inverted D',
    'inverted-fast': '22  Inverted fast D',
    'inverted-pivot': '23  Inverted pivot',
    'inverted-traction': '24  Inverted traction',
    'inverted-tight': '25  Inverted tight pivot',
    'inverted-wide': '26  Inverted wide D',
    'inverted-high': '27  Inverted high D',
    'inverted-long': '28  Inverted long D',
    'inverted-high-pivot': '29  Inverted high pivot',
    'inverted-arc': '30  Inverted arc',
    'inverted-tucked': '31  Inverted rear tuck',
    'inverted-steady': '32  Inverted steady D',
    'inverted-drive': '33  Inverted drive D',
    'inverted-split': '34  Inverted split pivot',
    'inverted-counter': '35  Inverted counter pivot',
    'inverted-glide': '36  Inverted glide D',
    'inverted-low-pivot': '37  Inverted low pivot',
    'inverted-compact-pivot': '38  Inverted compact pivot',
    'inverted-clear': '39  Inverted clear D',
    'inverted-reach': '40  Inverted reach D',
    'inverted-sweep': '41  Inverted sweep pivot',
    'inverted-broad': '42  Inverted broad pivot',
    'inverted-sweep-walk': '43  Inverted sweep walk',
    'inverted-short-sweep': '44  Inverted short sweep',
    'inverted-wide-plus': '45  Inverted wide plus',
    'inverted-low-sweep': '46  Inverted low sweep',
}



INVERTED_IDS = frozenset('hardware-outward120-'+slug for slug in WALKS if slug.startswith('inverted-'))


def fingerprint(gait):
    # Generated IK may differ in the final floating-point bits across CPUs.
    def stable(value):
        if isinstance(value, float):
            return round(value, 11)
        if isinstance(value, dict):
            return {k:stable(v) for k,v in value.items()}
        if isinstance(value, list):
            return [stable(v) for v in value]
        return value
    data = json.dumps(stable(gait), sort_keys=True, allow_nan=False)
    return hashlib.sha256(data.encode()).hexdigest()


def compatible(gait, config):
    if gait['model_id'] != config['model_id']:
        return False
    if gait.get('metadata', {}).get('target_slew_rad_s', 0) > config.get('gait_slew_rad_s', 1.) + 1e-9:
        return False
    for name, wave in gait['joints'].items():
        joint = config['joints'].get(name)
        center, radius = wave['offset_rad'], wave['amplitude_rad']
        if not joint or center-radius < joint['min_rad'] or center+radius > joint['max_rad']:
            return False
    return True


def fixed_foot_catalog(directory, config):
    # Read only canonical filenames. Old hash-named uploads may have the same ID.
    for slug, label in WALKS.items():
        try:
            gait = validate_gait(json.loads((Path(directory)/(slug+'.json')).read_text(encoding='utf8')))
            if gait['id'] != 'hardware-outward120-'+slug or not compatible(gait, config):
                continue
            if not all(leg+'_'+joint in gait['joints'] for leg in LEGS for joint in ('hip','knee')):
                continue
            fingerprint(gait)
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            continue
        yield label, gait


def can_pair(walk, pivot):
    if not walk or not pivot:
        return False
    return (walk['model_id'] == pivot['model_id'] == 'me193-hardware-outward120-v2'
            and 'trajectory' in walk and 'trajectory' in pivot
            and not walk.get('metadata', {}).get('pivot_direction')
            and not walk.get('metadata', {}).get('bank_direction')
            and pivot.get('metadata', {}).get('pivot_direction') in ('left','right')
            and pivot['metadata'].get('allow_turning') is True
            and (walk['id'] in INVERTED_IDS) == (pivot['id'] in INVERTED_IDS))
