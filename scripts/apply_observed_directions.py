"""Apply the owner's December 9 mounting-direction correction once per servo.

Stop me193-robot before using this script. It edits private calibration only and
does not communicate with motors. Repeating the same correction is a no-op.
"""
import argparse
import copy
import json
import os
from pathlib import Path
import secrets
import shutil

PATCH = 'owner_mounting_2026_12_09'


def apply_patch(path, ids):
    from me193.robot.hardware import validate_config
    path = Path(path)
    original = json.loads(path.read_text(encoding='utf-8'))
    updated = copy.deepcopy(original)
    validate_config(updated)
    requested = set(ids)
    joints = {joint['id']: joint for joint in updated['joints'].values()}
    if not requested or not requested <= joints.keys():
        raise ValueError('Every requested servo ID must exist in the current configuration')
    applied = updated.setdefault('direction_corrections', {}).setdefault(PATCH, [])
    changed = sorted(requested - set(applied))
    if not changed:
        return [], None
    for identity in changed:
        joints[identity]['direction'] *= -1
    applied.extend(changed)
    validate_config(updated)
    suffix = secrets.token_hex(6)
    backup = path.with_name(path.name + '.backup-directions-' + suffix)
    shutil.copy2(path, backup)
    temporary = path.with_name(path.name + '.tmp-' + suffix)
    try:
        with temporary.open('x', encoding='utf-8') as handle:
            os.chmod(temporary, 0o600)
            json.dump(updated, handle, indent=2)
            handle.write('\n')
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)
    return changed, backup


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default='configs/robot.local.json')
    parser.add_argument('--ids', type=int, nargs='+', default=[11, 12, 21, 42, 51, 52])
    args = parser.parse_args()
    changed, backup = apply_patch(args.config, args.ids)
    print('Reversed IDs:', ', '.join(map(str, changed)) if changed else 'already applied')
    if backup: print('Previous configuration:', backup)
    print('Centers, joint limits, and all other motor directions were preserved. No motor moved.')
