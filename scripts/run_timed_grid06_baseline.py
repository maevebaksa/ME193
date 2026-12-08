"""Separate matched comparison of the latest held-reserve qualified forward gait."""
from pathlib import Path
import hashlib
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from scripts import run_timed_baselines as engine

if __name__ == '__main__':
    engine.CASES = {'reserve_forward_grid06': (
        'forward', 'artifacts/cad_motor_reserve_v1/holdouts/forward_grid06_60s/gait.json')}
    engine.main()
    out = Path(sys.argv[sys.argv.index('--out')+1])
    source = Path(__file__).resolve()
    target = out/'sources/scripts'/source.name
    target.parent.mkdir(parents=True,exist_ok=True)
    target.write_bytes(source.read_bytes())
    engine.write(out/'driver_provenance.json', dict(
        source='scripts/'+source.name, sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        case='reserve_forward_grid06',
        note='Distinct latest-qualified forward comparison; earlier speed08 baseline remains unchanged.'))
