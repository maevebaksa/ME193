"""Independent qualification of existing long trials, without resimulation."""
import json,math
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]

def classify(metrics):
    reasons=[]
    if metrics.get('duration_s',0)<60:reasons.append('shorter than 60 s')
    if metrics.get('fallen') is not False:reasons.append('fallen or fall status missing')
    for key in ('phase_aligned_base_speed_m_s','phase_aligned_speed_m_s','speed_m_s'):
        value=metrics.get(key)
        if not isinstance(value,(int,float)) or not math.isfinite(value) or value<=0:reasons.append(key+' not positive or missing')
    heading=metrics.get('final_heading_change_deg')
    if not isinstance(heading,(int,float)) or not math.isfinite(heading):reasons.append('heading unavailable')
    elif abs(heading)>15:reasons.append('heading exceeds 15 degrees')
    dx=metrics.get('forward_displacement_m');dy=metrics.get('lateral_displacement_m')
    if not isinstance(dx,(int,float)) or not isinstance(dy,(int,float)) or not math.isfinite(dx+dy):reasons.append('displacement unavailable')
    elif abs(dy)>max(.02,.2*dx):reasons.append('lateral drift exceeds tolerance')
    return reasons

def main():
    results=[];seen=set()
    def walk(value,path):
        if isinstance(value,dict):
            if value.get('model_id','').startswith('me193-cad') and value.get('duration_s',0)>=60 and 'speed_m_s' in value:
                signature=json.dumps(value,sort_keys=True)
                if signature not in seen:
                    seen.add(signature);reasons=classify(value)
                    results.append(dict(source=path,qualifies_straight=not reasons,reasons=reasons,metrics={k:value.get(k) for k in ('duration_s','fallen','speed_cm_s','phase_aligned_base_speed_m_s','phase_aligned_speed_m_s','final_heading_change_deg','forward_displacement_m','lateral_displacement_m','paddle_slew_rad_s')}))
            else:
                for key,item in value.items():walk(item,path+'#'+key)
        elif isinstance(value,list):
            for index,item in enumerate(value):walk(item,path+'#'+str(index))
    for folder in ('cad_cartesian','cad_runs_sustained','cad_runs','cad_runs_sliding','cad_multiobjective','cad_optimization','cad_cartesian_optimization','cad_cartesian_refinement'):
        for file in (ROOT/'artifacts'/folder).rglob('*.json'):
            try:walk(json.loads(file.read_text()),str(file.relative_to(ROOT)))
            except (json.JSONDecodeError,UnicodeError):pass
    output=dict(criteria='60 s; upright; positive phase-aligned base and COM and overall COM speed; abs heading<=15 deg; abs lateral<=max(.02m,.2*forward displacement)',results=results,qualified_count=sum(r['qualifies_straight'] for r in results))
    (ROOT/'artifacts/cad_validation/long_run_classification.json').write_text(json.dumps(output,indent=2))
    for r in results:print(r['source'],r['qualifies_straight'],r['metrics'],r['reasons'])
    print('total',len(results),'qualified',output['qualified_count'])
if __name__=='__main__':main()

