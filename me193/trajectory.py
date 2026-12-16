"""Portable periodic joint keyframes, shared by simulator and robot runtime."""
import bisect
import math


def validate_trajectory(gait):
    descriptor=gait['trajectory']
    if not isinstance(descriptor,dict):raise ValueError('Trajectory descriptor must be an object')
    frames=descriptor.get('frames')
    if 'paddle' in gait:raise ValueError('Choose exactly one trajectory representation')
    if not isinstance(frames,list) or not 4<=len(frames)<=256:
        raise ValueError('Trajectory requires 4..256 periodic frames')
    period=descriptor.get('period_s')
    if isinstance(period,bool) or not isinstance(period,(int,float)) or not math.isfinite(period) or not math.isclose(period,1/gait['frequency_hz']):
        raise ValueError('Trajectory period must match gait frequency')
    previous=-1.
    fixed={n for n in gait['joints'] if n.startswith(('rl_','rr_','arm_'))}
    for frame in frames:
        if not isinstance(frame,dict):raise ValueError('Trajectory frames must be objects')
        phase=frame.get('phase');positions=frame.get('positions')
        if isinstance(phase,bool) or not isinstance(phase,(int,float)) or not math.isfinite(phase) or not previous<phase<1:
            raise ValueError('Frame phases must strictly increase in [0,1)')
        previous=phase
        if not isinstance(positions,dict) or set(positions)!=set(gait['joints']):
            raise ValueError('Every frame must specify every gait joint')
        for name,value in positions.items():
            spec=gait['joints'][name]
            if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or abs(value-spec['offset_rad'])>spec['amplitude_rad']+1e-10:
                raise ValueError('Trajectory exceeds its declared envelope')
            if descriptor.get('front_only') and name in fixed and value!=frames[0]['positions'][name]:
                raise ValueError('Front-only trajectory must keep rear and arm targets fixed')
    if frames[0]['phase']!=0:raise ValueError('First frame must start at phase zero')
    return gait


def sample_trajectory(gait,t,command='forward'):
    if not math.isfinite(t):raise ValueError('Trajectory time must be finite')
    if command not in ('forward','backward','left','right'):raise ValueError('Unknown trajectory command')
    frames=gait['trajectory']['frames'];phases=[f['phase'] for f in frames];result={}
    pivot=gait.get('metadata',{}).get('pivot_direction')
    for name in gait['joints']:
        reverse=command=='backward' or (command=='left' and name.startswith(('fl_','rl_'))) or (command=='right' and name.startswith(('fr_','rr_')))
        # A pivot already encodes counter-travel. Reverse the entire cycle
        # for the other direction so both supporting legs stay synchronized.
        if pivot in ('left','right') and command in ('left','right'):
            reverse=command!=pivot
        source=name
        # The local outward axes already reflect fore/aft geometry. Exchange
        # paths before applying physical leg trims and feedback on the Pi.
        if command=='backward' and gait.get('metadata',{}).get('inverted') and not pivot:
            reverse=False
            if name.startswith(('fl_', 'fr_', 'rl_', 'rr_')):
                source=('r' if name[0]=='f' else 'f')+name[1:]
        if reverse and pivot and gait['metadata'].get('mirror_pivot'):
            # Reversing time would bank outward and delay the turning stroke.
            if name.startswith(('fl_', 'fr_', 'rl_', 'rr_')):
                source=name[0]+('r' if name[1]=='l' else 'l')+name[2:]
            reverse=False
        phase=(((-1 if reverse else 1)*t*gait['frequency_hz']))%1
        i=bisect.bisect_right(phases,phase)-1;j=(i+1)%len(frames)
        end=phases[j] if j else 1.
        ratio=(phase-phases[i])/(end-phases[i])
        a=frames[i]['positions'][source];b=frames[j]['positions'][source]
        result[name]=a+(b-a)*ratio
    return result
