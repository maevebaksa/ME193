"""Export slide-ready evidence without making submission or grading claims."""
from pathlib import Path
import json
import xml.etree.ElementTree as ET

def export(out='artifacts/slide_assets',model='models/robot.xml',urdf='models/robot.urdf'):
    import mujoco
    import imageio.v2 as imageio
    from PIL import Image,ImageDraw
    from .gaits import make_gait,sample
    out=Path(out);out.mkdir(parents=True,exist_ok=True)
    m=mujoco.MjModel.from_xml_path(str(Path(model).resolve()));d=mujoco.MjData(m)
    targets=sample(make_gait(),0)
    for name,value in targets.items():d.joint(name).qpos[0]=value
    mujoco.mj_forward(m,d)
    cam=mujoco.MjvCamera();cam.azimuth=135;cam.elevation=-23;cam.distance=1.;cam.lookat[:]=[0,0,.15]
    renderer=mujoco.Renderer(m,height=640,width=960)
    original=m.geom_rgba.copy();root=ET.parse(urdf).getroot();index=[]
    try:
        renderer.update_scene(d,camera=cam);imageio.imwrite(out/'robot_render.png',renderer.render())
        for item in root:
            if item.tag not in ('link','joint'):continue
            name=item.get('name');stem=item.tag+'_'+name
            (out/(stem+'.xml')).write_text(ET.tostring(item,encoding='unicode')+'\n')
            target=name if item.tag=='link' else item.find('child').get('link')
            bid=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_BODY,target)
            m.geom_rgba[:]=original;m.geom_rgba[:,3]=.25
            for gi in range(m.ngeom):
                if m.geom_bodyid[gi]==bid or mujoco.mj_id2name(m,mujoco.mjtObj.mjOBJ_GEOM,gi)==target:m.geom_rgba[gi]=[1,.55,.05,1]
            m.geom_rgba[0]=original[0]
            renderer.update_scene(d,camera=cam);imageio.imwrite(out/(stem+'.png'),renderer.render())
            index.append(dict(kind=item.tag,name=name,urdf=stem+'.xml',highlight=stem+'.png'))
    finally:renderer.close()
    for folder in ('baseline','best','best_long'):
        frames=sorted((Path('artifacts')/folder).glob('frame_*.png'))
        if not frames:continue
        canvas=Image.new('RGB',(960,960),'#111827')
        for i,f in enumerate(frames[:6]):
            im=Image.open(f).resize((480,320));canvas.paste(im,((i%2)*480,(i//2)*320))
        canvas.save(out/(folder+'_sequence.png'))
    (out/'urdf_index.json').write_text(json.dumps(index,indent=2)+'\n')
    evidence={
        'title_and_format':{'status':'user_to_complete','note':'Names, IDs, submission timestamp, grace hours, robot title; user makes decks.'},
        'simulation_screenshots':{'status':'generated','files':['robot_render.png','baseline_sequence.png']},
        'robot_moving':{'status':'generated','files':['../baseline/gait.mp4','../best_long/gait.mp4','best_long_sequence.png']},
        'centroid_and_speed':{'status':'measured_provisional_model','files':['../baseline_long/metrics.json','../best_long/metrics.json','../best_long/centroid.png']},
        'motor_angles_speed_torque':{'status':'generated','files':['../best_long/telemetry.csv','../best_long/motor_telemetry.png']},
        'mass_inertia_collision_limits':{'status':'provisional_geometry_included','files':['../../models/robot.urdf','urdf_index.json']},
        'sinusoidal_gait':{'status':'implemented_and_run','files':['../baseline/gait.json','../optimization_long/best_gait.json']},
        'forward_and_inverse_kinematics':{'status':'implemented_tested','files':['../../me193/sim/model.py','../ik/metrics.json']},
        'random_hillclimb_other_search':{'status':'run_three_seeds_each','files':['../optimization_long/learning_curves.png','../optimization_long/summary.json']},
        'error_bars':{'status':'mean_and_standard_deviation','note':'Three seeds per method; missing values mean no upright trial yet.'},
        'other_patterns':{'status':'run','files':['../pace/metrics.json','../bound/metrics.json','../walk/metrics.json']},
        'other_environments':{'status':'run','files':['../wind/metrics.json','../obstacles/metrics.json']},
        'damage':{'status':'run','files':['../damaged/metrics.json']},
        'multiobjective':{'status':'run_single_seed','files':['../multiobjective/study.json'],'note':'12-evaluation hill climb with energy and impact penalties; no multi-seed robustness claim.'},
        'other_goals':{'status':'pending','note':'Jumping and turning optimization not claimed.'},
        'cad_physical_comparison':{'status':'pending_CAD_and_photos'},
        'discussion_board_and_portfolio':{'status':'pending_user_posting','note':'No external post or link invented.'},
        'rubric_page_numbers_and_points':{'status':'user_to_complete','note':'Map evidence into your finished slides; no grade awarded here.'}}
    (out/'rubric_evidence.json').write_text(json.dumps(evidence,indent=2)+'\n')
    return out

if __name__=='__main__':print(export())
