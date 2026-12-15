"""Render local A10 files without starting ROS or overwriting a deployment."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parent
RT = ROOT/'runtime'/'la77-rpz-direct.GPHEwAB5'
sys.path.insert(0, str(ROOT/'python-overlay'))
from admittance_pipeline.net_input import SERIAL, check_profile, ROOT as NS, DIAG


def geometry(xml):
    root = ET.fromstring(xml)
    for side, sign in (('left',1),('right',-1)):
        for parent,child,expected in [
                ('link7','tool_link',(0,0,.0987,sign*math.pi/2,0,0)),
                ('tool_link','ft_sensor_link',(0,-sign*.0072,0,-sign*math.pi/2,0,0)),
                ('link7','tool0',(0,0,.2087,0,0,-math.pi/2))]:
            j, = [node for node in root.findall('joint') if node.find('child') is not None
                  and node.find('child').get('link') == side+'_'+child]
            o = j.find('origin')
            actual = list(map(float,(o.get('xyz')+' '+o.get('rpy')).split()))
            if (j.get('type') != 'fixed' or j.find('parent').get('link') != side+'_'+parent
                    or len(actual)!=6 or not all(math.isclose(x,y,abs_tol=1e-7)
                                                for x,y in zip(actual,expected))):
                raise ValueError('A10 extrinsics mismatch '+side+'_'+child)


def render(bundle, model, out, home):
    data = json.loads(bundle.read_text(encoding='utf8'))
    xml = model.read_bytes()
    geometry(xml)
    if (data['schema'] != 'la77-static-six-axis-compensation-v1'
            or not data['assembly_id'] or set(data['sides']) != set(SERIAL)
            or hashlib.sha256(xml).hexdigest() != data['model_sha256']):
        raise ValueError('A10 model or calibration mismatch')
    for side, sn in SERIAL.items():
        b = data['sides'][side]
        if (b['sensor_serial'] != sn or b['tool_version'] != 'A10' or b['suction_cups'] != 10
                or b['sensor_frame'] != side+'_ft_sensor_link' or b['model']['kind'] != 'physical'):
            raise ValueError('A10 binding mismatch '+side)
    digest = hashlib.sha256(model.read_text(encoding='utf8').strip().encode()).hexdigest()
    for p in RT.glob('*-r2-*.yaml'):
        check_profile(p.name.split('-')[0],yaml.safe_load(p.read_text(encoding='utf8'))['/**']['ros__parameters'])
    files = {}
    for p in (ROOT/'active-model').glob('*.template'):
        text = p.read_text(encoding='utf8').replace('@ROBOT_HOME@',home)
        if p.name.endswith('.json.template'):
            cfg = json.loads(text)
            for side,arm in cfg['arms'].items():
                inputs = cfg['inputs'][side]
                if inputs['net_wrench'] != NS+'/'+side+'/external_wrench' or inputs['diagnostics'] != DIAG:
                    raise ValueError('Unexpected source '+p.name)
                if 'rpz_parameters' in arm:
                    check_profile(side,arm['rpz_parameters'])
                arm.update(model_sha256=digest,calibration_id=data['assembly_id'])
            text = json.dumps(cfg,indent=2)
        else:
            yaml.safe_load(text)
        files[p.stem] = text
    out.mkdir(mode=0o700,parents=True,exist_ok=False)
    (out/'current-model.urdf').write_bytes(xml)
    for name,text in files.items():
        (out/name).write_text(text,encoding='utf8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('bundle','model','output'):
        parser.add_argument(key,type=Path)
    parser.add_argument('--home',default=str(Path.home()))
    args = parser.parse_args()
    render(args.bundle,args.model,args.output,args.home)
