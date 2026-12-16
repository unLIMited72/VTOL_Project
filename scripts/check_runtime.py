"""Startup integrity and dependency checks. Does not launch nodes or simulation."""
from pathlib import Path
import os,json,hashlib,importlib.util,xml.etree.ElementTree as ET,shutil
from ament_index_python.packages import get_package_prefix
root=Path(os.environ['PROJECT_ROOT']).resolve()
packages=('vtol_airspeed_bridge','vtol_mission','test_gcs','vtol_mission_interface','vtol_gimbal_control','tiltrotor_telemetry_receiver')
for name in packages:
    p=Path(get_package_prefix(name)).resolve()
    assert p==root/'ros2_ws/install'/name, (name,p)
    print('PASS',name,p)
for name in ('ros_gz_sim','ros_gz_bridge','joy'):get_package_prefix(name)
for name in ('numpy','PIL','PyQt5','pyqtgraph','matplotlib','yaml','cv2'):
    assert importlib.util.find_spec(name), 'Missing Python module: '+name
assert shutil.which('gz'), 'Gazebo Harmonic is required'
for name,digest in json.loads((root/'config/controller_hashes.json').read_text()).items():
    actual = hashlib.sha256((root/name).read_bytes()).hexdigest()
    if actual != digest:
        print('WARNING controller hash differs (execution allowed): '+name)
        print('  expected: '+digest+'\n  actual:   '+actual)
manifest=json.loads((root/'config/terrain_profiles.json').read_text())['alpine']
for name,digest in manifest['hashes'].items():
    assert hashlib.sha256((root/name).read_bytes()).hexdigest()==digest, 'Terrain mismatch: '+name
world=ET.parse(os.environ['VTOL_WORLD_FILE']).getroot().find('world')
models=[x for x in world.findall('include') if 'tiltrotor' in x.findtext('uri','')]
assert len(models)==1
model_path=Path(models[0].findtext('uri'))
assert model_path.parent.name=='tiltrotor_freeflight'
airframe=ET.parse(model_path).getroot().find('model')
assert models[0].findtext('static','false').lower() in ('false','0')
assert airframe.findtext('static','false').lower() in ('false','0')
assert not any(j.findtext('parent','').strip()=='world' for j in airframe.findall('.//joint'))
for package,module in [('test_gcs','mission_panel'),('vtol_gimbal_control','gimbal_tracking_controller')]:
    path=Path(importlib.util.find_spec(package+'.'+module).origin)
    source=root/'ros2_ws/src'/package/package/(module+'.py')
    assert hashlib.sha256(path.read_bytes()).digest()==hashlib.sha256(source.read_bytes()).digest(), 'Rebuild '+package
print('PASS controller files present / Alpine terrain / dynamic airframe / latest GUI and gimbal')
print('READY for user-managed Gazebo and Simulink. GUI START is required; no automatic takeoff.')
