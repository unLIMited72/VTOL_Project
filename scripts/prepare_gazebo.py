"""Resolve portable SDF templates to workspace-local runtime SDFs.
Some Gazebo rendering plugins require absolute filenames rather than resource URIs.
Only path-valued XML text is replaced; physics and control values are untouched.
"""
from pathlib import Path
import re,os,json,hashlib
root=Path(__file__).resolve().parents[1];assets=root/'gazebo';runtime=root/'.runtime/gazebo'
profile=os.environ.get('VTOL_TERRAIN_PROFILE','alpine')
manifest=json.loads((root/'config/terrain_profiles.json').read_text())
if profile not in manifest:raise ValueError('Unknown terrain profile')
for filename,digest in manifest[profile]['hashes'].items():
 if hashlib.sha256((root/filename).read_bytes()).hexdigest()!=digest:raise ValueError('World/Terrain asset mismatch: '+filename)
tags='uri|albedo_map|normal_map|emissive_map|heat_signature|color_range_image|diffuse|normal'
for source in assets.rglob('*.sdf'):
 def resolve(m):
  tag,val=m.group(1),m.group(2).strip()
  if not val or re.fullmatch(r'[\d.eE+\-\s]+',val):return m.group(0)
  if val.startswith('model://'):
   rel=val[8:];target=assets/'models'/rel
   if not target.exists():target=assets/rel
  elif val.startswith('file://'):target=Path(val[7:])
  else:
   target=assets/val
   if not target.exists():target=source.parent/val
  if target.is_dir():target=target/'model.sdf'
  if not target.exists():raise FileNotFoundError(f'{source}: {val}')
  assert target.resolve().is_relative_to(assets),target
  if target.suffix=='.sdf':target=runtime/target.relative_to(assets)
  return f'<{tag}>{target}</{tag}>'
 text=re.sub(r'<('+tags+r')>(.*?)</\1>',resolve,source.read_text(),flags=re.S)
 # E2E must use the free-flight airframe; preserve the original fixture model.
 if os.environ.get('VTOL_FIXED_SCAN')=='1' and source.parent==assets/'worlds':
  text=text.replace(str(runtime/'models/tiltrotor/model.sdf'),str(runtime/'models/tiltrotor_freeflight/model.sdf'))
 # GUI-only marker service; original world asset/hash remains unchanged.
 if source.parent==assets/'worlds' and '<gui' in text and 'filename="MarkerManager"' not in text:
  text=text.replace('</gui>', '<plugin filename="MarkerManager" name="3D route markers"><gz-gui><property type="bool" key="showTitleBar">false</property></gz-gui></plugin></gui>',1)
 dest=runtime/source.relative_to(assets);dest.parent.mkdir(parents=True,exist_ok=True)
 if not dest.exists() or dest.read_text()!=text:dest.write_text(text)
print(root/'.runtime'/manifest[profile]['world'])
