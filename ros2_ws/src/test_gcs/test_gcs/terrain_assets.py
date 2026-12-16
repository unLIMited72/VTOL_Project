"""Shared map/planner terrain identity. Selection never changes a running World."""
import hashlib,json,os
from pathlib import Path

def terrain_assets(root):
    root=Path(root);name=os.environ.get('VTOL_TERRAIN_PROFILE','alpine')
    manifest=json.loads((root/'config/terrain_profiles.json').read_text())
    if name not in ('mountain','rolling','rolling_ridges','mountain_demo','alpine'):raise ValueError('Unknown terrain profile')
    item=manifest[name]
    for filename,digest in item['hashes'].items():
        if hashlib.sha256((root/filename).read_bytes()).hexdigest()!=digest:
            raise ValueError('World/Terrain asset mismatch: '+filename)
    return name,root/item['terrain_dir']
