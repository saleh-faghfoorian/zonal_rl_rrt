import os, yaml

def load_paths(config_file):
    with open(config_file, 'r') as f:
        cfg = yaml.safe_load(f)

    base_dir = os.path.dirname(config_file)
    paths = {}
    for key, rel in cfg['paths'].items():
        abs_path = os.path.join(base_dir, rel)
        os.makedirs(os.path.dirname(abs_path), exist_ok=True)
        paths[key] = abs_path

    return paths, cfg['params']


from pathlib import Path
from ament_index_python.packages import get_package_share_directory

def default_data_file(filename: str) -> str:
    """Return path to a data file, preferring installed share/, falling back to source tree."""
    try:
        share = Path(get_package_share_directory("zonal_rl_rrt")) / "data" / filename
        if share.exists():
            return str(share)
    except Exception:
        pass
    # Fallback: relative to package source tree
    return str(Path(__file__).resolve().parents[1] / "data" / filename)