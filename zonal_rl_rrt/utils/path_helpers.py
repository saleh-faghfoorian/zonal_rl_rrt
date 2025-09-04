# z_rrt/utils/path_helpers.py
from pathlib import Path
from ament_index_python.packages import get_package_share_directory

PKG = "z_rrt"

def share_file(*rel):
    return str(Path(get_package_share_directory(PKG)).joinpath(*rel))

def default_out_file(name, subdir="z_rrt"):
    outdir = Path.home() / ".ros" / subdir
    outdir.mkdir(parents=True, exist_ok=True)
    return str(outdir / name)
