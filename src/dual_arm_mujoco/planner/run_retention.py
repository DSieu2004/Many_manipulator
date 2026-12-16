"""Explicit single-run retention policy, confined to this workspace's output roots."""
from pathlib import Path
import shutil


def prune_old_runs(current):
    current=Path(current).resolve()
    reports=current.parent.parent
    if current.parent.name!='assembly' or reports.name!='reports' or not (current/'report.json').is_file():
        raise ValueError('Cleanup requires an existing reports/assembly/<run>/report.json')
    removed=[];bytes_removed=0

    def remove(path):
        nonlocal bytes_removed
        if path.is_symlink():path.unlink()
        elif path.is_file():bytes_removed+=path.stat().st_size;path.unlink()
        elif path.is_dir():
            bytes_removed+=sum(p.stat().st_size for p in path.rglob('*') if p.is_file() and not p.is_symlink())
            shutil.rmtree(path)
        removed.append(str(path.relative_to(reports.parent)))

    for entry in reports.iterdir():
        if entry==current.parent:continue
        remove(entry)
    for entry in current.parent.iterdir():
        if entry==current or entry.name=='latest':continue
        remove(entry)
    latest=current.parent/'latest'
    if latest.is_symlink():latest.unlink()
    if not latest.exists():latest.symlink_to(current.name,target_is_directory=True)
    log=reports.parent/'log'
    build_link=log/'latest_build'
    build=build_link.resolve() if build_link.exists() else None
    if log.is_dir():
        for entry in log.iterdir():
            if entry.name in ('latest','latest_build','COLCON_IGNORE') or entry==build:continue
            remove(entry)
    return {'removed':removed,'bytes_removed':bytes_removed,'kept_run':str(current)}
