"""Read-only inventory for a future isolated Chaos stock-fixture host."""

import argparse
import json
from pathlib import Path
import stat


_INPUTS = (
    'Detectsystemp.uproject', 'Config/DefaultEngine.ini',
    'Content/ThirdPerson/Lvl_ThirdPerson.umap',
    'Content/BeholderPrototype/PointChain/BP_BeholderPointLeg.uasset',
    'Content/BeholderPrototype/PointChain/BP_BeholderSection.uasset',
    'Content/BeholderPrototype/PointChain/SM_BeholderPointSocketTrial.uasset',
    'Content/BeholderPrototype/BP_Lapa5_Head.uasset',
)
_MAP_SIDECARS = tuple(f'Content/{folder}/ThirdPerson/Lvl_ThirdPerson'
                      for folder in ('__ExternalActors__', '__ExternalObjects__'))


def _plain_stat(path):
    value = path.lstat()
    if stat.S_ISLNK(value.st_mode) or getattr(value, 'st_file_attributes', 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT:
        raise ValueError(f'Refusing a link or reparse point: {path}')
    return value


def inventory_stock_host_inputs(root, *, max_entries):
    """Inventory saved Content/Config only, not assets loaded in the editor.

    No copying, hashing, Unreal, plugin loading or output files. The result
    estimates copy scope; it is not an asset dependency graph or launch plan.
    """
    if type(max_entries) is not int or not 1 <= max_entries <= 100_000:
        raise ValueError('Expected an explicit inventory limit up to 100000 entries')
    root = Path(root).absolute()
    if not stat.S_ISDIR(_plain_stat(root).st_mode):
        raise ValueError('Expected a plain project directory')
    totals = {}
    entries = 0
    found = set()
    for name in ('Content', 'Config'):
        base = root / name
        if not stat.S_ISDIR(_plain_stat(base).st_mode):
            raise ValueError(f'Missing project directory: {name}')
        stack = [base]
        files = size = 0
        while stack:
            for path in stack.pop().iterdir():
                entries += 1
                if entries > max_entries:
                    raise ValueError('Inventory exceeded its entry budget')
                meta = _plain_stat(path)
                if stat.S_ISDIR(meta.st_mode):
                    stack.append(path)
                elif stat.S_ISREG(meta.st_mode):
                    files += 1
                    size += meta.st_size
                    found.add(path.relative_to(root).as_posix())
                else:
                    raise ValueError(f'Unexpected package entry type: {path}')
        totals[name] = {'files': files, 'bytes': size}

    project_path = root / _INPUTS[0]
    meta = _plain_stat(project_path)
    if not stat.S_ISREG(meta.st_mode) or not 0 < meta.st_size <= 65536:
        raise ValueError('Invalid saved project descriptor')
    project = json.loads(project_path.read_text(encoding='utf-8-sig'))
    if project.get('EngineAssociation') != '5.6' or project.get('Modules'):
        raise ValueError('Expected the UE 5.6 Blueprint-only project')
    missing = sorted(set(_INPUTS[1:]) - found)
    sidecars = {name: sum(p.startswith(name + '/') and p.endswith('.uasset') for p in found) for name in _MAP_SIDECARS}
    if missing or not all(sidecars.values()):
        raise ValueError(f'Missing saved fixture inputs: files={missing}, sidecars={sidecars}')
    return {
        'inventory_only': True, 'entries': entries, 'trees': totals, 'level_sidecars': sidecars,
        'enabled_project_plugins': sorted(r['Name'] for r in project.get('Plugins', []) if r.get('Enabled') is True),
        'copy_authorized': False, 'launch_authorized': False, 'motion_authorized': False,
    }


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('project_root', type=Path)
    parser.add_argument('--max-entries', type=int, required=True)
    args = parser.parse_args()
    print(json.dumps(inventory_stock_host_inputs(args.project_root, max_entries=args.max_entries), ensure_ascii=False))
