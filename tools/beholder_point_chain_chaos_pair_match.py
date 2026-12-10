"""Strict offline comparison of a registered stock-pair snapshot with the replica."""

from dataclasses import dataclass
import math

from beholder_point_chain import _number, _vector


@dataclass(frozen=True)
class PairSnapshotMatch:
    differing_fields: tuple[str, ...]

    @property
    def same_recorded_fields(self):
        return not self.differing_fields


def _transform(value, *, rigid=False):
    if not isinstance(value, dict):
        raise ValueError("Expected a recorded transform")
    xyz = _vector(value.get('translation_cm'), 'translation')
    scale = _vector(value.get('scale_xyz'), 'transform scale')
    q = value.get('rotation_xyzw')
    if not isinstance(q, (tuple, list)) or len(q) != 4 or min(scale) <= 0:
        raise ValueError("Invalid quaternion layout or scale")
    q = tuple(_number(v, 'quaternion component') for v in q)
    if abs(math.hypot(*q) - 1) > 1e-6:
        raise ValueError("Invalid recorded quaternion norm")
    if rigid:
        if scale != (1, 1, 1):
            raise ValueError("Outer rigid transform requires unit scale")
        # Keep the serialized quaternion, including its sign, for outer wrappers.
    else:
        # q and -q encode the same component/body rotation.
        q = min(q, tuple(-v for v in q))
    return xyz, q, scale


def _rows(document, *, kind, world_prefix, paths=None, allow_wrapped_block=False):
    if (not isinstance(document, dict) or type(document.get('schema_version')) is not int
            or document['schema_version'] != 1 or document.get('fixture_kind') != kind
            or document.get('motion_authorized') is not False or document.get('atomic_pair_read') is not False):
        raise ValueError('Unexpected snapshot kind or schema')
    world = document.get('world_path')
    if type(world) is not str or not world.startswith(world_prefix):
        raise ValueError('Unexpected snapshot world')
    result, identities = {}, []
    for role in ('section', 'block'):
        row = document.get(role)
        if not isinstance(row, dict):
            raise ValueError(f'Missing snapshot role: {role}')
        path = row.get('component_path')
        if type(path) is not str or not path.startswith(world + ':PersistentLevel.'):
            raise ValueError(f'Missing exact component identity: {role}')
        identities.append(path)
        i, diagnostics = row.get('shape_index'), row.get('registered_shape_diagnostics')
        if type(i) is not int or not 0 <= i < 8 or type(diagnostics) is not str or not diagnostics:
            raise ValueError(f'Missing registered shape selection: {role}')
        has_outer = row.get('has_outer_transform')
        if type(has_outer) is not bool:
            raise ValueError(f'Invalid outer wrapper flag: {role}')
        if has_outer and not (allow_wrapped_block and role == 'block'):
            raise ValueError(f'Unexpected outer wrapper: {role}')
        outer = _transform(row.get('outer_rigid_transform'), rigid=True)
        if not has_outer and outer != ((0, 0, 0), (0, 0, 0, 1), (1, 1, 1)):
            raise ValueError(f'Expected serialized identity with no outer wrapper: {role}')
        result[f'{role}.shape_index'] = i
        result[f'{role}.registered_shape_diagnostics'] = diagnostics
        result[f'{role}.has_outer_transform'] = has_outer
        result[f'{role}.outer_rigid_transform'] = outer
        for key in ('component_world', 'body_world'):
            result[f'{role}.{key}'] = _transform(row.get(key))
        wrapper = row.get('wrapper_kind')
        scale = _vector(row.get('wrapper_scale_xyz'), 'wrapper scale')
        if wrapper != ('ScaledConvex' if role == 'section' else 'None') or min(scale) <= 0:
            raise ValueError(f'Unsupported wrapper or scale: {role}')
        result[f'{role}.wrapper_scale_xyz'] = scale
        for key in ('outer_reported_margin_cm', 'wrapper_reported_margin_cm', 'inner_reported_margin_cm'):
            margin = _number(row.get(key), key)
            if margin < 0:
                raise ValueError(f'Negative margin: {role}.{key}')
            result[f'{role}.{key}'] = margin
        if role == 'section':
            vertices = row.get('inner_convex_vertices_cm')
            if not isinstance(vertices, (tuple, list)) or not 4 <= len(vertices) <= 256:
                raise ValueError('Missing bounded convex vertices')
            result['section.inner_convex_vertices_cm'] = tuple(sorted(_vector(v, 'convex vertex') for v in vertices))
        else:
            lo, hi = (_vector(row.get(f'inner_box_{end}_cm'), 'box extent') for end in ('min', 'max'))
            if any(a >= b for a, b in zip(lo, hi)):
                raise ValueError('Degenerate registered box')
            result['block.inner_box_min_cm'], result['block.inner_box_max_cm'] = lo, hi
    expected = tuple(identities)
    if identities[0] == identities[1] or (paths is not None and expected != paths):
        raise ValueError('Snapshot component identities do not match the admitted pair')
    return result


def compare_suffix_pair_snapshots(replica, stock, *, stock_section_path, stock_block_path):
    """Compare recorded geometry and initial poses, never authenticate or authorize a live pair."""
    reference = _rows(replica, kind='suffix_section4_isolated_replica', world_prefix='/Temp/UEDPIE_0_')
    observed = _rows(stock, kind='suffix_section4_stock_pair',
                     world_prefix='/Game/ThirdPerson/UEDPIE_0_Lvl_ThirdPerson.',
                     paths=(stock_section_path, stock_block_path), allow_wrapped_block=True)
    return PairSnapshotMatch(tuple(key for key, expected in reference.items() if observed[key] != expected))
