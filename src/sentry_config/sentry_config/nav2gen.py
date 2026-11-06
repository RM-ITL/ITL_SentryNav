"""Snapshot-based Nav2/terrain parameter generation (P3b R2).

Pure compose/derive over frozen bytes: no disk access, no global package
paths. The factory build and explicit native sources share this single
implementation; the write layer only writes bytes it was given, and sidecar
output hashes are computed from those same bytes.

Boundary: this module generates parameters and provenance, not runtime
attestation. Installed consumers still verify recorded identities.
"""
import copy
import hashlib
from pathlib import Path

import yaml

from .core import load_yaml, source_locations
from .plan import sha256

FRAGMENTS = ("common", "terrain", "terrain_static", "terrain_rolling", "simulation", "scan_legacy")
PROFILES = {
    "terrain_static": ("common", "terrain", "terrain_static"),
    "terrain": ("common", "terrain", "terrain_rolling"),
    "simulation": ("common", "terrain", "simulation"),
    "scan_legacy": ("common", "scan_legacy"),
}
OUTPUTS = {
    "terrain_static": "nav2_params_terrain_static.yaml",
    "terrain": "nav2_params_terrain.yaml",
    "simulation": "nav2_params_simulation.yaml",
    "scan_legacy": "nav2_params.yaml",
}
TERRAIN_NODES = ("loam_interface", "terrain_analysis", "terrain_analysis_ext")
GENERATED_HEADER = "# Generated from config_sources; edit fragments, then compose_nav2_params.py --write.\n"
MAPPING_HEADER = "# Generated from sisyphus_nav/config_sources/terrain.yaml; edit the shared source.\n"
SOURCE_PREFIX = "nav2_source"


def source_identifier(fragment, prefix=SOURCE_PREFIX):
    return f"{prefix}/{fragment}.yaml"


def compose_identity(parts):
    """Length-prefixed sha256 over generator byte strings (wrapper + module)."""
    digest = hashlib.sha256()
    for raw in parts:
        digest.update(len(raw).to_bytes(8, "big"))
        digest.update(raw)
    return digest.hexdigest()


def merge(target, overlay, provenance, source, prefix=''):
    """Recursive mapping merge; lists/scalars replace (audited factory rules)."""
    for key, value in overlay.items():
        path = f'{prefix}.{key}' if prefix else key
        if isinstance(value, dict):
            if key in target and not isinstance(target[key], dict):
                raise ValueError(f'Mapping replaces scalar/list at {path}')
            child = target.setdefault(key, {})
            merge(child, value, provenance, source, path)
        else:
            if isinstance(target.get(key), dict):
                raise ValueError(f'Scalar/list replaces mapping at {path}')
            target[key] = copy.deepcopy(value)
            provenance[path] = source


def leaves(value, prefix=''):
    for key, item in value.items():
        name = prefix + key
        if isinstance(item, dict):
            yield from leaves(item, name + '.')
        else:
            yield name, item


class Composition:
    """One profile composed from frozen bytes; treat fields as read-only."""
    __slots__ = ('profile', 'parameters', 'provenance', 'histories', 'sources', 'output', 'identity')

    def __init__(self, profile, parameters, provenance, histories, sources, output, identity):
        self.profile = profile
        self.parameters = parameters
        self.provenance = provenance
        self.histories = histories
        self.sources = sources
        self.output = output
        self.identity = identity


def freeze_fragments(snapshot, source_root, *, prefix=SOURCE_PREFIX):
    """Capture functional sources, or a legacy six-fragment fixture explicitly supplied.

    The root resources.yaml is an ordered manifest, never a directory glob.
    Functional files within one logical fragment must have disjoint leaves.
    """
    source_root = Path(source_root)
    digests = {}
    if (source_root / 'resources.yaml').is_file():
        from .layout import load_layout
        layout = load_layout(source_root, snapshot, prefix=prefix + '_layout')
        for fragment, paths in layout['nav2_fragments'].items():
            merged, provenance, origins = {}, {}, {}
            for relative in paths:
                raw = snapshot.read(prefix + '_source/' + relative, source_root / relative,
                                    max_bytes=1024 * 1024)
                text = raw.decode()
                document = load_yaml(text)
                locations = source_locations(text)
                for key, value in leaves(document):
                    if key in origins:
                        raise ValueError('Duplicate Nav2 maintenance owner: ' + key)
                    location = locations.get(tuple(key.split('.')), {})
                    origins[key] = dict(file='config/' + relative, key=key,
                                        origin='functional_config', sha256=sha256(raw), **location)
                merge(merged, document, provenance, relative)
            raw = yaml.safe_dump(merged, sort_keys=False, allow_unicode=True).encode()
            snapshot.derive(source_identifier(fragment, prefix), raw, origins)
            digests[fragment + '.yaml'] = sha256(raw)
        return digests
    for fragment in FRAGMENTS:
        raw = snapshot.read(source_identifier(fragment, prefix),
                            source_root / (fragment + '.yaml'))
        digests[fragment + '.yaml'] = sha256(raw)
    return digests


def compose(snapshot, profile, *, sources, identity):
    """Pure composition over frozen bytes; sources maps fragment -> snapshot identifier."""
    if profile not in PROFILES:
        raise ValueError('Unknown Nav2 profile: ' + str(profile))
    result, provenance, histories, digests = {}, {}, {}, {}
    for fragment in PROFILES[profile]:
        raw = snapshot.payload(sources[fragment])
        document = load_yaml(raw.decode())
        merge(result, document, provenance, fragment + '.yaml')
        digests[fragment + '.yaml'] = sha256(raw)
        for key, value in leaves(document):
            row = dict(file=fragment + '.yaml', value=value, sha256=sha256(raw))
            origin = snapshot.origins(sources[fragment]).get(key)
            if origin:
                row['maintenance_source'] = copy.deepcopy(origin)
            histories.setdefault(key, []).append(row)
    for node, value in result.items():
        if not isinstance(value, dict):
            raise ValueError(f'Invalid ROS node section: {node}')
    output = (GENERATED_HEADER + yaml.safe_dump(result, sort_keys=False, allow_unicode=True)).encode()
    return Composition(profile, result, provenance, histories, digests, output, identity)


def derive_mapping_terrain(composition):
    """Mapping-mode terrain document from the same composed values (plan 2.8).

    Mapping shares the navigation terrain source; the clock stays an explicit
    launch override, so use_sim_time is forced False here, not taken from the
    selected navigation profile.
    """
    result = {}
    for node in TERRAIN_NODES:
        section = composition.parameters.get(node)
        if not isinstance(section, dict) or not isinstance(section.get('ros__parameters'), dict):
            raise ValueError('Composed profile lacks terrain node: ' + node)
        parameters = copy.deepcopy(section['ros__parameters'])
        parameters['use_sim_time'] = False
        result[node] = {'ros__parameters': parameters}
    output = (MAPPING_HEADER + yaml.safe_dump(result, sort_keys=False, allow_unicode=True)).encode()
    return result, output
