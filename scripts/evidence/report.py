"""Recheck current experiment bytes; old VERIFIED labels are historical claims."""

from datetime import datetime, timezone
import json
from pathlib import Path
import re

import yaml

from check_bag_contents import check_topics, inspect
from evidence_snapshots import BASE_NODES, MODE_NODES, LIFECYCLE_NODES, IDENTITY_PACKAGES, valid_parameters
from map_validation import load_yaml_document
from .inventory import snapshot


def layer(errors, **details):
    return {'passed': not errors, 'errors': errors, **details}


def read_json(path):
    if path.is_symlink() or not path.is_file():
        raise ValueError(f'Missing regular JSON file: {path.name}')
    value = json.loads(path.read_text())
    if not isinstance(value, dict):
        raise ValueError(f'Expected JSON object: {path.name}')
    return value


def parameter_evidence(root, mode, manifest):
    rows = {}
    snapshots = manifest.get('snapshots', {})
    if not isinstance(snapshots, dict):
        snapshots = {}
    for node in BASE_NODES + MODE_NODES.get(mode, ()):
        name = 'params_' + node.replace('/', '_')
        path = root / (name + '.yaml')
        # Earlier recorder versions retained CLI output using .txt.
        if not path.exists():
            path = root / (name + '.txt')
        errors = []
        valid = path.is_file() and not path.is_symlink() and valid_parameters(path)
        if not valid:
            errors.append('Missing or invalid parameter mapping')
        else:
            try:
                document = load_yaml_document(path.read_text())
                if not any(str(key).lstrip('/') == node and isinstance(value, dict) and
                           isinstance(value.get('ros__parameters'), dict) and value['ros__parameters']
                           for key, value in document.items()):
                    errors.append('Parameter mapping does not belong to expected node')
            except (OSError, ValueError, TypeError, yaml.YAMLError) as error:
                errors.append(str(error))
        row = snapshots.get(name, {})
        if not isinstance(row, dict):
            row = {}
        if node in LIFECYCLE_NODES:
            retained = row.get('retained_snapshot')
            try:
                if not isinstance(retained, dict) or not isinstance(retained.get('attempt_file'), str):
                    raise ValueError('No retained configured snapshot')
                attempt = root / retained['attempt_file']
                if attempt.is_symlink() or not attempt.resolve().is_relative_to(root.resolve()):
                    raise ValueError('Snapshot path escapes experiment')
                metadata = read_json(attempt.with_suffix('.lifecycle.json'))
                for phase in ('before', 'after'):
                    entry = metadata[phase]
                    if (entry.get('configured') is not True or entry.get('exit_code') != 0 or
                            entry.get('output', '').strip() not in ('inactive [2]', 'active [3]')):
                        raise ValueError('Lifecycle observations do not bracket a configured dump')
                if not valid or attempt.read_bytes() != path.read_bytes():
                    raise ValueError('Retained attempt differs from top-level snapshot')
            except (OSError, ValueError, KeyError, TypeError) as error:
                errors.append(str(error))
        rows[node] = layer(errors, file=path.name)
    return layer([node for node, row in rows.items() if not row['passed']], nodes=rows,
                 boundary='Snapshot values at capture time; not continuous parameter or health evidence.')


def identity_evidence(root):
    """Validate captured declarations without reading any original machine paths."""
    errors = []
    try:
        identity = read_json(root / 'runtime_identity.json')
        version = identity.get('schema_version', 1)
        if type(version) is not int or version not in (1, 2):
            errors.append('Unsupported identity schema version')
        if identity.get('errors') != [] or 'error' in identity:
            errors.append('Identity capture reported errors or lacks an error list')
        datetime.fromisoformat(identity['recorded_at'])

        def fingerprint(row):
            return (isinstance(row, dict) and isinstance(row.get('path'), str) and
                    type(row.get('size_bytes')) is int and row['size_bytes'] >= 0 and
                    isinstance(row.get('sha256'), str) and
                    re.fullmatch('[0-9a-f]{64}', row['sha256']) is not None)

        sources = identity.get('source_files')
        if not isinstance(sources, list) or not sources or not all(map(fingerprint, sources)):
            errors.append('Missing or malformed source fingerprints')
        packages = identity.get('installed_packages', {})
        if not isinstance(packages, dict):
            raise ValueError('Malformed installed package identities')
        for package in IDENTITY_PACKAGES:
            if version == 1 and package == 'sentry_interfaces':
                continue  # Legacy captures predate the additive HealthState interface.
            row = packages.get(package, {})
            if (not isinstance(row, dict) or not row.get('version') or not row.get('prefix') or
                    not fingerprint(row.get('package_xml')) or not isinstance(row.get('files'), list) or
                    not all(map(fingerprint, row['files']))):
                errors.append('Missing or malformed installed identity: ' + package)
        return layer(errors, packages=sorted(packages), boundary=identity.get('boundary'),
                     process_identity_proven=False)
    except (OSError, ValueError, KeyError, TypeError) as error:
        return layer(errors + [str(error)], process_identity_proven=False)


def assess(root, mode=None, *, inventory=None):
    root = Path(root)
    if root.is_symlink() or not root.is_dir():
        raise ValueError('Experiment must be a regular directory')
    root = root.resolve()
    manifest_errors = []
    try:
        manifest = read_json(root / 'manifest.json')
    except (OSError, ValueError) as error:
        manifest = {}
        manifest_errors.append(str(error))
    mode = mode or manifest.get('mode')
    if mode not in ('raw', 'mapping', 'navigation'):
        raise ValueError('Specify --mode raw|mapping|navigation when manifest mode is unavailable')
    inventory_errors = []
    if inventory is None:
        try:
            inventory = snapshot(root)
        except (OSError, ValueError) as error:
            inventory_errors.append(str(error))
            inventory = None
    bag = inspect(root / 'bag', 'raw')
    sizes = {row['name']: row['size_bytes'] for row in bag['分片']}
    declared = manifest.get('bag_shards')
    if not isinstance(declared, list) or not declared:
        manifest_errors.append('Missing recorded shard size inventory')
    else:
        historical = {}
        for row in declared:
            if (not isinstance(row, dict) or not isinstance(row.get('name'), str) or
                    type(row.get('size_bytes')) is not int or row['size_bytes'] < 0 or
                    row['name'] in historical):
                manifest_errors.append('Invalid or duplicate recorded shard inventory')
                continue
            historical[row['name']] = row['size_bytes']
        if historical != sizes:
            manifest_errors.append('Current shard sizes/set differ from recorded manifest')
    raw_errors = check_topics(bag['消息数'], bag['类型'], 'raw')
    mode_errors = check_topics(bag['消息数'], bag['类型'], mode)
    structure = layer(bag['结构错误'] + inventory_errors)
    raw = layer(raw_errors, structure_passed=structure['passed'])
    required = layer(mode_errors, mode=mode, structure_passed=structure['passed'])
    parameters = parameter_evidence(root, mode, manifest)
    acquisition_errors = []
    if manifest.get('state') != 'VERIFIED' or manifest.get('failures') != []:
        acquisition_errors.append('Recorder did not report a clean finalized acquisition')
    if manifest.get('ready_once') is not True:
        acquisition_errors.append('No recorded live raw-input readiness observation')
    exit_code = manifest.get('recorder_exit_code')
    if type(exit_code) is not int or exit_code not in (0, 130, -2):
        acquisition_errors.append('Recorder exit status is missing or unsuccessful')
    event_path = root / 'events.log'
    events = []
    if event_path.is_file() and not event_path.is_symlink():
        events = event_path.read_text(errors='replace').splitlines()
    layers = {'structure': structure, 'recorded_manifest': layer(manifest_errors, recorded_state=manifest.get('state')),
              'acquisition': layer(acquisition_errors, boundary='Historical recorder observations, not independently reconstructed live state.'),
              'raw_topics': raw, 'mode_topics': required, 'parameters': parameters,
              'identity': identity_evidence(root)}
    return {'schema_version': 1, 'checked_at': datetime.now(timezone.utc).isoformat(),
            'root': str(root), 'mode': mode, 'layers': layers,
            'passed': all(row['passed'] for row in layers.values()),
            'content_complete': structure['passed'] and not manifest_errors,
            'raw_usable': structure['passed'] and not raw_errors,
            'mode_usable': structure['passed'] and not mode_errors,
            'inventory': inventory, 'bag': bag, 'events': events,
            'boundary': 'Read-only current-file assessment. Transfer success, raw data, mode topics, '
                        'parameters and identity are separate. No obstacle/motion acceptance or permission to delete sources.'}
