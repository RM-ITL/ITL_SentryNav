"""Explicit legacy conversion. This module is never used by runtime resolution."""
from pathlib import Path

import yaml

from .core import ConfigRepository, MODULES, load_yaml


def convert_legacy(root, output):
    root, output = Path(root), Path(output)
    document = dict(schema_version=2, defaults={}, profiles={})
    for module in MODULES:
        path = root / 'modules' / (module + '.yaml')
        old = load_yaml(path.read_text())
        if (type(old.get('schema_version')) is not int or old['schema_version'] != 1 or
                set(old) != {'schema_version', 'parameters'}):
            raise ValueError(f'{path}: expected legacy module format 1')
        document['defaults'][module] = old['parameters']
    for path in sorted((root / 'profiles').glob('*.yaml')):
        old = load_yaml(path.read_text())
        if (type(old.get('schema_version')) is not int or old['schema_version'] != 1 or
                set(old) - {'schema_version', 'extends', 'description', 'values'}):
            raise ValueError(f'{path}: expected legacy profile format 1')
        document['profiles'][path.stem] = {k: v for k, v in old.items() if k != 'schema_version'}
    raw = ('# Converted legacy tuning; original files are unchanged.\n' +
           yaml.safe_dump(document, sort_keys=False, allow_unicode=True)).encode()
    repository = ConfigRepository(output.parent, reader=lambda _: raw)
    # Check every custom chain and combination before creating the destination.
    for name in repository.profiles:
        repository.resolve(name)
    with output.open('xb') as stream:
        stream.write(raw)
    return dict(output=str(output), profiles=list(repository.profiles),
                boundary='Explicit offline conversion; does not select runtime inputs or edit legacy files.')
