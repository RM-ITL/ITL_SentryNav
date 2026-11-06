"""Strict, offline subset of Humble ROS parameter YAML; no launch/ROS imports.

Selectors are exact FQNs or /**. Ambiguous overlapping selectors in one file
are rejected; use separate ordered layers. This is deliberately not a general
YAML or launch interpreter.
"""
import copy
import math
import re

import yaml


def parameter_type(value):
    kinds = {bool: 'bool', int: 'integer', float: 'double', str: 'string'}
    if type(value) in kinds:
        if type(value) is int and not -(2**63) <= value < 2**63:
            raise ValueError('ROS integer outside int64')
        if type(value) is float and not math.isfinite(value):
            raise ValueError('Non-finite ROS double')
        return kinds[type(value)]
    if type(value) is list and value:
        kind = parameter_type(value[0])
        if kind.endswith('_array') or any(parameter_type(v) != kind for v in value):
            raise ValueError('ROS arrays must have one scalar type')
        return kind + '_array'
    raise ValueError('Unsupported ROS value (empty arrays require a separate typed contract)')


def fqn(value):
    if not isinstance(value, str) or not re.fullmatch(r'/[A-Za-z_][A-Za-z_0-9]*(/[A-Za-z_][A-Za-z_0-9]*)*', value):
        raise ValueError('Expected exact node FQN: ' + repr(value))
    return value


def _scalar(node):
    raw = node.value
    if node.style in ('"', "'", '|', '>'):
        return raw
    low = raw.lower()
    if low in ('true', 'yes', 'on', 'false', 'no', 'off'):
        return low in ('true', 'yes', 'on')
    # Match the certified canonical numeric forms; ambiguous forms fail instead
    # of silently being interpreted differently by Python and rcl_yaml_parser.
    if re.fullmatch(r'[+-]?(0|[1-9][0-9]*)', raw):
        return int(raw)
    if re.fullmatch(r'[+-]?0[xX][0-9a-fA-F]+', raw):
        return int(raw, 16)
    if re.fullmatch(r'[+-]?0[0-7]+', raw):
        return int(raw, 8)
    if re.fullmatch(r'[+-]?(?:[0-9]+\.[0-9]*|\.[0-9]+)(?:[eE][+-]?[0-9]+)?|[+-]?[0-9]+[eE][+-]?[0-9]+', raw):
        return float(raw)
    if re.match(r'[+-]?(?:[0-9]|\.[0-9])', raw) or low in ('.nan', '.inf', '-.inf', '+.inf'):
        raise ValueError('Uncertified numeric spelling: ' + raw)
    return raw


def _read(node, ancestors=()):
    if id(node) in ancestors:
        raise ValueError('Recursive YAML alias')
    if isinstance(node, yaml.ScalarNode):
        if node.tag not in ('tag:yaml.org,2002:' + t for t in ('str', 'int', 'float', 'bool', 'null', 'timestamp')):
            raise ValueError('Unsupported YAML tag')
        return _scalar(node)
    if isinstance(node, yaml.SequenceNode):
        return [_read(v, (*ancestors, id(node))) for v in node.value]
    if not isinstance(node, yaml.MappingNode):
        raise ValueError('Expected YAML mapping')
    result = {}
    for key, value in node.value:
        if not isinstance(key, yaml.ScalarNode) or not key.value or key.value == '<<' or key.value in result:
            raise ValueError('YAML keys must be unique nonempty scalars; merge keys unsupported')
        result[key.value] = _read(value, (*ancestors, id(node)))
    return result


def flatten(mapping, prefix=''):
    if not isinstance(mapping, dict):
        raise ValueError('ros__parameters must be a mapping')
    result = {}
    for key, value in mapping.items():
        if not re.fullmatch(r'[A-Za-z_][A-Za-z_0-9]*(\.[A-Za-z_][A-Za-z_0-9]*)*', key):
            raise ValueError('Unsupported parameter name: ' + key)
        name = prefix + key
        additions = flatten(value, name + '.') if isinstance(value, dict) else {name: value}
        for leaf, item in additions.items():
            if leaf in result:
                raise ValueError('Flattened parameter collision: ' + leaf)
            parameter_type(item)
            if isinstance(item, str) and '$(' in item:
                raise ValueError('Unresolved substitution: ' + leaf)
            result[leaf] = item
    return result


def parse(text):
    """Return selector -> flat typed parameters. Never execute substitutions."""
    if any(isinstance(token, yaml.tokens.TagToken) for token in yaml.scan(text)):
        raise ValueError('Explicit YAML tags are not in the certified subset')
    document = _read(yaml.compose(text))
    if not isinstance(document, dict):
        raise ValueError('Expected parameter document')
    result = {}

    def walk(mapping, namespace=''):
        for key, value in mapping.items():
            if not isinstance(value, dict):
                raise ValueError('Expected node/namespace mapping at ' + key)
            if key.startswith('/') and namespace:
                raise ValueError('Absolute selector nested in a namespace')
            path = (namespace + '/' + key.lstrip('/'))
            if 'ros__parameters' in value:
                if set(value) != {'ros__parameters'}:
                    raise ValueError('Mixed node parameters and namespaces')
                if path != '/**':
                    fqn(path)
                if path in result:
                    raise ValueError('Duplicate normalized selector: ' + path)
                result[path] = flatten(value['ros__parameters'])
            else:
                fqn(path)
                walk(value, path)

    walk(document)
    if '/**' in result and len(result) != 1:
        raise ValueError('Overlapping selectors must be separate ordered files')
    return result


def resolve_layers(layers, nodes):
    """layers: (source identifier, parsed document); trace includes overwritten values."""
    result = {fqn(node): {} for node in nodes}
    traces = {node: {} for node in result}
    for source, document in layers:
        for node in result:
            values = document.get('/**', document.get(node, {}))
            for name, value in values.items():
                kind = parameter_type(value)
                result[node][name] = copy.deepcopy(value)
                traces[node].setdefault(name, []).append(
                    dict(source=source, type=kind, value=copy.deepcopy(value)))
    return result, traces


def dump(nodes):
    for node, parameters in nodes.items():
        fqn(node)
        for name, value in parameters.items():
            if flatten({name: value}) != {name: value}:
                raise ValueError('Expected flat parameters')
    class StringDumper(yaml.SafeDumper):
        pass
    # PyYAML does not recognize e.g. 1e-3 as a float, but Humble does. Always
    # quote strings so serialization cannot silently change their ROS type.
    StringDumper.add_representer(str, lambda d, s: d.represent_scalar('tag:yaml.org,2002:str', s, style='"'))
    return yaml.dump({node: {'ros__parameters': values} for node, values in nodes.items()},
                     Dumper=StringDumper, sort_keys=True)
