"""Immutable scoped plan data and versioned, no-clobber bundles (no ROS)."""
import ctypes
import base64
import errno
import hashlib
import json
import os
from pathlib import Path
import re
import stat
import tempfile

from .ros_yaml import dump, fqn, parameter_type, parse


def canonical(value):
    return json.dumps(value, sort_keys=True, ensure_ascii=False, allow_nan=False,
                      separators=(',', ':')).encode('utf-8')


def sha256(raw):
    return hashlib.sha256(raw).hexdigest()


def strict_json(raw):
    def unique(pairs):
        result = {}
        for key, value in pairs:
            if key in result:
                raise ValueError('Duplicate JSON key: ' + key)
            result[key] = value
        return result
    def invalid(value):
        raise ValueError('Non-finite JSON: ' + value)
    return json.loads(raw, object_pairs_hook=unique, parse_constant=invalid)


def receipt_roles(plan, receipt):
    """Validate recorded process coverage without querying ROS or live PIDs."""
    data = plan.document
    stage = receipt.get('stage')
    if stage is None:
        required = set(data['processes'])
    else:
        stages = data.get('stages', {})
        if type(stage) is not str or stage not in stages.values():
            raise ValueError('Unknown receipt stage')
        required = {role for role in data['processes'] if stages.get(role) == stage}
    processes = receipt.get('processes')
    if type(processes) is not dict or set(processes) != required:
        raise ValueError('Receipt process coverage incomplete for its stage')
    for role, row in processes.items():
        if type(row) is not dict or row.get('nodes') != list(data['processes'][role]['nodes']):
            raise ValueError('Receipt node identity mismatch: ' + role)
        if (type(row.get('pid')) is not int or row['pid'] <= 0
                or type(row.get('start_ticks')) is not str or not row['start_ticks'].isdigit()
                or row.get('exited') is not False):
            raise ValueError('Receipt process is missing identity or has exited: ' + role)
    return required


def fields(value, names, label):
    if type(value) is not dict or set(value) != set(names.split()):
        raise ValueError('Unexpected fields in ' + label)


def stable_read(path, *, max_bytes=None):
    path = Path(path)
    # Never block on a FIFO exchanged between stat() and open(). Check the opened
    # descriptor again before reading, not only the path seen before the open.
    before = path.stat()
    if not stat.S_ISREG(before.st_mode):
        raise ValueError('Input is not a regular file: ' + str(path))
    if max_bytes is not None and before.st_size > max_bytes:
        raise ValueError('Input exceeds byte limit: ' + str(path))
    descriptor = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_CLOEXEC)
    with os.fdopen(descriptor, 'rb') as stream:
        opened = os.fstat(stream.fileno())
        if not stat.S_ISREG(opened.st_mode):
            raise ValueError('Opened input is not a regular file: ' + str(path))
        raw = stream.read() if max_bytes is None else stream.read(max_bytes + 1)
        closed = os.fstat(stream.fileno())
    after = path.stat()
    signature = lambda s: (s.st_dev, s.st_ino, s.st_size, s.st_mtime_ns, s.st_ctime_ns)
    if not signature(before) == signature(opened) == signature(closed) == signature(after):
        raise ValueError('Input changed while reading: ' + str(path))
    if max_bytes is not None and len(raw) > max_bytes:
        raise ValueError('Input exceeds byte limit: ' + str(path))
    return raw


class InputSnapshot:
    def __init__(self):
        self._files = {}
        self._derived = {}
        self._origins = {}

    def derive(self, identifier, raw, origins=None):
        """Cache deterministic composition of captured inputs, never a disk fallback."""
        if identifier in self._files or identifier in self._derived:
            raise ValueError('Input ID already captured: ' + identifier)
        if not isinstance(raw, bytes):
            raise ValueError('Derived input must be bytes')
        self._derived[identifier] = raw
        self._origins[identifier] = origins or {}

    def origins(self, identifier):
        return self._origins.get(identifier, {})

    def read(self, identifier, path, *, max_bytes=None):
        if identifier in self._derived:
            raise ValueError('Derived input cannot be rebound to a file: ' + identifier)
        path = Path(path).absolute()
        if identifier not in self._files:
            resolved = path.resolve()
            raw = stable_read(path, max_bytes=max_bytes)
            if path.resolve() != resolved:
                raise ValueError('Input target changed while reading: ' + str(path))
            self._files[identifier] = (path, resolved, raw)
        saved, _, raw = self._files[identifier]
        if saved != path:
            raise ValueError('Input ID reused for a different path: ' + identifier)
        if max_bytes is not None and len(raw) > max_bytes:
            raise ValueError('Input exceeds byte limit: ' + str(path))
        return raw

    def payload(self, identifier):
        """Frozen bytes for a previously read input; never touches the disk again."""
        if identifier in self._derived:
            return self._derived[identifier]
        try:
            return self._files[identifier][2]
        except KeyError:
            raise ValueError('Input not frozen: ' + identifier) from None

    def verify(self):
        for identifier, (path, resolved, raw) in self._files.items():
            if path.resolve() != resolved or stable_read(path, max_bytes=len(raw)) != raw:
                raise ValueError('Input changed before freeze: ' + identifier)

    def report(self):
        return {key: dict(path=str(path), resolved_path=str(resolved), sha256=sha256(raw))
                for key, (path, resolved, raw) in self._files.items()}


class RunPlan:
    """Only canonical bytes are retained; callers receive independent copies.

    A scoped plan can be consumed by certified roles without pretending that
    the enclosing first_trial/navigation entry is completely plan-backed.
    """
    def __init__(self, document):
        version = document.get('schema_version')
        fields(document, 'schema_version entry scope policy mode processes inputs unresolved' +
               (' request resources lifecycle stages parent defaults inactive' if version == 2 else ''), 'plan')
        if type(version) is not int or version not in (1, 2):
            raise ValueError('Unsupported plan schema')
        if version == 2:
            from .resources import validate_resources
            validate_resources(document['resources'])
            if not all(type(document[k]) is dict for k in ('request','lifecycle','stages','defaults','inactive')):
                raise ValueError('Invalid entry metadata')
            if document['parent'] is not None and not re.fullmatch('[0-9a-f]{64}', document['parent']):
                raise ValueError('Invalid parent plan identity')
        if document['mode'] not in ('source_preview', 'installed'):
            raise ValueError('Unsupported plan mode')
        if not all(type(document[k]) is str and document[k] for k in ('entry', 'scope', 'policy')):
            raise ValueError('Missing entry/scope')
        if type(document['unresolved']) is not list or any(type(v) is not str for v in document['unresolved']):
            raise ValueError('Invalid unresolved coverage')
        if type(document['processes']) is not dict or not document['processes']:
            raise ValueError('Empty process coverage')
        seen = set()
        for role, process in document['processes'].items():
            if not re.fullmatch(r'[a-z][a-z0-9_]*', role):
                raise ValueError('Invalid process role')
            fields(process, 'package executable nodes remappings arguments provenance', role)
            if not all(type(process[k]) is str and re.fullmatch(r'[A-Za-z_][A-Za-z_0-9]*', process[k])
                       for k in ('package', 'executable')):
                raise ValueError('Invalid executable identity')
            if type(process['nodes']) is not dict or not process['nodes']:
                raise ValueError('Empty node coverage')
            for node, parameters in process['nodes'].items():
                fqn(node)
                if node in seen:
                    raise ValueError('Duplicate node FQN: ' + node)
                seen.add(node)
                if type(parameters) is not dict:
                    raise ValueError('Invalid parameter map')
                for value in parameters.values():
                    parameter_type(value)
            # Round-trip enforces parameter names and disallows substitutions.
            if parse(dump(process['nodes'])) != process['nodes']:
                raise ValueError('Parameter serialization changed values')
            if type(process['arguments']) is not list or any(type(s) is not str for s in process['arguments']):
                raise ValueError('Invalid arguments')
            if type(process['remappings']) is not list or any(
                    type(p) is not list or len(p) != 2 or any(type(s) is not str for s in p)
                    for p in process['remappings']):
                raise ValueError('Invalid remappings')
            if type(process['provenance']) is not dict:
                raise ValueError('Invalid provenance')
        if type(document['inputs']) is not dict:
            raise ValueError('Invalid input identities')
        for key, identity in document['inputs'].items():
            fields(identity, 'path resolved_path sha256', 'input ' + key)
            if not all(type(v) is str for v in identity.values()) or not re.fullmatch('[0-9a-f]{64}', identity['sha256']):
                raise ValueError('Invalid input identity')
        self._raw = canonical(document)

    @property
    def document(self):
        return strict_json(self._raw)

    @property
    def semantic_sha256(self):
        data = self.document
        # Provenance and physical installation paths are deliberately excluded.
        # Path-valued parameters remain literal until a ResourceRef is supported.
        extra = {}
        if data['schema_version'] == 2:
            extra = {k: data[k] for k in ('lifecycle', 'stages', 'defaults','inactive')}
            extra['request']={'entry':data['request']['entry']}
            if data['request']['entry'] in ('simulation','production_sim'):
                extra['request'].update({k:data['request'][k] for k in ('world','mount')})
            extra['resources'] = {key: {k: r[k] for k in ('kind', 'sha256', 'producer')} |
                                  ({'device':r['path']} if r['kind']=='device' else {})
                                  for key, r in data['resources'].items()}
        return sha256(canonical(extra | {k: data[k] for k in ('entry', 'scope', 'policy')} | {
            'processes': {role: {k: p[k] for k in ('package', 'executable', 'nodes', 'remappings', 'arguments')}
                          for role, p in data['processes'].items()}}))


def _rename_noreplace(source, target):
    # Linux/Humble deployment platform. A plain exists()+rename() is racy and
    # can replace somebody else's empty destination directory.
    libc = ctypes.CDLL(None, use_errno=True)
    rename = libc.renameat2
    rename.argtypes = (ctypes.c_int, ctypes.c_char_p, ctypes.c_int, ctypes.c_char_p, ctypes.c_uint)
    rename.restype = ctypes.c_int
    if rename(-100, os.fsencode(source), -100, os.fsencode(target), 1) != 0:
        error = ctypes.get_errno()
        if error == errno.EEXIST:
            raise FileExistsError(target)
        if error in (errno.EINVAL, errno.ENOSYS, errno.EOPNOTSUPP):
            # E's NTFS does not implement RENAME_NOREPLACE. Reserve ownership
            # with atomic mkdir, move verified artifacts, then atomically move
            # COMPLETE last. Readers reject the visible but incomplete target.
            # Never fall back to an overwriting directory rename.
            target = Path(target)
            target.mkdir(mode=0o700)
            try:
                for child in Path(source).iterdir():
                    if child.name != 'COMPLETE.json':
                        os.rename(child, target / child.name)
                os.rename(Path(source) / 'COMPLETE.json', target / 'COMPLETE.json')
            except Exception as failure:
                (target / 'COMPLETE.json').unlink(missing_ok=True)
                (target / 'FAILED.txt').write_text(str(failure))
                raise
            try:
                Path(source).rmdir()
            except OSError:
                pass  # Publication succeeded; an empty staging dir is harmless.
            return
        raise OSError(error, os.strerror(error), str(target))


def materialize(plan, destination):
    destination = Path(destination).absolute()
    if destination.exists() or destination.is_symlink():
        raise FileExistsError(destination)
    staging = Path(tempfile.mkdtemp(prefix='.' + destination.name + '.staging-', dir=destination.parent))
    try:
        payloads = {'plan.json': canonical(plan.document),
                    'inputs.json': canonical(plan.document['inputs']),
                    'provenance.json': canonical({role: p['provenance'] for role, p in
                                                  plan.document['processes'].items()})}
        if plan.document['schema_version'] == 2:
            from .resources import resource_payloads, bind_values
            payloads.update(resource_payloads(plan.document['resources']))
        for role, process in plan.document['processes'].items():
            nodes = process['nodes']
            if plan.document['schema_version'] == 2:
                nodes = bind_values(nodes, plan.document['resources'], destination)
            payloads['parameters/' + role + '.yaml'] = dump(nodes).encode()
        for relative, raw in payloads.items():
            path = staging / relative
            path.parent.mkdir(exist_ok=True)
            with path.open('xb') as stream:
                stream.write(raw)
                stream.flush()
                os.fsync(stream.fileno())
        manifest = dict(schema_version=1, semantic_sha256=plan.semantic_sha256,
                        files={key: sha256(raw) for key, raw in payloads.items()})
        if plan.document['schema_version'] == 2:
            manifest.update(schema_version=2, bound_root=str(destination))
        manifest['bundle_sha256'] = sha256(canonical(manifest))
        with (staging / 'COMPLETE.json').open('xb') as stream:
            stream.write(canonical(manifest))
            stream.flush()
            os.fsync(stream.fileno())
        load_bundle(staging, _staging_root=destination)
        _rename_noreplace(staging, destination)
        return destination
    except Exception as error:
        (staging / 'COMPLETE.json').unlink(missing_ok=True)
        (staging / 'FAILED.txt').write_text(str(error))
        raise


def load_bundle(directory, _staging_root=None, *, allow_relocated=False):
    directory = Path(directory).absolute()
    marker = directory / 'COMPLETE.json'
    if marker.is_symlink():
        raise ValueError('Bundle marker cannot be a symlink')
    manifest = strict_json(stable_read(marker))
    fields(manifest, 'schema_version semantic_sha256 files bundle_sha256' +
           (' bound_root' if manifest.get('schema_version') == 2 else ''), 'bundle manifest')
    if type(manifest['schema_version']) is not int or manifest['schema_version'] not in (1, 2):
        raise ValueError('Unsupported bundle schema')
    expected = manifest.pop('bundle_sha256')
    if sha256(canonical(manifest)) != expected:
        raise ValueError('Bundle manifest hash mismatch')
    if type(manifest['files']) is not dict:
        raise ValueError('Invalid bundle file table')
    payloads = {}
    for relative, digest in manifest['files'].items():
        if relative not in ('plan.json', 'inputs.json', 'provenance.json') and not re.fullmatch(r'parameters/[a-z][a-z0-9_]*\.yaml|resources/[a-z][a-z0-9_]*', relative):
            raise ValueError('Unexpected bundle path: ' + relative)
        path = directory / relative
        if path.is_symlink() or path.parent.is_symlink():
            raise ValueError('Bundle artifacts cannot be symlinks')
        raw = stable_read(path)
        if sha256(raw) != digest:
            raise ValueError('Bundle artifact hash mismatch: ' + relative)
        payloads[relative] = raw
    if 'plan.json' not in payloads:
        raise ValueError('Missing plan')
    plan = RunPlan(strict_json(payloads['plan.json']))
    wanted = {'plan.json', 'inputs.json', 'provenance.json'} | {'parameters/' + role + '.yaml' for role in plan.document['processes']}
    if plan.document['schema_version'] == 2:
        from .resources import resource_payloads, bind_values
        resources = resource_payloads(plan.document['resources'])
        wanted.update(resources)
        if (not allow_relocated and Path(manifest.get('bound_root','')).resolve()!=Path(_staging_root or directory).resolve()):
            raise ValueError('Bundle moved from its bound resource root')
        if any(payloads.get(name) != raw for name, raw in resources.items()):
            raise ValueError('Resource payload differs from plan')
    actual = {str(p.relative_to(directory)) for p in directory.rglob('*') if p.is_file()}
    if set(payloads) != wanted or actual != wanted | {'COMPLETE.json'}:
        raise ValueError('Bundle file coverage mismatch')
    if payloads['inputs.json'] != canonical(plan.document['inputs']) or payloads['provenance.json'] != canonical(
            {role: p['provenance'] for role, p in plan.document['processes'].items()}):
        raise ValueError('Bundle input/provenance mismatch')
    for role, process in plan.document['processes'].items():
        nodes = process['nodes']
        if plan.document['schema_version'] == 2:
            nodes = bind_values(nodes, plan.document['resources'], Path(manifest['bound_root']))
        if payloads['parameters/' + role + '.yaml'] != dump(nodes).encode():
            raise ValueError('Parameters differ from plan: ' + role)
    if plan.semantic_sha256 != manifest['semantic_sha256']:
        raise ValueError('Semantic hash mismatch')
    return plan
