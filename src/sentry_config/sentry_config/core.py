"""Pure, strict configuration resolution, shared by source CLI and installed launches.

Fixed precedence: defaults -> profile ancestors -> selected profile -> explicit overrides.
No ROS graph access, environment overrides, eval, or fallback from installed data to source files.
"""
import copy
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import re

import yaml

from .schema import BINDINGS, SPECS, validate_combination, validate_value

MODULES = ("execution", "localization", "navigation")
PROFILES = ("competition", "first_trial", "standalone_frame", "production_sim")
# The first migration does not select a whole-stack profile at runtime. Constrain the
# built-in overlays to the keys their actual launch paths consume; custom profiles
# remain offline previews until a launch plan explicitly adopts them.
PROFILE_PARENTS = {"competition": None, "first_trial": "competition",
                   "standalone_frame": "competition", "production_sim": "first_trial"}
PROFILE_KEYS = {
    "competition": {key for key, spec in SPECS.items() if spec.required},
    "first_trial": {key for key in SPECS if key.startswith("navigation.validation.")} | {
        "execution.gate.max_planar_speed_mps", "execution.gate.max_angular_speed_radps"},
    "standalone_frame": {"execution.command_timeout_s"},
    "production_sim": set(),
}
BOUNDARY = ("Resolved logical tuning keys, not a live ROS parameter dump or a complete launch graph. "
            "Native/component configuration also lives under config/; query an entry plan for adopted values. "
            "Wiring/clock/mode remain explicit entry contracts. "
            "--set is a preview; it does not change files or running nodes.")


class UniqueLoader(yaml.SafeLoader):
    pass


def _unique_mapping(loader, node, deep=False):
    result = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        if not isinstance(key, str) or key in result:
            raise ValueError(f"YAML keys must be unique strings: {key!r} (line {key_node.start_mark.line + 1})")
        result[key] = loader.construct_object(value_node, deep=deep)
    return result


UniqueLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _unique_mapping)


def load_yaml(text):
    value = yaml.load(text, Loader=UniqueLoader)
    if not isinstance(value, dict):
        raise ValueError("Expected a YAML mapping")
    return value


def typed_equal(left, right):
    if type(left) is not type(right):
        return False
    if isinstance(left, dict):
        return left.keys() == right.keys() and all(typed_equal(left[key], right[key]) for key in left)
    if isinstance(left, list):
        return len(left) == len(right) and all(typed_equal(a, b) for a, b in zip(left, right))
    return left == right


def _leaves(mapping, prefix="", ancestors=()):
    if not isinstance(mapping, dict):
        raise ValueError(f"Expected mapping at {prefix}")
    if id(mapping) in ancestors:
        raise ValueError(f"Recursive YAML alias at {prefix}")
    for key, value in mapping.items():
        if not key or "." in key:
            raise ValueError(f"Use nested, non-empty tuning keys, not dotted YAML keys: {key!r}")
        path = f"{prefix}.{key}" if prefix else key
        if isinstance(value, dict):
            if not value:
                raise ValueError(f"Empty tuning section: {path}")
            yield from _leaves(value, path, (*ancestors, id(mapping)))
        else:
            yield path, value


def installed_config_root():
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory("sentry_config")) / "config"


def value_text(value):
    return str(value).lower() if isinstance(value, bool) else str(value)


@dataclass
class ResolvedConfig:
    profile: str
    root: Path
    values: dict
    history: dict
    files: dict
    layers: list
    documentation: dict

    def text(self, key):
        return value_text(self.values[key])

    def node_parameters(self, group):
        return {name: self.values[key] for name, key in BINDINGS[group].items()}

    def explain(self, key):
        if key not in self.values:
            raise ValueError(f"{key}: not present in profile {self.profile}")
        return dict(key=key, value=self.values[key], **SPECS[key].metadata(),
                    history=copy.deepcopy(self.history[key]),
                    documentation=copy.deepcopy(self.documentation[key]))

    def report(self):
        encoded = json.dumps(self.values, sort_keys=True, allow_nan=False).encode()
        return dict(schema_version=1, profile=self.profile, config_root=str(self.root),
                    values=copy.deepcopy(self.values), sources=copy.deepcopy(self.history),
                    documentation=copy.deepcopy(self.documentation), files=dict(self.files),
                    layers=list(self.layers), value_sha256=hashlib.sha256(encoded).hexdigest(),
                    boundary=BOUNDARY)


def source_locations(text):
    """Locate YAML leaves and quote adjacent comments from the same frozen text.

    Comments are display text only. Structured contracts continue to come from schema.
    Tuple paths avoid ambiguity between literal dotted ROS keys and nested YAML keys.
    """
    lines = text.splitlines()
    locations = {}

    def walk(node, path=(), ancestors=()):
        if not isinstance(node, yaml.MappingNode) or id(node) in ancestors:
            return
        for key, value in node.value:
            current = (*path, key.value)
            line = key.start_mark.line
            comments = []
            for previous in reversed(lines[:line]):
                stripped = previous.strip()
                if not stripped.startswith("#"):
                    break
                comments.insert(0, stripped[1:].strip())
            locations[current] = dict(line=line + 1, excerpt="\n".join(comments),
                                      yaml_line=lines[line])
            walk(value, current, (*ancestors, id(node)))

    walk(yaml.compose(text, Loader=UniqueLoader))
    return locations


class ConfigRepository:
    """One explicit tuning entry: modular @4, or frozen-compatible @2/@3 data."""
    def __init__(self, root=None, *, reader=None):
        self.root = (Path(root) if root is not None else installed_config_root()).resolve()
        self._reader = reader
        self._hashes, self._locations, self._documents = {}, {}, {}
        self._total_bytes = 0
        filename = "tuning.yaml"
        path = self.root / filename
        try:
            document = self._read_document(filename)
        except FileNotFoundError as error:
            raise FileNotFoundError(f"{path}: missing active tuning.yaml; no legacy fallback. "
                                    "Use params convert --legacy-root DIR --output FILE for offline migration.") from error
        version = document.get("schema_version")
        if type(version) is not int or version not in (2, 3, 4, 5):
            raise ValueError(f"{path}: unsupported schema_version (expected tuning format 2, 3 or 4)")
        self.version = version
        allowed = {"schema_version", "defaults", "profiles"} | ({"native"} if version >= 3 else set())
        if version == 5:
            allowed |= {"resources", "application"}
            for key in ("resources", "application"):
                self.source_path(document.get(key))
        self.application = document.get("application")
        self.resources = document.get("resources")
        if document.keys() - allowed:
            raise ValueError(f"{path}: unknown fields {sorted(document.keys() - allowed)}")
        self._native = document.get("native") if version >= 3 else None
        if self._native is not None:
            self._validate_native(self._native, path)
        profiles = document.get("profiles")
        if (not isinstance(profiles, dict) or not profiles or
                (version < 5 and set(PROFILES) - profiles.keys())):
            raise ValueError(f"{path}: profiles must contain all four built-in profiles")
        if len(profiles) > 64:
            raise ValueError(f"{path}: too many profiles")
        for name in profiles:
            self._name(name)
        self._profile_files = {}
        if version >= 4:
            sources = document.get("defaults")
            if (not isinstance(sources, list) or not sources or len(sources) > 64
                    or any(not isinstance(p, str) for p in sources)):
                raise ValueError(f"{path}: format 4 defaults must list configuration files")
            references = sources + list(profiles.values())
            if any(not isinstance(p, str) for p in references) or len(set(references)) != len(references):
                raise ValueError(f"{path}: configuration references must be unique file paths")
            default_sections = [(name, "", self._read_document(name)) for name in sources]
            self._profiles = {}
            for name, relative in profiles.items():
                self._profiles[name] = None if version == 5 else self._read_document(relative)
                self._profile_files[name] = relative
        else:
            default_sections = [(filename, "defaults.", document.get("defaults"))]
            self._profiles = profiles
            self._profile_files = {name: filename for name in profiles}
        self._defaults, self._history = {}, {}
        for source, prefix, section in default_sections:
            for key, value in _leaves(section):
                validate_value(key, value)
                if not SPECS[key].required:
                    raise ValueError(f"{source}: {key} belongs in the first_trial profile")
                if key in self._defaults:
                    raise ValueError(f"{source}: duplicate default owner for {key}")
                self._defaults[key] = value
                self._history[key] = [dict(value=value, file=source, key=prefix + key, layer="module")]
        validate_combination(self._defaults)

    @staticmethod
    def source_path(relative):
        if (not isinstance(relative, str) or not re.fullmatch(r"[A-Za-z0-9_./-]+\.ya?ml", relative)
                or Path(relative).is_absolute() or any(part in (".", "..", "") for part in relative.split("/"))
                or relative == "tuning.yaml"):
            raise ValueError(f"Invalid relative configuration source: {relative!r}")
        return relative

    def _read_document(self, relative):
        if relative != "tuning.yaml":
            self.source_path(relative)
        if relative in self._documents:
            raise ValueError("Repeated configuration source: " + relative)
        path = self.root / relative
        if self._reader is None:
            from .plan import stable_read
            content = stable_read(path, max_bytes=1024 * 1024)
        else:
            content = self._reader(path)
        if len(content) > 1024 * 1024:
            raise ValueError("Configuration file exceeds 1 MiB: " + str(path))
        self._total_bytes += len(content)
        if self._total_bytes > 16 * 1024 * 1024:
            raise ValueError("Configuration sources exceed 16 MiB")
        try:
            text = content.decode("utf-8")
            document = load_yaml(text)
        except (UnicodeError, ValueError, yaml.YAMLError) as error:
            raise ValueError(f"{path}: {error}") from error
        self._hashes[relative] = hashlib.sha256(content).hexdigest()
        self._locations[relative] = source_locations(text)
        self._documents[relative] = document
        return document

    @staticmethod
    def _validate_native(native, path):
        """Format 3 may declare explicit native sources; structure only, no file reads."""
        kinds = ("nav2_sources", "localization_sources")
        if not isinstance(native, dict) or set(native) - set(kinds):
            raise ValueError(f"{path}: native must be a mapping with only registered source kinds")
        for kind in kinds:
            sources = native.get(kind, {})
            if not isinstance(sources, dict):
                raise ValueError(f"{path}: native.{kind} must be a mapping")
            for name, value in sources.items():
                if not isinstance(name, str) or not re.fullmatch(r"[a-z][a-z0-9_]*", name):
                    raise ValueError(f"{path}: invalid native source name {name!r}")
                if not isinstance(value, str) or not value:
                    raise ValueError(f"{path}: native.{kind}.{name} must be a nonempty path string")

    @property
    def native(self):
        return copy.deepcopy(self._native) if self._native is not None else None

    @staticmethod
    def _name(name):
        if not isinstance(name, str) or not re.fullmatch(r"[a-z][a-z0-9_]*", name):
            raise ValueError(f"Invalid profile name: {name!r}")

    @property
    def profiles(self):
        return tuple(self._profiles)

    def _profile_chain(self, name, stack=()):
        self._name(name)
        if name in stack:
            raise ValueError("Profile inheritance cycle: " + " -> ".join((*stack, name)))
        if len(stack) >= 32:
            raise ValueError("Profile inheritance is too deep")
        if name not in self._profiles:
            raise ValueError(f"tuning.yaml: unknown profile {name!r}")
        if self._profiles[name] is None:
            self._profiles[name] = self._read_document(self._profile_files[name])
        document = self._profiles[name]
        label = self._profile_files[name] + ("#profiles." + name if self.version < 4 else "")
        if not isinstance(document, dict):
            raise ValueError(f"{label}: expected mapping")
        extra = document.keys() - {"extends", "description", "values"}
        if extra:
            raise ValueError(f"{label}: unknown fields {sorted(extra)}")
        if "description" in document and type(document["description"]) is not str:
            raise ValueError(f"{label}: description must be a string")
        if "values" not in document or not isinstance(document["values"], dict):
            raise ValueError(f"{label}: values must be a mapping")
        parent = document.get("extends")
        chain = self._profile_chain(parent, (*stack, name)) if parent is not None else []
        # Profile precedence is explicit YAML data. All known logical keys may
        # be overridden; consumer coverage is checked by the selected entry.
        if self.version < 5 and name in PROFILE_PARENTS and parent != PROFILE_PARENTS[name]:
            raise ValueError(f"{label}: runtime profile must extend {PROFILE_PARENTS[name]!r}")
        return chain + [(name, document["values"])]

    def resolve(self, profile="competition", overrides=None):
        values = copy.deepcopy(self._defaults)
        history = copy.deepcopy(self._history)
        layers = list(dict.fromkeys(row[0]["file"] for row in history.values()))
        for name, overlay in self._profile_chain(profile):
            filename = self._profile_files[name]
            prefix = "values." if self.version >= 4 else "profiles." + name + ".values."
            layers.append(filename + ("#profiles." + name if self.version < 4 else ""))
            for key, value in _leaves(overlay):
                validate_value(key, value)
                values[key] = value
                history.setdefault(key, []).append(dict(value=value, file=filename,
                    key=prefix + key, layer=name))
        documentation = {}
        for key, rows in history.items():
            owner = rows[-1]
            filename = owner["file"]
            location = self._locations[filename][tuple(owner["key"].split("."))]
            documentation[key] = dict(file=filename, key=owner["key"],
                sha256=self._hashes[filename], **location)
        for key, value in (overrides or {}).items():
            validate_value(key, value)
            # Optional validation keys can first appear in an explicit offline preview.
            documentation.setdefault(key, dict(file=None, key=key, line=None,
                                               excerpt="", yaml_line="", sha256=None))
            values[key] = value
            history.setdefault(key, []).append(dict(value=value, file="<explicit override>",
                                                     key=key, layer="override"))
        if overrides:
            layers.append("<explicit override>")
        validate_combination(values)
        return ResolvedConfig(profile, self.root, values, history, dict(self._hashes), layers, documentation)


def resolve(profile="competition", root=None, overrides=None):
    return ConfigRepository(root).resolve(profile, overrides)


def diff(left, right):
    """Value and source changes are separate; preserve false/0/0.0 distinctions."""
    changes = []
    for key in sorted(left.values.keys() | right.values.keys()):
        before, after = left.values.get(key), right.values.get(key)
        value_changed = (key not in left.values or key not in right.values or not typed_equal(before, after))
        source_changed = left.history.get(key) != right.history.get(key)
        if value_changed or source_changed:
            changes.append(dict(key=key, before=before, after=after, value_changed=value_changed,
                                source_changed=source_changed, before_source=left.history.get(key),
                                after_source=right.history.get(key)))
    return changes
