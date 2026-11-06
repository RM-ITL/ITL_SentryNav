"""Frozen tuning data, separate from installed compiler identity. No ROS graph access."""
import importlib
from pathlib import Path

from .core import ConfigRepository, installed_config_root
from .plan import InputSnapshot

DEFAULT_INPUT = "config/tuning.yaml"
EXPLICIT_INPUT = "config/explicit_tuning.yaml"
MAX_EXPLICIT_BYTES = 1024 * 1024
COMPILER_MODULES = (
    "sentry_config", "sentry_config.core", "sentry_config.schema", "sentry_config.data",
    "sentry_config.navigation", "sentry_config.plan", "sentry_config.ros_yaml", "sentry_config.cli",
    "sentry_config.layout",
    "sentry_config.application", "sentry_config.components", "sentry_config.geometry",
    "sentry_config.native_contracts", "sentry_config.mppi_contract",
    "sentry_config.native_registry", "sentry_config.native_localization",
    "sentry_config.localizationgen", "sentry_config.nav2gen", "sentry_config.resources",
    "sentry_config.map_validation",
)


class TuningSource:
    """Parse exactly the captured bytes, then resolve every consumer from that repository.

    An explicit file supplies data only, not a source workspace or an override layer.
    Authorization to compile an executable plan stays with bringup's installed identity checks.
    """
    def __init__(self, snapshot=None, *, root=None, config_file=None):
        self.snapshot = snapshot if snapshot is not None else InputSnapshot()
        self.explicit = config_file is not None
        self.identifier = EXPLICIT_INPUT if self.explicit else DEFAULT_INPUT
        self.path = (Path(config_file).expanduser() if self.explicit else
                     Path(root if root is not None else installed_config_root()) / "tuning.yaml").absolute()
        try:
            def read_source(path):
                relative = Path(path).relative_to(self.path.parent.resolve()).as_posix()
                identifier = (self.identifier if relative == "tuning.yaml" else
                              ("explicit_tuning_source/" if self.explicit else "factory_tuning_source/") + relative)
                source_path = self.path if relative == "tuning.yaml" else self.path.parent / relative
                return self.snapshot.read(identifier, source_path, max_bytes=MAX_EXPLICIT_BYTES)

            self.repository = ConfigRepository(self.path.parent, reader=read_source)
            if self.explicit and self.repository.version < 5:
                # Legacy syntax retains its original complete profile set.
                for name in self.repository.profiles:
                    self.repository.resolve(name)
        except (OSError, ValueError) as error:
            if self.explicit:
                raise ValueError(f"Explicit tuning file {self.path}: {error}; no fallback") from error
            raise

    def resolve(self, profile, overrides=None):
        if self.explicit and overrides:
            raise ValueError("Explicit tuning data cannot mix preview overrides")
        return self.repository.resolve(profile, overrides)

    def native_sources(self):
        """Explicit native Nav2 source declarations, resolved against the config file.

        Declaring a fragment here replaces the installed factory snapshot for that
        fragment only; undeclared fragments keep the registered factory bytes.
        """
        native = self.repository.native
        if not native or not native.get("nav2_sources"):
            return {}
        from .nav2gen import FRAGMENTS

        result = {}
        for fragment, raw_path in native["nav2_sources"].items():
            if fragment not in FRAGMENTS:
                raise ValueError(
                    f"Explicit tuning file {self.path}: unknown Nav2 fragment {fragment!r}; "
                    f"registered fragments are {sorted(FRAGMENTS)}")
            path = Path(raw_path).expanduser()
            if not path.is_absolute():
                path = self.path.parent / path
            result[fragment] = path
        return result

    def localization_sources(self):
        """Explicit native localization source declarations, resolved against the config file.

        A declared slot replaces the installed factory file for that one
        sentry_localization parameter file; undeclared slots keep the factory bytes.
        """
        native = self.repository.native
        if not native or not native.get("localization_sources"):
            return {}
        from .native_localization import SLOTS

        result = {}
        for slot, raw_path in native["localization_sources"].items():
            if slot not in SLOTS:
                raise ValueError(
                    f"Explicit tuning file {self.path}: unknown localization slot {slot!r}; "
                    f"registered slots are {sorted(SLOTS)}")
            path = Path(raw_path).expanduser()
            if not path.is_absolute():
                path = self.path.parent / path
            result[slot] = path
        return result

    def report(self, compiler_origin):
        return dict(compiler_origin=compiler_origin,
                    config_origin="explicit_file" if self.explicit else
                    "source_preview" if compiler_origin == "source_preview" else "installed_default",
                    input_id=self.identifier, **self.snapshot.report()[self.identifier])


def require_installed_compiler(snapshot):
    """Queries with explicit runtime data also reject a source-imported resolver.

    The accepted symlink-install form is the same as the entry compiler's contract.
    This records parser identity only; executable/plugin/entry admission belongs to a full plan.
    """
    from ament_index_python.packages import get_package_prefix

    prefix = Path(get_package_prefix("sentry_config")).resolve()
    for name in COMPILER_MODULES:
        module = importlib.import_module(name)
        path = Path(module.__file__).absolute()
        if not (path.is_relative_to(prefix) or path.resolve().is_relative_to(prefix)):
            raise ValueError("Source module in installed configuration query: " + name)
        snapshot.read("module/" + name, path)
    from .native_contracts import CATALOG_PATH
    snapshot.read('module/native_parameter_catalog', CATALOG_PATH)
    return prefix


def configuration_info(document):
    """Explain recorded identity without reading today's files or changing old formats."""
    inputs = document["inputs"]
    config_ids = {key for key in inputs if key.startswith("config/")}
    compiler = "installed" if document["mode"] == "installed" else "source_preview"
    if EXPLICIT_INPUT in config_ids:
        if config_ids != {EXPLICIT_INPUT} or compiler != "installed":
            raise ValueError("Explicit tuning requires installed compiler and one exclusive data input")
        return dict(compiler_origin=compiler, config_origin="explicit_file", input_id=EXPLICIT_INPUT,
                    **inputs[EXPLICIT_INPUT])
    if DEFAULT_INPUT in config_ids:
        if config_ids != {DEFAULT_INPUT}:
            raise ValueError("Factory tuning cannot mix legacy or explicit inputs")
        return dict(compiler_origin=compiler,
                    config_origin="installed_default" if compiler == "installed" else "source_preview",
                    input_id=DEFAULT_INPUT, **inputs[DEFAULT_INPUT])
    # Original schema 1/2 bundles retain their directory-layout identities. Do not rewrite
    # or re-read them, nor turn missing identity into runtime attestation.
    return dict(compiler_origin=compiler,
                config_origin="legacy_directory" if config_ids else "not_recorded",
                inputs={key: inputs[key] for key in sorted(config_ids)})
