# Immutable pre-tuning-v2 test inputs

Captured on 2026-10-12 from the actual dirty candidate before changing the resolver.
`profiles_before_tuning_v2.json` was produced by the original directory-format resolver,
not by the new parser; `legacy_tuning/` contains its original seven YAML inputs.

These are historical test fixtures, not editable defaults or installed configuration.
Do not regenerate expected values from the new implementation to make a regression pass.
Runtime resolution never searches this directory. The active source is `config/tuning.yaml`.
