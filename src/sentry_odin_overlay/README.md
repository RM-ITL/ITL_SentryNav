# sentry_odin_overlay

`sentry_odin_overlay` is an optional overlay location for Odin1 adapter experiments and third-party SDK integration.

## Boundary

- It is ignored by default with `COLCON_IGNORE`.
- It is not required by `sentry_sensor_pipeline` or the default `ITL_SentryNav` build.
- It must remain opt-in: remove `COLCON_IGNORE` only in a local overlay that intentionally provides the Odin SDK and device-specific configuration.
- Default Mid360 sensor pipeline behavior must not depend on Odin code, Odin SDK headers, Odin libraries, or an Odin device.
