# HealthState v1

`HealthState` is an additive companion published on the resolved existing status
topic plus `/state`. It does not replace or change SensorHealth, BridgeStatus or
TfContractStatus. Old bags retain their original serialization and old consumers
retain their input contracts. Header timestamps match the corresponding legacy
status; they describe the status observation, not a new sensor measurement.

Components: sensor, localization, velocity adapter, safety gate, bridge. Flags in
HealthState.msg are stable cause bits generated directly from producer conditions.
`detail` is human-readable and may change independently. Gate source masks report
all required/missing/stale/unhealthy sources, including local and extended terrain.
The adapter additionally declares its source and target frames.

Consumers must reject unknown schema versions/components/bits and inconsistent
healthy/flag/source combinations. Legacy parsing is allowed only where no new
producer has been observed. Once a companion is observed, missing, stale, invalid
or contradictory structured evidence cannot fall back to a favorable legacy text.
The readiness checker retains the old topic liveness and physical-frame checks.

Waiting for an adapter command requires valid TF and COMMAND_STALE alone. Gate
waiting requires a fresh safe adapter output and only SOURCE_UNHEALTHY with the
adapter source bit. Gate COMMAND_STALE means missing gate input and never grants
readiness. STARTUP_INHIBIT can be expected only by the explicit startup-held check;
it does not excuse an additional fault. Recovery hold and bypass are not ready.
SPEED_LIMITED is informational while the gate is otherwise healthy.

The actuation gate already consumes structural legacy booleans and retains those
inputs and all timeout/hold/limit behavior. This migration removes diagnostic-text
dependencies from readiness, not from an existing wire protocol. Combined runtime
validation and both old/new consumer tests are required before release.
