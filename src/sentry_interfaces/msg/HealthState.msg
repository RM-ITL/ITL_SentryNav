# Additive companion to existing health messages: <resolved legacy topic>/state.
# Never parse detail to decide readiness. Existing message layouts remain unchanged.
uint16 SCHEMA_VERSION=1
uint8 COMPONENT_SENSOR=1
uint8 COMPONENT_LOCALIZATION=2
uint8 COMPONENT_ADAPTER=3
uint8 COMPONENT_GATE=4
uint8 COMPONENT_BRIDGE=5

uint32 INPUT_UNAVAILABLE=1
uint32 INPUT_STALE=2
uint32 INPUT_INVALID=4
uint32 TF_MISSING=8
uint32 TF_STALE=16
uint32 COMMAND_STALE=32
uint32 COMMAND_INVALID=64
uint32 RECOVERY_HOLD=128
uint32 STARTUP_INHIBIT=256
uint32 BYPASS=512
uint32 SPEED_LIMITED=1024
uint32 SOURCE_MISSING=2048
uint32 SOURCE_STALE=4096
uint32 SOURCE_UNHEALTHY=8192
uint32 LOCALIZATION_DIVERGED=16384
uint32 MOCK_LINK=32768
uint32 PORT_CLOSED=65536
uint32 PROTOCOL_MISMATCH=131072
uint32 LINK_TIMEOUT=262144
uint32 LOWER_COMMAND_TIMEOUT=524288
uint32 NO_REQUIRED_SOURCES=1048576
uint32 UNKNOWN_FAULT=2147483648

uint8 SOURCE_SENSOR=1
uint8 SOURCE_LOCALIZATION=2
uint8 SOURCE_ADAPTER=4
uint8 SOURCE_BRIDGE=8
uint8 SOURCE_TERRAIN=16
uint8 SOURCE_TERRAIN_EXT=32

std_msgs/Header header
uint16 schema_version
uint8 component
bool healthy
bool degraded
uint32 flags
# Gate-only source masks. Each required source has at most one failure verdict.
uint8 required_sources
uint8 missing_sources
uint8 stale_sources
uint8 unhealthy_sources
# Adapter-only frame contract. Empty on other components.
string source_frame
string target_frame
string detail
