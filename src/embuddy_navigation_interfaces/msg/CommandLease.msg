# Local-host CLOCK_MONOTONIC nanoseconds, NOT ROS/wall time. Not cross-host safe.
# Velocity is an adapter output in bottom-controller input units, not measured m/s.
# One explicit session per writer lifetime; faults require a new writer/session.
string session_id
uint64 sequence
uint64 issued_monotonic_ns
uint16 valid_for_ms
float64[3] body_command
bool controller_ready
