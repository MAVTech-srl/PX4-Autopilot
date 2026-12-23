# SITL diagnostic report. Corrections are applied internally before setpoint publication.
uint64 timestamp
uint64 timestamp_sample
float32[3] requested # NED velocity setpoint [m/s]
float32[3] suggested # Constrained velocity [m/s], NaN if not evaluated
float32[3] measured # Local velocity [m/s]
float32 age_s
float32 margin_m # Diagnostic centre-to-obstacle margin including vehicle radius
float32 closest_m # Closest raw hit, NaN if none
uint16 unknown_count # Includes partial observations
uint16 hit_count
uint16 limiting_index # Most restrictive initial constraint, 65535 if none
uint8 status # 0 evaluated, 1 stale, 2 invalid layout/data, 3 no heading match, 4 outside Position or explicit Land, 5 invalid state/setpoint
bool braking # Measured approach exceeds a diagnostic limit
bool land_descent # PX4 owns positive NED Z during explicit Land, no 3D floor constraint
bool enabled # Active 3D velocity filter selected for this task
bool intervened # Input modified or withheld due to invalid sphere
