# Indoor 5 diagnostic protocol. Heading-aligned FRD at timestamp_sample.
# Icosphere order from generate_sphere.py FRD-raw-v2. Distances from vehicle centre.
uint64 timestamp
uint64 timestamp_sample
uint32 layout_id
uint16 max_distance_cm
uint16[162] distances_cm # Raw voxel entry, max+1 clear to range, 65535 unknown. Bit 15 = known free prefix ending at unknown.
