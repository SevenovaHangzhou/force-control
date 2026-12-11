# Read-only raw block produced from one contiguous set of RT control cycles.
# stamp is the monotonic timestamp, in ns, of the last sample in the block.
uint64 stamp
string producer_instance_id
string[14] joint_names
float64[14] position_rad
float64[14] torque_raw_mean
uint16[14] valid_samples
uint16 samples_per_block

# Flattened as left Fx,Fy,Fz,Tx,Ty,Tz, then right Fx,Fy,Fz,Tx,Ty,Tz.
# Values are physical N / N*m from the raw LA77 path, before software bias removal.
float64[12] wrench_mean
uint16[2] wrench_valid_samples

# One entry per joint. NaN means unavailable.
float32[14] temperature_c

# Diagnostic additions; consumers must not use them as control values.
uint64 block_sequence
uint64 dropped_blocks
