# Per-arm contact observations. Success means the configured contact test passed.
# If invalid, success is false and the source stamp is zero.
bool left_success
bool right_success
bool left_valid
bool right_valid
# Source time in Unix nanoseconds, independently sampled for each wrist.
int64 left_stamp_ns
int64 right_stamp_ns
