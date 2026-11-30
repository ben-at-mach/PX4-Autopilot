# GNSS receiver clock solution, decoded from the u-blox UBX-NAV-CLOCK message.

uint64 timestamp        # [us] Time since system start
uint64 timestamp_sample # [us] Timestamp of the raw data

uint32 device_id # Unique device ID for the sensor that does not change between power cycles

int32 clock_bias_ns          # [ns] Receiver clock bias
int32 clock_drift_nsps       # [ns/s] Receiver clock drift
uint32 time_accuracy_ns      # [ns] Time accuracy estimate
uint32 frequency_accuracy_pps # [ps/s] Frequency accuracy estimate
