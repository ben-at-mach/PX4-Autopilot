# Innovation of one apnt_ins measurement update, for NIS logging. Iridium range rate and pseudorange, baro, and GNSS pseudorange, Doppler (as range rate) and carrier phase.

uint64 timestamp                # [us] Time since system start
uint64 timestamp_sample         # [us] Time the measurement was applied at

uint8 source                    # [@enum SOURCE]
uint8 SOURCE_RANGE_RATE = 0
uint8 SOURCE_PSEUDORANGE = 1
uint8 SOURCE_BARO = 2
uint8 SOURCE_GNSS_PSEUDORANGE = 3
uint8 SOURCE_GNSS_DOPPLER = 4
uint8 SOURCE_GNSS_CARRIER = 5
uint8 SOURCE_GNSS_DELTA_PHASE = 6

int32 sv_id                     # [-] Satellite ID (GPS PRN for GNSS), 0 for baro
float32 delay                   # [s] Measurement age used for the delayed update, 0 if applied without compensation
float32 innovation              # [m/s] range rate and Doppler, [m] otherwise
float32 innovation_variance     # [m^2/s^2 or m^2]
float32 observation_variance    # [m^2/s^2 or m^2] R including the delay inflation
float32 test_ratio              # innovation^2 / (gate^2 * innovation_variance)
bool fused
bool rejected

uint8 ORB_QUEUE_LENGTH = 64   # one epoch of GNSS observables can publish three per satellite
