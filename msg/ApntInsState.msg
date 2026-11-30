# State of the apnt_ins filter (ECEF INS EKF aided by Iridium APNT range rate, pseudorange and baro)
#
# Runs next to EKF2 and is not used by any controller. Attitude error is expressed in the ECEF frame.

uint64 timestamp                # [us] Time since system start
uint64 timestamp_sample         # [us] Timestamp of the IMU sample the state is valid at

bool valid                      # Filter initialized, healthy and recently aided
bool aided                      # Fused an Iridium measurement within the last 10 s
float32 time_since_aiding       # [s] Since the last fused range rate or pseudorange, -1 if never

float64[3] position_ecef        # [m]
float64 latitude_deg            # [deg]
float64 longitude_deg           # [deg]
float32 altitude_ellipsoid      # [m]
float32[3] velocity_ecef        # [m/s]
float32[3] velocity_ned         # [m/s]
float32[4] q                    # Quaternion rotation from the FRD body frame to the NED earth frame

float32[3] gyro_bias            # [rad/s] Body frame
float32[3] accel_bias           # [m/s^2] Body frame
float32 clock_drift             # [m/s] Receiver clock drift seen by range rate
float64 clock_bias              # [m] Receiver clock bias relative to the first pseudorange
float32 baro_bias               # [m]

float32[3] position_std         # [m] ECEF
float32[3] velocity_std         # [m/s] ECEF
float32[3] attitude_std         # [rad] ECEF frame
float32 clock_drift_std         # [m/s]
float32 clock_bias_std          # [m]

float32 delay_estimate          # [s] Latest Iridium measurement delay used for the delayed update

uint32 n_rr_fused               # [-] Range rate measurements fused
uint32 n_rr_rejected            # [-] Rejected by the innovation gate
uint32 n_pr_fused               # [-] Pseudorange measurements fused
uint32 n_pr_rejected            # [-] Rejected by the innovation gate
uint32 n_dropped                # [-] Dropped before fusion (unusable, too late or not finite)
uint32 n_resets                 # [-] Filter initializations since start

uint8 init_position_source        # Source of the last initialization position and velocity: 0 EKF2, 1 Iridium APNT, 2 command line
uint8 init_attitude_source        # Source of the last initialization attitude: 0 EKF2, 1 accelerometer and magnetometer, 2 accelerometer and command line heading
