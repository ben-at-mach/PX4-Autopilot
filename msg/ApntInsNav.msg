# apnt_ins output-predictor solution in ECEF, vehicle-carried local level (VCLL) and local tangent plane (LTP) frames
#
# Smooth, low-latency output: IMU-propagated state tracked toward the filter state (see apnt_ins_output.hpp). Not used by any
# controller. Body frame is FRD. Quaternions are (w, x, y, z) and rotate body to the named frame.

uint64 timestamp                # [us] Time since system start
uint64 timestamp_sample         # [us] Timestamp of the IMU sample

bool valid                      # Filter initialized and healthy
bool aided                      # Iridium measurement fused within the last 10 s
uint8 reset_counter             # Increments when the filter is (re)initialized

# ECEF
float64[3] position_ecef        # [m]
float32[3] velocity_ecef        # [m/s]
float32[4] q_ecef               # Body FRD to ECEF

# VCLL: NED axes at the vehicle's latitude and longitude. Position is geodetic.
float64 latitude_deg            # [deg]
float64 longitude_deg           # [deg]
float32 altitude_ellipsoid      # [m]
float32[3] velocity_vcll        # [m/s] North, east, down
float32[4] q_vcll               # Body FRD to vehicle-carried NED

# LTP: NED axes fixed at the origin
float64 ltp_origin_latitude_deg   # [deg]
float64 ltp_origin_longitude_deg  # [deg]
float32 ltp_origin_altitude_ellipsoid # [m]
float32[3] position_ltp         # [m] North, east, down from the origin, exact tangent plane
float32[3] velocity_ltp         # [m/s]
float32[4] q_ltp                # Body FRD to the NED axes at the origin

float32[3] angular_velocity     # [rad/s] Body, gyro bias corrected
float32[3] acceleration_ecef    # [m/s^2] Coordinate acceleration (d velocity_ecef / dt)

float32 position_sigma_ecef     # [m] 1 sigma of the filter position (root of the trace of the 3x3 block over 3)
float32 pending_position        # [m] Filter-minus-output position correction not yet applied
float32 pending_attitude        # [rad] Filter-minus-output attitude correction not yet applied
