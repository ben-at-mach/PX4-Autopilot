# Raw multi-constellation, multi-signal GNSS observations for one receiver epoch.
# Vendor agnostic: gnss_id/sv_id/sig_id follow the u-blox/RTCM numbering used in gnss_estimation_msgs.
# One instance per receiver (orb_advertise_multi, distinguished by device_id).
# Struct-of-arrays layout, entry i of every per-observation array describes one satellite/signal.

uint32 MESSAGE_VERSION = 0

uint64 timestamp			# time since system start (microseconds)
uint64 timestamp_sample			# system time of the measurement epoch (microseconds)
uint32 device_id			# unique device ID for the sensor

uint8 TIME_SYSTEM_GPS = 0
uint8 TIME_SYSTEM_GALILEO = 1
uint8 TIME_SYSTEM_BEIDOU = 2
uint8 TIME_SYSTEM_GLONASS = 3
uint8 TIME_SYSTEM_UTC = 4
uint8 time_system			# time system of gps_week/tow_s (receiver time of measurement)
uint16 gps_week				# week number in time_system
float64 tow_s				# time of week of the measurement epoch [s]
int8 leap_seconds			# GPS-UTC [s], valid only if LEAP_SECONDS_UNKNOWN is not set
int8 LEAP_SECONDS_UNKNOWN = -128

uint8 receiver_status			# receiver specific status bits, e.g. clock steering applied
uint8 num_obs				# number of valid entries in the per-observation arrays
bool truncated				# true if the receiver tracked more than MAX_OBS signals

uint8 MAX_OBS = 64

# Identity. gnss_id uses the u-blox gnssId numbering (0 GPS, 1 SBAS, 2 Galileo, 3 BeiDou, 5 QZSS, 6 GLONASS, 7 NavIC).
uint8[64] gnss_id
uint8[64] sv_id				# satellite number within the constellation (PRN / slot)
uint8[64] sig_id			# signal ID within the constellation (u-blox numbering)
int8[64] freq_id			# GLONASS frequency slot offset (-7..+6), 0 otherwise

# Measurements. Invalid values are NaN and the matching FLAG_*_VALID bit is cleared.
float64[64] pseudorange_m		# [m]
float64[64] carrier_phase_cycles	# [cycles]
float32[64] doppler_hz			# positive for approaching satellite [Hz]
float32[64] cno_dbhz			# carrier to noise density [dBHz]

# 1-sigma estimates, NaN if unavailable
float32[64] pseudorange_std_m
float32[64] carrier_phase_std_cycles
float32[64] doppler_std_hz

uint16[64] locktime_ms			# carrier phase lock time, saturating at UINT16_MAX [ms]
uint16[64] flags			# FLAG_* bitmask

uint16 FLAG_PSEUDORANGE_VALID = 1
uint16 FLAG_CARRIER_PHASE_VALID = 2
uint16 FLAG_DOPPLER_VALID = 4
uint16 FLAG_HALF_CYCLE_VALID = 8
uint16 FLAG_HALF_CYCLE_SUBTRACTED = 16
uint16 FLAG_SUB_HALF_CYCLE_KNOWN = 32
uint16 FLAG_LOSS_OF_LOCK = 64
