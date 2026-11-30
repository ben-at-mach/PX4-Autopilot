# GNSS per-signal tracking status
#
# One entry per tracked signal (satellite and frequency band), decoded from the u-blox UBX-NAV-SIG message.
# Unlike satellite_info, which has one entry per satellite, this exposes per-band C/N0, pseudorange residual,
# signal quality and correction usage, which is needed to see which band of a multi-band receiver is degraded.
# Arrays are parallel. Signals used in the navigation solution are listed first, so truncation drops unused signals.

uint64 timestamp        # [us] Time since system start
uint64 timestamp_sample # [us] Timestamp of the raw data

uint32 device_id # Unique device ID for the sensor that does not change between power cycles

uint8 SIGNALS_MAX = 128

uint8 count   # [-] Number of valid entries in the arrays
uint8 total   # [-] Number of signals reported by the receiver, greater than count if the list was truncated

uint8[128] gnss_id  # [@enum GNSS_ID] Constellation, u-blox gnssId numbering
uint8 GNSS_ID_GPS     = 0
uint8 GNSS_ID_SBAS    = 1
uint8 GNSS_ID_GALILEO = 2
uint8 GNSS_ID_BEIDOU  = 3
uint8 GNSS_ID_QZSS    = 5
uint8 GNSS_ID_GLONASS = 6
uint8 GNSS_ID_NAVIC   = 7

uint8[128] sv_id     # [-] Satellite ID within the constellation, u-blox svId numbering
uint8[128] sig_id    # [-] Signal ID within the constellation, u-blox sigId numbering
uint8[128] freq_id   # [-] GLONASS frequency slot + 7, 0 for other constellations
uint8[128] cno       # [dBHz] Carrier to noise density ratio, 0 when not tracked
int16[128] pr_res    # [0.1 m] Pseudorange residual
uint8[128] quality   # [@enum QUALITY] Signal quality indicator
uint8 QUALITY_NO_SIGNAL      = 0
uint8 QUALITY_SEARCHING      = 1
uint8 QUALITY_ACQUIRED       = 2
uint8 QUALITY_UNUSABLE       = 3
uint8 QUALITY_CODE_LOCKED    = 4 # Code locked and time synchronized
uint8 QUALITY_CARRIER_LOCKED = 5 # Carrier locked and time synchronized, 5 to 7 are carrier locked

uint8[128] correction_source # [@enum CORRECTION_SOURCE] Differential correction source
uint8 CORRECTION_SOURCE_NONE   = 0
uint8 CORRECTION_SOURCE_SBAS   = 1
uint8 CORRECTION_SOURCE_BEIDOU = 2
uint8 CORRECTION_SOURCE_RTCM2  = 3
uint8 CORRECTION_SOURCE_RTCM3_OSR = 4
uint8 CORRECTION_SOURCE_RTCM3_SSR = 5
uint8 CORRECTION_SOURCE_QZSS_SLAS = 6
uint8 CORRECTION_SOURCE_SPARTN    = 7

uint8[128] iono_model # [@enum IONO_MODEL] Ionospheric model used
uint8 IONO_MODEL_NONE            = 0
uint8 IONO_MODEL_KLOBUCHAR_GPS   = 1
uint8 IONO_MODEL_SBAS            = 2
uint8 IONO_MODEL_KLOBUCHAR_BDS   = 3
uint8 IONO_MODEL_DUAL_FREQUENCY  = 8

uint16[128] flags    # [@enum FLAGS] Signal flags, UBX-NAV-SIG sigFlags
uint16 FLAG_HEALTH_MASK       = 3  # 0 unknown, 1 healthy, 2 unhealthy
uint16 FLAG_PR_SMOOTHED       = 4
uint16 FLAG_PR_USED           = 8   # Pseudorange used in the solution
uint16 FLAG_CR_USED           = 16  # Carrier range used in the solution
uint16 FLAG_DO_USED           = 32  # Range rate (Doppler) used in the solution
uint16 FLAG_PR_CORR_USED      = 64
uint16 FLAG_CR_CORR_USED      = 128
uint16 FLAG_DO_CORR_USED      = 256
