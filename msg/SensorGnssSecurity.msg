# GNSS signal security state, decoded from the u-blox UBX-SEC-SIG message.
# sensor_gnss carries the summary. This adds the jamming state of each center frequency in use.

uint64 timestamp        # [us] Time since system start
uint64 timestamp_sample # [us] Timestamp of the raw data

uint32 device_id # Unique device ID for the sensor that does not change between power cycles

uint8 BANDS_MAX = 32

bool jamming_detection_enabled
uint8 jamming_state  # [@enum STATE] Receiver wide jamming state
bool spoofing_detection_enabled
uint8 spoofing_state # [@enum SPOOFING_STATE] Spoofing state
uint8 STATE_UNKNOWN = 0
uint8 STATE_OK      = 1
uint8 STATE_WARNING = 2 # Jamming indicated
uint8 SPOOFING_STATE_UNKNOWN  = 0
uint8 SPOOFING_STATE_OK       = 1
uint8 SPOOFING_STATE_INDICATED = 2
uint8 SPOOFING_STATE_AFFIRMED  = 3

uint8 count # [-] Number of valid entries in the band arrays
uint8 total # [-] Number of center frequencies reported by the receiver, greater than count if truncated

uint32[32] center_frequency_khz # [kHz] Center frequency of signals sharing a band, floored to a kHz
bool[32] jammed                 # Signals on this center frequency are considered jammed
