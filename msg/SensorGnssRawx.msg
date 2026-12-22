# Complete UBX RXM-RAWX epoch, up to 128 observations. Larger epochs are rejected.
# Receiver values and encodings are not normalized.
uint64 timestamp # local publication time, microseconds since boot
uint32 device_id
uint16 epoch_id # local sequence, wraps modulo 65536

float64 rcv_tow # receiver time of week, seconds
uint16 week
int8 leap_s
uint8 num_meas
uint8 rec_stat
uint8 version
uint8[2] reserved1

uint8 MAX_MEASUREMENTS = 128

float64[128] pr_mes # pseudorange, metres, including values marked invalid by trk_stat
float64[128] cp_mes # carrier phase, cycles
float32[128] do_mes # Doppler, Hz
uint8[128] gnss_id
uint8[128] sv_id
uint8[128] sig_id
uint8[128] freq_id # original UBX encoding
uint16[128] locktime # milliseconds
uint8[128] cno # dB-Hz
uint8[128] pr_stdev # original encoded byte
uint8[128] cp_stdev # original encoded byte
uint8[128] do_stdev # original encoded byte
uint8[128] trk_stat
uint8[128] reserved2
