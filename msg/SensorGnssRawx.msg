# Complete UBX RXM-RAWX epoch. Receiver values and encodings are not normalized.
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

uint8 MAX_MEASUREMENTS = 255

float64[255] pr_mes # pseudorange, metres, including values marked invalid by trk_stat
float64[255] cp_mes # carrier phase, cycles
float32[255] do_mes # Doppler, Hz
uint8[255] gnss_id
uint8[255] sv_id
uint8[255] sig_id
uint8[255] freq_id # original UBX encoding
uint16[255] locktime # milliseconds
uint8[255] cno # dB-Hz
uint8[255] pr_stdev # original encoded byte
uint8[255] cp_stdev # original encoded byte
uint8[255] do_stdev # original encoded byte
uint8[255] trk_stat
uint8[255] reserved2
