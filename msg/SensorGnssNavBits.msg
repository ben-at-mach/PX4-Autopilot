# Raw broadcast navigation words for one satellite/signal, for onboard decoding, logging and replay.
# Use for anything the driver does not decode into ephemeris or ionosphere/UTC messages.

uint32 MESSAGE_VERSION = 0

uint64 timestamp			# time since system start (microseconds)
uint64 timestamp_sample			# system time when the last word was received (microseconds)
uint32 device_id			# unique device ID for the sensor

uint8 gnss_id
uint8 sv_id
uint8 sig_id
int8 freq_id				# GLONASS frequency slot offset (-7..+6), 0 otherwise
uint8 channel				# receiver tracking channel
uint8 num_words				# number of valid entries in words
uint8 MAX_WORDS = 16
uint32[16] words			# words as delivered by the receiver, frame dependent bit packing

uint8 ORB_QUEUE_LENGTH = 16		# a receiver emits one message per tracked satellite in a burst
