# GNSS receiver communication port statistics, decoded from the u-blox UBX-MON-COMMS message.
# Only ports that have seen traffic are listed.

uint64 timestamp        # [us] Time since system start
uint64 timestamp_sample # [us] Timestamp of the raw data

uint32 device_id # Unique device ID for the sensor that does not change between power cycles

uint8 PORTS_MAX = 8

uint8 tx_errors  # Bit 0 memory allocation error, bit 1 TX buffer full
uint8 output_port # [@enum OUTPUT_PORT] Port this message was output on
uint8 OUTPUT_PORT_NA    = 0
uint8 OUTPUT_PORT_I2C   = 1
uint8 OUTPUT_PORT_UART1 = 2
uint8 OUTPUT_PORT_UART2 = 3
uint8 OUTPUT_PORT_USB   = 4
uint8 OUTPUT_PORT_SPI   = 5

uint8 count # [-] Number of valid entries in the per-port arrays
uint8[4] protocol_id # Protocols counted in messages, 0 UBX, 1 NMEA, 2 RTCM2, 5 RTCM3, 6 SPARTN, 255 unused

uint16[8] port_id           # [-] u-blox port identifier
uint16[8] tx_pending        # [bytes] Pending in transmit buffer
uint32[8] tx_bytes          # [bytes] Sent since start
uint8[8] tx_usage           # [%] Peak transmit buffer usage in the last period
uint8[8] tx_peak_usage      # [%] Peak transmit buffer usage
uint16[8] rx_pending        # [bytes] Pending in receive buffer
uint32[8] rx_bytes          # [bytes] Received since start
uint8[8] rx_usage           # [%] Peak receive buffer usage in the last period
uint8[8] rx_peak_usage      # [%] Peak receive buffer usage
uint16[8] overrun_errors    # [-] 100 ms slots with overrun errors
uint32[8] skipped_bytes     # [bytes] Skipped bytes
uint16[32] messages         # [-] Parsed messages, index port * 4 + protocol slot
