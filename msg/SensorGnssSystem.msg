# GNSS receiver system load, decoded from the u-blox UBX-MON-SYS message.

uint64 timestamp        # [us] Time since system start
uint64 timestamp_sample # [us] Timestamp of the raw data

uint32 device_id # Unique device ID for the sensor that does not change between power cycles

uint8 boot_type # [@enum BOOT_TYPE] Why the receiver last started
uint8 BOOT_TYPE_UNKNOWN        = 0
uint8 BOOT_TYPE_COLD_START     = 1
uint8 BOOT_TYPE_WATCHDOG       = 2
uint8 BOOT_TYPE_HARDWARE_RESET = 3
uint8 BOOT_TYPE_HARDWARE_BACKUP = 4
uint8 BOOT_TYPE_SOFTWARE_STANDBY = 5
uint8 BOOT_TYPE_SOFTWARE_RESET = 6
uint8 BOOT_TYPE_VIO_FAIL       = 7
uint8 BOOT_TYPE_VDD_X_FAIL     = 8
uint8 BOOT_TYPE_VDD_RF_FAIL    = 9
uint8 BOOT_TYPE_V_CORE_HIGH_FAIL = 10
uint8 BOOT_TYPE_SYSTEM_RESET   = 11

uint8 cpu_load        # [%] Highest current load of realtime tasks on all CPUs
uint8 cpu_load_max    # [%] Maximum CPU load since restart
uint8 mem_usage       # [%] Highest current dynamic memory usage
uint8 mem_usage_max   # [%] Maximum dynamic memory usage since restart
uint8 io_usage        # [%] Highest current IO bandwidth usage of all interfaces
uint8 io_usage_max    # [%] Maximum IO bandwidth usage since restart

uint16 notice_count   # [-] Notices since restart
uint16 warning_count  # [-] Warnings since restart
uint16 error_count    # [-] Errors since restart
uint32 run_time_s     # [s] Time since receiver startup
