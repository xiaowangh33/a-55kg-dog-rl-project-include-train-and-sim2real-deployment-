import ctypes

#  共享内存结构体类型为： SOEM_MOTOR_DATA
MOTOR_COUNT = 12
SEMID_COUNT = 1

class MOTOR_DATA(ctypes.Structure):
    _fields_ = [
        ("status_word", ctypes.c_uint16),
        ("actual_position", ctypes.c_int32),
        ("actual_torque", ctypes.c_int16),
        ("mode_display", ctypes.c_int8),
        ("control_word", ctypes.c_uint16),
        ("mode_of_operation", ctypes.c_int8),
        ("target_torque", ctypes.c_int16),
        ("cia402_state", ctypes.c_uint8),
        ("enabled", ctypes.c_uint8),
        ("fault", ctypes.c_uint8),
    ]

class SOEM_MOTOR_DATA(ctypes.Structure):
    _fields_ = [
        ("motor_data", MOTOR_DATA * MOTOR_COUNT),
    ]

# variables (module-level ctypes)
