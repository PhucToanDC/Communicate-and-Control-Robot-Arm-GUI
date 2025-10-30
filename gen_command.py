import numpy as np

HEADER_SIZE = 32

# Define Command No. (Command ID)
CMD_ID_SERVO_ON = 0x83
CMD_ID_READ_ROBOT_POS = 0x75
CMD_ID_MOVE_ROBOT_CARTESIAN = 0x8A
CMD_ID_MOVE_ROBOT_PULSE = 0x8B
CMD_ID_STATUS_READING = 0x72
CMD_ID_LOAD_SAVE_JOB = 0x00
CMD_ID_LOAD_JOB_TO_YRC = 0x02
CMD_ID_SAVE_JOB_TO_PC = 0x03

## Define Header Item Position in the Header
# Request
CMD_DATA_SIZE = 6
CMD_PROCESS_DIVISION = 9
CMD_ACK = 10
CMD_REQUEST_ID = 11
CMD_BLOCK_NUM = 12
CMD_ID_ADDRESS = 24
CMD_INSTANCE = 26
CMD_ATTRIBUTE = 28
CMD_SERVICE = 29
# Answer Sub-header
RES_STATUS = 25
RES_STATUS_SIZE = 26
RES_STATUS_ERROR = 28

# Data bytes position
DATA_BYTE0 = 32
DATA_BYTE1 = 33
DATA_BYTE2 = 34
DATA_BYTE3 = 35

DATA_X_AXIS = 52
DATA_Y_AXIS = 56
DATA_Z_AXIS = 60
DATA_ROLL_ANGLE = 64
DATA_PITCH_ANGLE = 68
DATA_YAW_ANGLE = 72

DATA_MOVE_ROBOT_NUMBER = 0
DATA_MOVE_STATION_NUM = 4
DATA_MOVE_SPEED_TYPE = 8
DATA_MOVE_SPEED = 12
DATA_MOVE_COORDINATE = 16
DATA_MOVE_X_CARTESIAN = 20
DATA_MOVE_Y_CARTESIAN = 24
DATA_MOVE_Z_CARTESIAN = 28
DATA_MOVE_ROLL_CARTESIAN = 32
DATA_MOVE_PITCH_CARTESIAN = 36
DATA_MOVE_YAW_CARTESIAN = 40
DATA_MOVE_USER_COORDINATE = 64

# Settings ACK
CMD_HEADER_ACK_REQUEST = 0x00
CMD_HEADER_ACK_NOT_REQUEST = 0x01

# Settings processing division
CMD_HEADER_PROCESS_ROBOT_CONTROL = 0x01
CMD_HEADER_PROCESS_FILE_CONTROL = 0x02


# Settings for Servo command
CMD_HEADER_SERVO = 0x83
CMD_HEADER_SERVO_DATA_SIZE = 0x04
CMD_HEADER_SERVO_INSTANCE_HOLD = 0x01
CMD_HEADER_SERVO_INSTANCE_ON = 0x02
CMD_HEADER_SERVO_HLOCK = 0x03
CMD_HEADER_SERVO_ATTRIBUTE = 0x01
CMD_HEADER_SERVO_SERVICE = 0x10


# Settings header for Read position
CMD_HEADER_READ_POS_DATA_SIZE = 0x00
CMD_HEADER_READ_POS_INSTANCE_CARTESIAN = 0x65
CMD_HEADER_READ_POS_INSTANCE_PULSE = 0x01
CMD_HEADER_READ_POS_ATTRIBUTE_DATA_TYPE = 0x01
CMD_HEADER_READ_POS_ATTRIBUTE_ALL = 0x00
CMD_HEADER_READ_POS_ATTRIBUTE_6TH_AXIS = 0x0B
CMD_HEADER_READ_POS_SERVICE_SINGLE = 0x0E
CMD_HEADER_READ_POS_SERVICE_ALL = 0x01

# Settings header for Move Robot
CMD_HEADER_MOVE_CARTESIAN_DATA_SIZE = 0x68
CMD_HEADER_MOVE_INSTANCE_LINK_ABSOLUTE = 0x01
CMD_HEADER_MOVE_INSTANCE_STRAIGHT_ABSOLUTE = 0x02
CMD_HEADER_MOVE_INSTANCE_STRAIGHT_INCREMENT = 0x03
CMD_HEADER_MOVE_ATTRIBUTE = 0x01
CMD_HEADER_MOVE_SERVICE_ALL = 0x02

# Settings data for servo
CMD_DATA_SERVO_ON = 0x01
CMD_DATA_SERVO_OFF = 0x02

# Settings data for move robot
CMD_DATA_MOVE_SPEED_TYPE_LINK = 0x00
CMD_DATA_MOVE_SPEED_TYPE_V_SPEED = 0x01
CMD_DATA_MOVE_SPEED_TYPE_VR_SPEED = 0x02
CMD_DATA_MOVE_COORDINATE_BASE = 0x10
CMD_DATA_MOVE_COORDINATE_ROBOT = 0x11
CMD_DATA_MOVE_COORDINATE_USER = 0x12
CMD_DATA_MOVE_COORDINATE_TOOL = 0x13

RES_VALUE_SERVO_STATUS_NORMAL = 0x00
RES_VALUE_SERVO_STATUS_SIZE_ONE_WORD = 0x01
RES_VALUE_SERVO_STATUS_SIZE_TWO_WORD = 0x02

READ_POSITION_PULSE = 0
READ_POSITION_XYZ = 1

# Init header
header = bytearray([
    0x59, 0x45, 0x52, 0x43, # 0-3: Identifier -> fixed YERC
    0x20, 0x00, # 4-5: Header part size -> fixed 0x0020
    0x00, 0x00, # 6-7: Data part size -> Variable
    0x03, 0x01, # 8: Reserve 1 -> fixed 3, 9: Processing Division -> 1 (robot control)
    0x00, 0x00, # 10: ACK ->  0 (request), 11: Request ID (increase each time)
    0x00, 0x00, 0x00, 0x00, # 12-15: Block No. -> request = 0
    0x39, 0x39, 0x39, 0x39, 0x39, 0x39, 0x39, 0x39, # 16-23: Reserve 2 -> fixed to 99999999
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, # 24-29: Sub-header
    0x00, 0x00  # 30-31: Padding: Reserve
    ])

# Init data
data_to_send = bytearray(4)

# Init move data
move_cartesian_data = bytearray(104)
move_cartesian_data[DATA_MOVE_ROBOT_NUMBER] = 0x01
move_cartesian_data[DATA_MOVE_USER_COORDINATE] = 0x01

move_pulse_data = bytearray(88)
move_pulse_data[DATA_MOVE_ROBOT_NUMBER] = 0x01


def setServoOn(request_id_index):
    cmd = header + data_to_send
    cmd[CMD_DATA_SIZE] = 4
    cmd[CMD_REQUEST_ID] = request_id_index
    cmd[CMD_ID_ADDRESS] = CMD_ID_SERVO_ON
    cmd[CMD_INSTANCE] = CMD_HEADER_SERVO_INSTANCE_ON
    cmd[CMD_ATTRIBUTE] = CMD_HEADER_SERVO_ATTRIBUTE
    cmd[CMD_SERVICE] = CMD_HEADER_SERVO_SERVICE
    cmd[DATA_BYTE0] = CMD_DATA_SERVO_ON
    return cmd

def setServoOff(request_id_index):
    cmd = header + data_to_send
    cmd[CMD_DATA_SIZE] = 4
    cmd[CMD_REQUEST_ID] = request_id_index
    cmd[CMD_ID_ADDRESS] = CMD_ID_SERVO_ON
    cmd[CMD_INSTANCE] = CMD_HEADER_SERVO_INSTANCE_ON
    cmd[CMD_ATTRIBUTE] = CMD_HEADER_SERVO_ATTRIBUTE
    cmd[CMD_SERVICE] = CMD_HEADER_SERVO_SERVICE
    cmd[DATA_BYTE0] = CMD_DATA_SERVO_OFF
    return cmd

def readRobotPosition(request_id_index):
    cmd = header
    cmd[CMD_DATA_SIZE] = 0 # no data part
    cmd[CMD_REQUEST_ID] = request_id_index
    cmd[CMD_DATA_SIZE] = CMD_HEADER_READ_POS_DATA_SIZE
    cmd[CMD_ID_ADDRESS] = CMD_ID_READ_ROBOT_POS
    cmd[CMD_INSTANCE] = CMD_HEADER_READ_POS_INSTANCE_CARTESIAN
    cmd[CMD_ATTRIBUTE] = CMD_HEADER_READ_POS_ATTRIBUTE_ALL
    cmd[CMD_SERVICE] = CMD_HEADER_READ_POS_SERVICE_ALL
    return cmd

def readRobotPulse(request_id_index):
    cmd = header
    cmd[CMD_DATA_SIZE] = 0 # no data part
    cmd[CMD_REQUEST_ID] = request_id_index
    cmd[CMD_DATA_SIZE] = CMD_HEADER_READ_POS_DATA_SIZE
    cmd[CMD_ID_ADDRESS] = CMD_ID_READ_ROBOT_POS
    cmd[CMD_INSTANCE] = CMD_HEADER_READ_POS_INSTANCE_PULSE
    cmd[CMD_ATTRIBUTE] = CMD_HEADER_READ_POS_ATTRIBUTE_ALL
    cmd[CMD_SERVICE] = CMD_HEADER_READ_POS_SERVICE_ALL
    return cmd

def initRobot(robot_number):
    move_cartesian_data[DATA_MOVE_ROBOT_NUMBER] = robot_number

def setRobotPositionCartesian(request_id_index, coordinate, move_type, speed_type, speed, position):
    cmd = header + move_cartesian_data
    # cmd[CMD_DATA_SIZE] = 104
    cmd[CMD_REQUEST_ID] = request_id_index
    cmd[CMD_DATA_SIZE] = CMD_HEADER_MOVE_CARTESIAN_DATA_SIZE
    cmd[CMD_ID_ADDRESS] = CMD_ID_MOVE_ROBOT_CARTESIAN
    cmd[CMD_INSTANCE] = move_type
    cmd[CMD_ATTRIBUTE] = CMD_HEADER_MOVE_ATTRIBUTE
    cmd[CMD_SERVICE] = CMD_HEADER_MOVE_SERVICE_ALL

    if speed < 0:
        speed = 0

    speed_u = speed*10
    x_u = np.int32(position[0]*1000)
    y_u = np.int32(position[1]*1000)
    z_u = np.int32(position[2]*1000)
    roll_u = np.int32(position[3]*10000)
    pitch_u = np.int32(position[4]*10000)
    yaw_u = np.int32(position[5]*10000)

    cmd[DATA_MOVE_SPEED_TYPE+HEADER_SIZE] = speed_type
    cmd[DATA_MOVE_COORDINATE+HEADER_SIZE] = coordinate

    def data4Byte(base, offset, value):
        value = int(value)
        cmd[base+offset+3] = (value>>24) & 0xFF
        cmd[base+offset+2] = (value>>16) & 0xFF
        cmd[base+offset+1] = (value>>8) & 0xFF
        cmd[base+offset] = value & 0xFF

    data4Byte(HEADER_SIZE, DATA_MOVE_SPEED, speed_u)
    data4Byte(HEADER_SIZE, DATA_MOVE_X_CARTESIAN, x_u)
    data4Byte(HEADER_SIZE, DATA_MOVE_Y_CARTESIAN, y_u)
    data4Byte(HEADER_SIZE, DATA_MOVE_Z_CARTESIAN, z_u)
    data4Byte(HEADER_SIZE, DATA_MOVE_ROLL_CARTESIAN, roll_u)
    data4Byte(HEADER_SIZE, DATA_MOVE_PITCH_CARTESIAN, pitch_u)
    data4Byte(HEADER_SIZE, DATA_MOVE_YAW_CARTESIAN, yaw_u)

    return cmd

def setRobotPositionPulse(request_id_index, move_type, speed_type, speed, pulses):
    cmd = header + move_pulse_data
    cmd[CMD_DATA_SIZE] = 88
    cmd[CMD_REQUEST_ID] = request_id_index
    cmd[CMD_ID_ADDRESS] = CMD_ID_MOVE_ROBOT_PULSE
    cmd[CMD_INSTANCE] = move_type
    cmd[CMD_ATTRIBUTE] = CMD_HEADER_MOVE_ATTRIBUTE
    cmd[CMD_SERVICE] = CMD_HEADER_MOVE_SERVICE_ALL

    if speed < 0:
        speed = 0

    speed_u = speed*10
    j1_u = np.uint32(pulses[0])
    j2_u = np.uint32(pulses[1])
    j3_u = np.uint32(pulses[2])
    j4_u = np.uint32(pulses[3])
    j5_u = np.uint32(pulses[4])
    j6_u = np.uint32(pulses[5])

    cmd[DATA_MOVE_SPEED_TYPE+HEADER_SIZE] = speed_type

    def data4Byte(base, offset, value):
        value = int(value)
        cmd[base+offset+3] = (value>>24) & 0xFF
        cmd[base+offset+2] = (value>>16) & 0xFF
        cmd[base+offset+1] = (value>>8) & 0xFF
        cmd[base+offset] = value & 0xFF
    
    data4Byte(HEADER_SIZE, DATA_MOVE_SPEED, speed_u)
    data4Byte(HEADER_SIZE, 16, j1_u)
    data4Byte(HEADER_SIZE, 20, j2_u)
    data4Byte(HEADER_SIZE, 24, j3_u)
    data4Byte(HEADER_SIZE, 28, j4_u)
    data4Byte(HEADER_SIZE, 32, j5_u)
    data4Byte(HEADER_SIZE, 36, j6_u)

    return cmd