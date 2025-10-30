from udp import UDP
import gen_command
from PyQt5.QtCore import QObject, pyqtSignal, pyqtSlot

class YRC1000micro_com(QObject):
    dataUIReceivedSignal = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)
        # Request/response indices
        self.request_id_index = 0
        self.response_id_index = 0
        # Byte array to store command IDs for each request
        self.request_code = bytearray(256)
        # Initialize robot position and pulse
        self.robot_position = [0.0] * 6
        self.robot_pulse = [0.0] * 6
        # udp communication
        self.udp_client = UDP()
        self.udp_address = None # string
        self.udp_port = None # integer
        # Type of position read: READ_POSITION_XYZ or READ_POSITION_PULSE
        self.read_position_type = None
        # Connect UDP's signal to callback function
        self.udp_client.dataReceivedSignal.connect(self.YRC1000microDataCallback)

    def YRC1000microConnect(self) -> bool:
        if self.udp_client.udpConnect("0.0.0.0", 0):
            return True
        else:
            return False
        
    def YRC1000microDisconnect(self):
        self.udp_client.udpDisconnect()

    def YRC1000microSetConnection(self, address: str, port: int):
        self.udp_address = address
        self.udp_port = port

    def YRC1000microOnServo(self):
        data = gen_command.setServoOn(self.request_id_index)
        self.udp_client.sendData(self.udp_address, self.udp_port, data)
        self.request_code[self.request_id_index] = gen_command.CMD_ID_SERVO_ON
        self.request_id_index = (self.request_id_index+1)%256 # 0-255

    def YRC1000microOffServo(self):
        data = gen_command.setServoOff(self.request_id_index)
        self.udp_client.sendData(self.udp_address, self.udp_port, data)
        self.request_code[self.request_id_index] = gen_command.CMD_ID_SERVO_ON
        self.request_id_index = (self.request_id_index+1)%256 # 0-255

    def YRC1000microReadPosition(self):
        data = gen_command.readRobotPosition(self.request_id_index)
        self.udp_client.sendData(self.udp_address, self.udp_port, data)
        self.request_code[self.request_id_index] = gen_command.CMD_ID_READ_ROBOT_POS
        self.read_position_type = gen_command.READ_POSITION_XYZ
        self.request_id_index = (self.request_id_index+1)%256 # 0-255

    def YRC1000microReadPulse(self):
        data = gen_command.readRobotPulse(self.request_id_index)
        self.udp_client.sendData(self.udp_address, self.udp_port, data)
        self.request_code[self.request_id_index] = gen_command.CMD_ID_READ_ROBOT_POS
        self.read_position_type = gen_command.READ_POSITION_PULSE
        self.request_id_index = (self.request_id_index+1)%256 # 0-255

    @pyqtSlot()
    def YRC1000microDataCallback(self):
        # Callback function for processing received UDP data
        data = self.udp_client.getUdpData()
        # print("Received data: ", data)

        res_id_index = data[gen_command.CMD_REQUEST_ID]
        response_id = self.request_code[res_id_index]
        # print("response id: ", response_id)

        if response_id == gen_command.CMD_ID_READ_ROBOT_POS:
            if self.read_position_type == gen_command.READ_POSITION_XYZ:
                self.YRC1000microReadRobotPositionResponse(data)
            elif self.read_position_type == gen_command.READ_POSITION_PULSE:
                self.YRC1000microReadPulseResponse(data)
        
        self.dataUIReceivedSignal.emit()

    def YRC1000microReadRobotPositionResponse(self, data: bytes):
        def get_int32(offset):
            value = (data[offset+3]<<24)|(data[offset+2]<<16)|(data[offset+1]<<8)|(data[offset])
            if value & 0x80000000:
                value -= 0x100000000
            return value
        
        x_axis = get_int32(gen_command.DATA_X_AXIS)
        y_axis = get_int32(gen_command.DATA_Y_AXIS)
        z_axis = get_int32(gen_command.DATA_Z_AXIS)
        roll_angle = get_int32(gen_command.DATA_ROLL_ANGLE)
        pitch_angle = get_int32(gen_command.DATA_PITCH_ANGLE)
        yaw_angle = get_int32(gen_command.DATA_YAW_ANGLE)

        self.robot_position[0] = x_axis/1000.0
        self.robot_position[1] = y_axis/1000.0
        self.robot_position[2] = z_axis/1000.0
        self.robot_position[3] = roll_angle/10000.0
        self.robot_position[4] = pitch_angle/10000.0
        self.robot_position[5] = yaw_angle/10000.0
    
    def YRC1000microReadPulseResponse(self, data: bytes):
        def get_int32(offset):
            value = (data[offset+3]<<24)|(data[offset+2]<<16)|(data[offset+1]<<8)|(data[offset])
            if value & 0x80000000:
                value -= 0x100000000
            return value
        
        j1 = get_int32(gen_command.DATA_X_AXIS)
        j2 = get_int32(gen_command.DATA_Y_AXIS)
        j3 = get_int32(gen_command.DATA_Z_AXIS)
        j4 = get_int32(gen_command.DATA_ROLL_ANGLE)
        j5 = get_int32(gen_command.DATA_PITCH_ANGLE)
        j6 = get_int32(gen_command.DATA_YAW_ANGLE)

        self.robot_pulse[0] = j1
        self.robot_pulse[1] = j2
        self.robot_pulse[2] = j3
        self.robot_pulse[3] = j4
        self.robot_pulse[4] = j5
        self.robot_pulse[5] = j6

    def updateRobotPosition(self):
        return self.robot_position
    
    def updateRobotPulse(self):
        return self.robot_pulse
    
    def YRC1000microMoveCartesian(self, coordinate: int, move_type: int, speed_type: int, speed: float, position: list):
        data = gen_command.setRobotPositionCartesian(self.request_id_index, coordinate, move_type, speed_type, speed, position)
        self.udp_client.sendData(self.udp_address, self.udp_port, data)
        self.request_code[self.request_id_index] = gen_command.CMD_ID_MOVE_ROBOT_CARTESIAN
        self.request_id_index = (self.request_id_index+1)%256 # 0-255

    def YRC1000microMovePulse(self, move_type: int, speed_type: int, speed: float, pulses: list):
        data = gen_command.setRobotPositionPulse(self.request_id_index, move_type, speed_type, speed, pulses)
        self.udp_client.sendData(self.udp_address, self.udp_port, data)
        self.request_code[self.request_id_index] = gen_command.CMD_ID_MOVE_ROBOT_PULSE
        self.request_id_index = (self.request_id_index+1)%256 # 0-255