import sys
from PyQt5 import QtWidgets
from gui_lab import Ui_MainWindow
from yrc1000micro_com import YRC1000micro_com
from gen_command import *
from PyQt5.QtGui    import QPixmap
from PyQt5.QtCore import QTimer
from PyQt5.QtSerialPort import QSerialPort, QSerialPortInfo
from video_thread import CameraThread
from serial_com import SerialCom
import math
import numpy as np

yrc1000micro_com = YRC1000micro_com()

class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.ui = Ui_MainWindow()
        self.ui.setupUi(self)

        self.is_connected = False
        self.is_readRobotPos = False
        self.is_readRobotPulse = False

        self.isCalcPos = False
        self.current_obj_pos = [0.0]*6
        self.calc_ready_pos = [0.0]*6

        self.is_auto = False
        self.is_pickingObject = False
        self.reachingTarget = False
        self.readyPick = False
        self.goingToDropPos = False
        self.is_goingHome = False

        self.waitToMoveBtn = False
        self.waitToGoDown = False
        self.waitToDrop = False

        self.current_position = [0.0]*6
        self.target_position = [0.0]*6
        self.ready_object_position = [0.0]*6
        self.move_status = False

        self.obj_vel = 33
        self.robot_vel = 0

        self.obj_class_id = 0
        self.class_drop_pos = [-300, -180, -70, 20, 120]

        self.dist_mm = 0
        self.dist_deg = 0
        self.speed_mm = 0
        self.speed_deg = 0

        self.video_thread = None
        self.serial_thread = None
        self.timer = None

        self.ui.connectBtn.clicked.connect(self.connectBtnClicked)
        self.ui.servoBtn.clicked.connect(self.servoBtnClicked)
        self.ui.getPosBtn.clicked.connect(self.getPosBtnClicked)
        self.ui.getJointsBtn.clicked.connect(self.getJointsBtnClicked)
        self.ui.goHomeBtn.clicked.connect(self.goHomeBtnClicked)
        self.ui.setPosBtn.clicked.connect(self.setPosBtnClicked)

        self.ui.reset_cnt_btn.clicked.connect(self.resetCntBtnClicked)
        self.class_counted = [0, 0, 0, 0, 0]

        self.ui.dist_mmSlide.valueChanged.connect(self.dist_mmUpdate)
        self.ui.dist_degSlide.valueChanged.connect(self.dist_degUpdate)
        self.ui.speed_mmSlide.valueChanged.connect(self.speed_mmUpdate)
        self.ui.speed_degSlide.valueChanged.connect(self.speed_degUpdate)

        moveAxisGroup = {
            self.ui.xIncreaseBtn: (0, +1),
            self.ui.xDecreaseBtn: (0, -1),
            self.ui.yIncreaseBtn: (1, +1),
            self.ui.yDecreaseBtn: (1, -1),
            self.ui.zIncreaseBtn: (2, +1),
            self.ui.zDecreaseBtn: (2, -1),
            self.ui.rollIncreaseBtn: (3, +1),
            self.ui.rollDecreaseBtn: (3, -1),
            self.ui.pitchIncreaseBtn: (4, +1),
            self.ui.pitchDecreaseBtn: (4, -1),
            self.ui.yawIncreaseBtn: (5, +1),
            self.ui.yawDecreaseBtn: (5, -1),
        }
        for btn, (axis, delta) in moveAxisGroup.items():
            btn.clicked.connect(lambda _, a=axis, d=delta: self.moveAxis(a, d))

        self.ui.camBtn.clicked.connect(self.camBtnClicked)
        self.ui.autoBtn.clicked.connect(self.autoBtnClicked)

        self.check_box_group = QtWidgets.QButtonGroup(self)
        self.check_box_group.addButton(self.ui.movjCheck)
        self.check_box_group.addButton(self.ui.movlCheck)
        self.check_box_group.addButton(self.ui.moviCheck)
        self.check_box_group.setExclusive(True)

        self.serial = SerialCom()
        for port_name in QSerialPortInfo.availablePorts():
            self.ui.serialPortComboBox.addItem(port_name.portName())
        self.ui.serialConnectBtn.clicked.connect(self.serialConnectBtnClicked)
        self.ui.uartSendBtn.clicked.connect(self.uartSendBtnClicked)
        self.serial.data_received.connect(self.on_data_received)
        self.serial.error.connect(self.on_error)
        self.serial.connection_changed.connect(self.on_connection_changed)
        self.is_serialConnected = False
        self.Rx_buff = bytes(5)
        self.Tx_buff = bytearray([0x31, 0xA5, 0x01, 0x00, 0x5A])

        yrc1000micro_com.dataUIReceivedSignal.connect(self.uiReceivedSignal)

    def connectBtnClicked(self):
        if not self.is_connected:
            self.ip = self.ui.input_ip.text()
            self.port = int(self.ui.input_port.text())
            self.ui.connectBtn.setText("Disconnect")
            self.is_connected = True

            if yrc1000micro_com.YRC1000microConnect():
                yrc1000micro_com.YRC1000microSetConnection(self.ip, self.port)
                self.ui.statusbar.showMessage(f"Connected to {self.ip}:{self.port}")
            else:
                self.ui.statusbar.showMessage("Connection failed")
        else:
            self.ui.connectBtn.setText("Connect")
            self.ui.statusbar.showMessage("Disconnected")
            yrc1000micro_com.YRC1000microDisconnect()
            self.is_connected = False

    def servoBtnClicked(self):
        if self.ui.servoBtn.text() == "Servo On":
            yrc1000micro_com.YRC1000microOnServo()
            self.ui.servoBtn.setText("Servo Off")
        elif self.ui.servoBtn.text() == "Servo Off":
            yrc1000micro_com.YRC1000microOffServo()
            self.ui.servoBtn.setText("Servo On")

    def setPosBtnClicked(self):
        set_speed = float(self.ui.speedInputTxt.text())
        set_position = [0.0]*6
        set_position[0] = float(self.ui.xInputTxt.text())
        set_position[1] = float(self.ui.yInputTxt.text())
        set_position[2] = float(self.ui.zInputTxt.text())
        set_position[3] = float(self.ui.rollInputTxt.text())
        set_position[4] = float(self.ui.pitchInputTxt.text())
        set_position[5] = float(self.ui.yawInputTxt.text())
        self.target_position = set_position
        self.move_status = True
        
        if self.ui.movjCheck.isChecked():
            yrc1000micro_com.YRC1000microMoveCartesian(CMD_DATA_MOVE_COORDINATE_ROBOT, CMD_HEADER_MOVE_INSTANCE_LINK_ABSOLUTE, CMD_DATA_MOVE_SPEED_TYPE_LINK, set_speed, set_position)
            self.timerStart(500, self.checkPosition)
            self.ui.statusbar.showMessage("Robot is moving to the target...")
        
        if self.ui.movlCheck.isChecked():
            yrc1000micro_com.YRC1000microMoveCartesian(CMD_DATA_MOVE_COORDINATE_ROBOT, CMD_HEADER_MOVE_INSTANCE_STRAIGHT_ABSOLUTE, CMD_DATA_MOVE_SPEED_TYPE_LINK, set_speed, set_position)
        
        if self.ui.moviCheck.isChecked():
            yrc1000micro_com.YRC1000microMoveCartesian(CMD_DATA_MOVE_COORDINATE_ROBOT, CMD_HEADER_MOVE_INSTANCE_STRAIGHT_INCREMENT, CMD_DATA_MOVE_SPEED_TYPE_LINK, set_speed, set_position)

    def getPosBtnClicked(self):
        yrc1000micro_com.YRC1000microReadPosition()
        self.is_readRobotPos = True

    def getJointsBtnClicked(self):
        yrc1000micro_com.YRC1000microReadPulse()
        self.is_readRobotPulse = True

    def uiReceivedSignal(self):
        if self.is_readRobotPos:
            robot_position = yrc1000micro_com.updateRobotPosition()
            self.ui.xOutputTxt.setText(str(robot_position[0]))
            self.ui.yOutputTxt.setText(str(robot_position[1]))
            self.ui.zOutputTxt.setText(str(robot_position[2]))
            self.ui.rollOuputTxt.setText(str(robot_position[3]))
            self.ui.pitchOuputTxt.setText(str(robot_position[4]))
            self.ui.yawOuputTxt.setText(str(robot_position[5]))
            self.current_position = robot_position
            self.is_readRobotPos = False
            if self.isCalcPos:
                self.isCalcPos = False
                self.calcObjPos()

        if self.is_readRobotPulse:
            robot_pulse = yrc1000micro_com.updateRobotPulse()
            self.ui.j1OutputTxt.setText(str(robot_pulse[0]*30/34816))
            self.ui.j2OutputTxt.setText(str(robot_pulse[1]*90/102400))
            self.ui.j3OutputTxt.setText(str(robot_pulse[2]*90/51200))
            self.ui.j4OuputTxt.setText(str(robot_pulse[3]*30/10204))
            self.ui.j5OuputTxt.setText(str(robot_pulse[4]*30/10204))
            self.ui.j6OuputTxt.setText(str(robot_pulse[5]*30/10204))
            self.is_readRobotPulse = False

    def goHomeBtnClicked(self):
        speed = float(self.ui.speedInputTxt.text())
        if speed <= 0:
            speed = 10
        pulses = [0]*6 # all link pulses = 0 -> Home
        yrc1000micro_com.YRC1000microMovePulse(CMD_HEADER_MOVE_INSTANCE_LINK_ABSOLUTE, CMD_DATA_MOVE_SPEED_TYPE_LINK, speed, pulses)

    def dist_mmUpdate(self, value):
        self.dist_mm = value
        self.ui.dist_mm_label.setText(str(self.dist_mm))
    
    def dist_degUpdate(self, value):
        self.dist_deg = value
        self.ui.dist_deg_label.setText(str(self.dist_deg))

    def speed_mmUpdate(self, value):
        self.speed_mm = value
        self.ui.speed_mm_label.setText(str(self.speed_mm))

    def speed_degUpdate(self, value):
        self.speed_deg = value
        self.ui.speed_deg_label.setText(str(self.speed_deg))

    def moveAxis(self, axis_id, delta):
        yrc1000micro_com.YRC1000microReadPosition()
        self.is_readRobotPos = True
        # print("clicked")
        set_speed = self.speed_mm
        if axis_id < 3:
            delta = delta*self.dist_mm
        else:
            delta = delta*self.dist_deg
        QTimer.singleShot(500, lambda: self.doMoveAxis(axis_id, delta, set_speed))

    def doMoveAxis(self, axis_id, delta, set_speed):
        set_position = self.current_position.copy()
        set_position[axis_id] += delta
        print(f"axis {axis_id} delta {delta}")
        yrc1000micro_com.YRC1000microMoveCartesian(CMD_DATA_MOVE_COORDINATE_ROBOT, CMD_HEADER_MOVE_INSTANCE_LINK_ABSOLUTE, CMD_DATA_MOVE_SPEED_TYPE_LINK, set_speed, set_position)

    def serialConnectBtnClicked(self):
        if not self.serial.is_connected():
            port = self.ui.serialPortComboBox.currentText()
            self.serial.connect(port, baudrate=115200)
        else:
            self.serial.disconnect()

    def uartSendBtnClicked(self):
        # data = self.ui.sendUARTtxt.text()
        # data = bytearray([0xAA, 0x55, 0x00, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39])
        if self.Tx_buff[3] < 5:
            self.Tx_buff[3] += 1
        else:
            self.Tx_buff[3] = 0
        if self.Tx_buff:
            self.serial.send(self.Tx_buff)

    def on_data_received(self, data_received):
        self.ui.receiveUARTtxt.setText(str(data_received))
        # if data_received[0] == 0x31 and data_received[1] == 0xA5:
        #     if data_received[2] == 0x02:
        #         self.obj_vel = data_received[3] + data_received[4]/100

    def on_error(self, err_msg):
        self.ui.statusbar.showMessage(f"Error: {err_msg}")

    def on_connection_changed(self, is_connected):
        self.ui.serialConnectBtn.setText("Disconnect" if is_connected else "Connect")
        if is_connected:
            self.ui.statusbar.showMessage("Serial port opened")
        else:
            self.ui.statusbar.showMessage("Serial port closed")

    def camBtnClicked(self):
        if self.ui.camBtn.text() == "Start":
            try:
                self.video_thread = CameraThread()
                self.video_thread.frameReady.connect(self.updateFrame)
                self.video_thread.targetObject.connect(self.targetApproach)
                self.video_thread.start()
                self.ui.camBtn.setText("Stop")
            except Exception as e:
                self.ui.statusbar.showMessage(f"Camera error: {str(e)}")
        else:
            self.stopCamera()
            self.is_auto = False
            self.ui.autoBtn.setText("Auto")
    
    def stopCamera(self):
        try:
            if self.video_thread:
                self.video_thread.stop()
                self.video_thread.wait()
                self.video_thread = None
            self.ui.videoDisplay.clear()
            self.ui.camBtn.setText("Start")
        except Exception as e:
            self.ui.statusbar.showMessage(f"Error stopping camera: {str(e)}")
            print("Error stop camera")

    def updateFrame(self, qimg):
        try:
            pic = QPixmap.fromImage(qimg)
            self.ui.videoDisplay.setPixmap(pic)
        except Exception as e:
            print("Display frame error")

    def closeEvent(self, event):
        self.stopCamera()
        super().closeEvent(event)

    def timerStart(self, interval, callback):
        if self.timer:
            self.timer.stop()

        self.timer = QTimer(self)
        self.timer.setInterval(interval)
        self.timer.timeout.connect(callback)
        self.timer.start()

    def timerStop(self):
        if self.timer:
            self.timer.stop()

    def checkPosition(self):
        yrc1000micro_com.YRC1000microReadPosition()
        self.is_readRobotPos = True
        # Check if reach target
        epsilon = 1.0
        reached = True
        for axis in range(3):
            if abs(self.current_position[axis] - self.target_position[axis]) > epsilon:
                reached = False
                break
            
        if reached:
            for axis in range(3,6):
                if abs((self.current_position[axis] - self.target_position[axis] + 180) % 360 - 180) > epsilon:
                    reached = False
                    break
            
        if reached:
            self.timerStop()
            self.move_status = False # Reached target -> stop moving

            if self.reachingTarget:
                self.reachingTarget = False
                # Go down ready to pick object
                self.goDown()

            if self.readyPick:
                self.readyPick = False
                # Pick object
                QTimer.singleShot(200, self.graspObj)

            if self.goingToDropPos:
                self.goingToDropPos = False
                # Drop object
                self.dropObj()

            if self.is_goingHome:
                self.is_goingHome = False
                self.is_pickingObject = False # Got home -> free
                print("Got Home")

            # self.ui.statusbar.showMessage("Robot reached the target!")

    def autoBtnClicked(self):
        if self.ui.autoBtn.text() == "Auto":
            self.is_auto = True
            self.ui.autoBtn.setText("Manual")
            self.ui.statusbar.showMessage("Auto mode is on!")
        else:
            self.is_auto = False
            self.is_pickingObject = False
            self.isCalcPos = False
            self.reachingTarget = False
            self.readyPick = False
            self.goingToDropPos = False
            self.ui.autoBtn.setText("Auto")
            self.ui.statusbar.showMessage("Auto mode is off!")

    def targetApproach(self, object_position: list, class_id):
        if self.is_auto and not self.is_pickingObject: # mode Auto and not picking any object -> start picking
            self.is_pickingObject = True # busy picking object
            self.robot_vel = float(self.ui.speedInputTxt.text())
            set_speed = self.robot_vel
            set_position = [0.0]*6

            if self.obj_vel == 0 and object_position[1] > -210:
                set_position[0] = object_position[0]
                set_position[1] = object_position[1]
                # set_position[2] = object_position[2]
                set_position[2] = -70
                set_position[3] = 180
                set_position[4] = 0
                set_position[5] = object_position[5]
                self.obj_class_id = class_id
            elif self.obj_vel == 0 and object_position[1] < -210:
                self.ui.statusbar.showMessage("Object is out of reach")
                self.is_pickingObject = False
                return None
            elif self.obj_vel > 0:
                self.isCalcPos = True
                self.current_obj_pos = object_position
                self.obj_class_id = class_id
                yrc1000micro_com.YRC1000microReadPosition()
                self.is_readRobotPos = True
                return None

            self.target_position = set_position
            self.ready_object_position = set_position.copy()
            self.move_status = True
            yrc1000micro_com.YRC1000microMoveCartesian(CMD_DATA_MOVE_COORDINATE_ROBOT, CMD_HEADER_MOVE_INSTANCE_LINK_ABSOLUTE, CMD_DATA_MOVE_SPEED_TYPE_LINK, set_speed, set_position)
            self.reachingTarget = True
            self.timerStart(200, self.checkPosition)
            self.ui.statusbar.showMessage("Robot is reaching the target...")

    def calcObjPos(self):
        current_robot_pos = self.current_position.copy()
        current_robot_pos = np.array(current_robot_pos)
        current_obj_pos = np.array(self.current_obj_pos)
        a = self.robot_vel**2 - self.obj_vel**2
        b = 2*(current_robot_pos[1] - self.current_obj_pos[1]) * self.obj_vel
        c = np.linalg.norm(current_robot_pos[:3] - current_obj_pos[:3])
        c = -(c**2)
        delta = b**2 - 4*a*c

        if delta < 0:
            self.is_pickingObject = False
            return None
        
        t1 = (-b + math.sqrt(delta))/(2*a)
        t2 = (-b - math.sqrt(delta))/(2*a)
        t = 0
        if t1 > 0:
            t = t1
        elif t2 > 0:
            t = t2
        y_target = current_obj_pos[1] + self.obj_vel*t + 20*self.obj_vel/self.robot_vel

        y_target = current_obj_pos[1] + self.obj_vel*t
        vector_s = current_robot_pos[:3] - [current_obj_pos[0], y_target, current_obj_pos[2]]
        s = np.linalg.norm(vector_s)
        vector_s1 = current_robot_pos[:3] - [current_obj_pos[0], y_target, current_obj_pos[2]+20]
        s1 = np.linalg.norm(vector_s1)
        s2 = 20
        # Update velocity
        self.robot_vel = (s1+s2)*self.robot_vel/s

        if y_target < -210:
            self.is_pickingObject = False
            return None
        
        set_speed = self.robot_vel
        set_position = [0.0]*6
        set_position[0] = current_obj_pos[0]
        set_position[1] = y_target
        set_position[2] = -72
        set_position[3] = 180
        set_position[4] = 0
        set_position[5] = current_obj_pos[5]
        print(f"angle = {set_position[5]}")

        self.target_position = set_position
        print("going to wait pos")
        self.ready_object_position = set_position.copy()
        self.move_status = True
        yrc1000micro_com.YRC1000microMoveCartesian(CMD_DATA_MOVE_COORDINATE_ROBOT, CMD_HEADER_MOVE_INSTANCE_LINK_ABSOLUTE, CMD_DATA_MOVE_SPEED_TYPE_LINK, set_speed, set_position)
        self.reachingTarget = True
        self.timerStart(200, self.checkPosition)
        self.ui.statusbar.showMessage("Robot is reaching the target...")

    def goDown(self):
        set_speed = self.robot_vel
        # set_position = self.current_position.copy()
        set_position = self.ready_object_position.copy()
        set_position[2] = -92
        self.target_position = set_position
        self.move_status = True
        yrc1000micro_com.YRC1000microMoveCartesian(CMD_DATA_MOVE_COORDINATE_ROBOT, CMD_HEADER_MOVE_INSTANCE_LINK_ABSOLUTE, CMD_DATA_MOVE_SPEED_TYPE_LINK, set_speed, set_position)
        self.readyPick = True
        self.timerStart(200, self.checkPosition)
        print("GOT DOWN!!!!")
    
    def graspObj(self):
        # self.ui.statusbar.showMessage("Grasped object")
        self.Tx_buff[3] = self.obj_class_id
        self.serial.send(self.Tx_buff)
        QTimer.singleShot(500, self.goToDropObjPos)
        print("GRASPED!!!!")
    
    def goToDropObjPos(self):
        # Move to release position
        # set_speed = self.robot_vel
        set_speed = 100
        set_position = [0.0]*6
        set_position[0] = 130
        set_position[1] = self.class_drop_pos[self.obj_class_id]
        print(f"drop id {self.obj_class_id}")
        set_position[2] = -30
        set_position[3] = 180
        set_position[4] = 0
        set_position[5] = 0
        self.target_position = set_position
        self.move_status = True
        yrc1000micro_com.YRC1000microMoveCartesian(CMD_DATA_MOVE_COORDINATE_ROBOT, CMD_HEADER_MOVE_INSTANCE_LINK_ABSOLUTE, CMD_DATA_MOVE_SPEED_TYPE_LINK, set_speed, set_position)
        self.goingToDropPos = True
        self.timerStart(200, self.checkPosition)
        self.ui.statusbar.showMessage("Robot is moving to drop position...")
        print("GOING TO DROP!!!!")

    def dropObj(self):
        self.ui.statusbar.showMessage("Dropped object")
        print("DROPPED!!!")
        self.Tx_buff[3] = 5
        self.serial.send(self.Tx_buff)
        self.class_counted[self.obj_class_id] += 1
        self.classCount(self.obj_class_id, self.class_counted[self.obj_class_id])
        # self.is_pickingObject = False # ready for next object
        # QTimer.singleShot(1000, self.goHomeBtnClicked)
        QTimer.singleShot(500, self.goingHome)
        
    def goingHome(self):
        self.is_pickingObject = True # busy going home
        # set_speed = self.robot_vel
        set_speed = 100
        set_position = [0.0]*6
        set_position[0] = 185
        set_position[1] = 0
        set_position[2] = 25
        set_position[3] = 180
        set_position[4] = 0
        set_position[5] = 0
        self.target_position = set_position
        self.move_status = True
        yrc1000micro_com.YRC1000microMoveCartesian(CMD_DATA_MOVE_COORDINATE_ROBOT, CMD_HEADER_MOVE_INSTANCE_LINK_ABSOLUTE, CMD_DATA_MOVE_SPEED_TYPE_LINK, set_speed, set_position)
        self.is_goingHome = True
        self.timerStart(200, self.checkPosition)

    def resetCntBtnClicked(self):
        self.ui.class_0_cnt.setText(str(0))
        self.ui.class_1_cnt.setText(str(0))
        self.ui.class_2_cnt.setText(str(0))
        self.ui.class_3_cnt.setText(str(0))
        self.ui.class_4_cnt.setText(str(0))
        self.class_counted = [0]*5

    def classCount(self, class_id, num):
        if class_id == 0:
            self.ui.class_0_cnt.setText(str(num))
        if class_id == 1:
            self.ui.class_1_cnt.setText(str(num))
        if class_id == 2:
            self.ui.class_2_cnt.setText(str(num))
        if class_id == 3:
            self.ui.class_3_cnt.setText(str(num))
        if class_id == 4:
            self.ui.class_4_cnt.setText(str(num))

if __name__ == '__main__':
    app = QtWidgets.QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())