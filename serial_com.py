from PyQt5.QtCore import QObject, pyqtSignal, QByteArray
from PyQt5.QtSerialPort import QSerialPort, QSerialPortInfo

class SerialCom(QObject):
    # data_received = pyqtSignal(str)
    data_received = pyqtSignal(bytes)
    error = pyqtSignal(str)
    connection_changed = pyqtSignal(bool)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.port = QSerialPort(self)
        self.port.readyRead.connect(self._on_ready_read)
        self.port.errorOccurred.connect(self._on_error)
        self._is_connected = False

    def connect(self, port_name: str, baudrate: int = QSerialPort.Baud115200):
        """Mở kết nối tới cổng COM với baudrate cho trước."""
        if self._is_connected:
            self.disconnect()
        self.port.setPortName(port_name)
        self.port.setBaudRate(baudrate)
        if not self.port.open(QSerialPort.ReadWrite):
            self.error.emit(f"Không thể mở cổng {port_name}: {self.port.errorString()}")
            self._is_connected = False
        else:
            self._is_connected = True
        self.connection_changed.emit(self._is_connected)

    def disconnect(self):
        """Đóng kết nối nếu đang mở."""
        if self._is_connected:
            self.port.close()
            self._is_connected = False
            self.connection_changed.emit(False)

    def is_connected(self) -> bool:
        return self._is_connected
    
    # def send(self, data: str):
    #     if not self._is_connected:
    #         self.error.emit("Chưa kết nối tới cổng nào.")
    #         return
    #     self.port.write(data.encode())

    def send(self, data: bytearray):
        if not self._is_connected:
            self.error.emit("Chưa kết nối tới cổng nào.")
            return
        self.port.write(data)

    # def _on_ready_read(self):
    #     """Xử lý khi có dữ liệu mới từ cổng."""
    #     data = self.port.readAll()              # Đọc tất cả byte đang chờ
    #     if not data.isEmpty():
    #         text = bytes(data).decode()
    #         self.data_received.emit(text)

    def _on_ready_read(self):
        """Xử lý khi có dữ liệu mới từ cổng."""
        data = self.port.readAll()              # Đọc tất cả byte đang chờ
        if not data.isEmpty():
            data = bytes(data)
            self.data_received.emit(data)

    def _on_error(self, error_code):
        """Xử lý khi có lỗi serial xảy ra."""
        # QSerialPort.NoError không phát
        if error_code != QSerialPort.NoError:
            self.error.emit(self.port.errorString())