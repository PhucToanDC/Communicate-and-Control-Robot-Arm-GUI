from PyQt5.QtCore import QObject, pyqtSignal, pyqtSlot
from PyQt5.QtNetwork import QUdpSocket, QHostAddress

class UDP(QObject):
    # Define a signal to be emitted when data is received
    dataReceivedSignal = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.socket = QUdpSocket(self)
        self.buffer = bytes()

    def udpConnect(self, address: str, port: int) -> bool:
        # Bind the socket to the given address and port
        if self.socket is None:
            self.socket = QUdpSocket(self)
        # status = self.socket.bind(QHostAddress(address), port)
        status = self.socket.bind(QHostAddress("0.0.0.0"), 0)
        print("Connect status:", status)
        # Connect the QUdpSocket's readyRead signal to our readyRead slot
        self.socket.readyRead.connect(self.readyRead)
        return status

    def udpDisconnect(self):
        self.socket.close()
        self.socket = None

    def sendData(self, address: str, port: int, data: bytes):
        self.socket.writeDatagram(data, QHostAddress(address), port)

    @pyqtSlot()
    def readyRead(self):
        # Process all pending datagrams
        while self.socket.hasPendingDatagrams():
            size = self.socket.pendingDatagramSize()
            # Read the datagram into buffer and capture sender info
            self.buffer, sender, senderPort = self.socket.readDatagram(size)
            # Emit our custom signal to notify that new data has been received
            self.dataReceivedSignal.emit()

    def getUdpData(self) -> bytes:
        return self.buffer
