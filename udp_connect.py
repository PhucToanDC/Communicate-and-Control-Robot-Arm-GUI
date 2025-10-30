import socket
import threading

class UDPConnection:
    def __init__(self, server_ip, server_port, client_ip, client_port):
        self.robot_ip = server_ip
        self.robot_port = server_port
        self.pc_ip = client_ip
        self.pc_port = client_port
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.buffer = b""
        self.runningStatus = False

    def connect(self) -> bool:
        try:
            self.socket.bind((self.pc_ip, self.pc_port))
            self.runningStatus = True
            threading.Thread(target=self.ready_read, daemon=True).start()
            return True
        except socket.error as e:
            print(f"Cannot connect UDP: {e}")
            return False
        
    def disconnect(self):
        self.socket.close()

    def sendData(self, data: bytes):
        self.socket.sendto(data, (self.robot_ip, self.robot_port))

    def ready_read(self):
        while self.runningStatus:
            try:
                data, addr = self.socket.recvfrom(1024)
                self.buffer = data
                print(f"Received from {addr}: {data}")
            except socket.error as e:
                print(f"Error receiving UDP data: {e}")

    def get_udp_data(self):
        return self.buffer