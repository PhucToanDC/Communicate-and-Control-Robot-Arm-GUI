import socket

server_ip = "192.168.1.7"
server_port = 10040

server_socket =  socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
server_socket.bind((server_ip, server_port))
print(f"UDP server up and listening on {server_ip}:{server_port}")

while True:
    data, client_address = server_socket.recvfrom(1024)
    # message = data.decode()
    message = data
    print(f"Received from {client_address}: {message.hex()}")

    # response_message = message.upper()

    # server_socket.sendto(response_message.encode(), client_address)
    # print(f"Sent back to {client_address}: {response_message}")