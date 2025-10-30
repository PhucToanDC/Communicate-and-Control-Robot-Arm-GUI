import socket

server_ip = "10.229.170.54"
server_port = 5005

client_socket =  socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
print(f"Connected to UDP server at {server_ip}:{server_port}")

while True:
    message = input("Enter a message (or 'exit' to quit):")
    if message.lower() == 'exit':
        print("Exiting client.")
        break

    client_socket.sendto(message.encode(), (server_ip, server_port))

    data, _ = client_socket.recvfrom(1024)
    print("Received from server:", data.decode())

client_socket.close()