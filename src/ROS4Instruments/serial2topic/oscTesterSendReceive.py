import random
import time
import threading
from pythonosc import dispatcher
from pythonosc import osc_server
from pythonosc import udp_client

def motor1_handler(unused_addr, *args):
    print(f"Received message on /ros_osc/motor1: {args}")

def motor2_handler(unused_addr, *args):
    print(f"Received message on /ros_osc/motor2: {args}")

def send_random_float(client):
    while True:
        rand_val = random.uniform(0.0, 1.0)
        client.send_message("/ros_osc/randVal", rand_val)
        print(f"Sent random value: {rand_val} to /ros_osc/randVal")
        time.sleep(10)

def main():
    # Create dispatcher and map the addresses to their handlers
    disp = dispatcher.Dispatcher()
    disp.map("/ros_osc/motor1", motor1_handler)
    disp.map("/ros_osc/motor2", motor2_handler)

    # Define the IP and port to listen on for incoming messages
    ip = "0.0.0.0"  # Listen on all available interfaces
    port = 9500

    # Create the server
    server = osc_server.BlockingOSCUDPServer((ip, port), disp)
    print(f"Serving on {ip}:{port}")

    # Set up the client to send OSC messages
    client_ip = "128.214.153.144"  # Target IP address (change if needed)
    client_port = 8080       # Target port (change if needed)
    client = udp_client.SimpleUDPClient(client_ip, client_port)

    # Start a thread to send random floats
    sender_thread = threading.Thread(target=send_random_float, args=(client,))
    sender_thread.daemon = True
    sender_thread.start()

    # Start the server
    server.serve_forever()

if __name__ == "__main__":
    main()
