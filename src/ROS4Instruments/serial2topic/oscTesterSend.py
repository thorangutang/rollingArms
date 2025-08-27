# send_osc.py
from pythonosc import udp_client
import time
import random

def main():
    ip = "128.214.153.144"  # IP address of the OSC server
    port = 8080       # Port of the OSC server

    # Create a UDP client
    client = udp_client.SimpleUDPClient(ip, port)

    try:
        while True:
            # Generate random values
            filter_value = random.uniform(0, 2)    # Random float between 0 and 2
            volume_value = random.uniform(0, 1)    # Random float between 0 and 1
            note_values = [random.randint(60, 72) for _ in range(3)]  # Random integers between 60 and 72

            # Send OSC messages with random values
            client.send_message("/ros_osc/filter", filter_value)
            client.send_message("/ros_osc/volume", volume_value)
            client.send_message("/ros_osc/note", note_values)

            print(f"OSC messages sent: filter={filter_value}, volume={volume_value}, note={note_values}")

            # Wait for 1 second before sending the next message
            time.sleep(0.02)

    except KeyboardInterrupt:
        print("Stopped sending OSC messages.")

if __name__ == "__main__":
    main()
