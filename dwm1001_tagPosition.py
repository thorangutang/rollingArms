#!/usr/bin/env python3

# Standard library imports
from pathlib import Path
import sys
from typing import NoReturn
import time

# Third party imports
from serial import Serial

# Allows us to find dwm1001 library without installing it
sys.path.append(str(Path(__file__).resolve().parents[1]))
import dwm1001


def main() -> NoReturn:
    serial_handle = Serial("/dev/ttyACM0", baudrate=115_200)
    tag = dwm1001.ActiveTag(serial_handle)
    
    try:
        tag.start_position_reporting()
        
        while True:
            try:
                position = tag.position
                print(position)
                # Optional: Add delay if needed
                # time.sleep(0.1)
            except dwm1001.ParsingError as e:
                print(f"Error: {e}")
                # Optional: Add recovery delay
                # time.sleep(0.5)
            except Exception as e:
                print(f"Unexpected error: {e}")
                # Optional: Add longer recovery delay
                # time.sleep(1)
                
    except KeyboardInterrupt:
        print("\nShutting down gracefully...")
    finally:
        # Clean up serial connection
        if serial_handle.is_open:
            serial_handle.close()
        print("Serial connection closed")


if __name__ == "__main__":
    main()