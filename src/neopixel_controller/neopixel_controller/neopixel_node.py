

import time
import board
import busio
import neopixel_spi as neopixel
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

class NeoPixelController(Node):
    def __init__(self):
        super().__init__('neopixel_controller')

        # Configuration parameters
        self.NUM_PIXELS = 12  # Total number of NeoPixels
        self.PIXEL_ORDER = neopixel.RGBW  # Specify RGBW pixel order
        self.DELAY = 0.1  # Delay between color updates

        # Initialize SPI interface using /dev/spidev0.0 (SPI0, GPIO 10/11)
        self.spi = busio.SPI(board.SCLK, MOSI=board.MOSI)

        # Create NeoPixel object
        self.pixels = neopixel.NeoPixel_SPI(self.spi, self.NUM_PIXELS, pixel_order=self.PIXEL_ORDER, auto_write=False)

        # Initialize default brightness and color
        self.brightness = 0.1  # Default brightness
        self.color = (0, 0, 0, 0)  # Default white color

        # Create a subscriber to listen for color and brightness updates
        self.create_subscription(Float32MultiArray, 'neopixel_control', self.control_callback, 10)

        # Timer to update the NeoPixels continuously
        self.create_timer(self.DELAY, self.update_pixels)

    def control_callback(self, msg):
        """Callback for control messages, expects four float values (R, G, B, W) followed by brightness."""
        if len(msg.data) == 5:
            self.color = (int(msg.data[0]), int(msg.data[1]), int(msg.data[2]), int(msg.data[3]))
            self.brightness = float(msg.data[4])
            self.get_logger().info(f'Set color: {self.color}, brightness: {self.brightness}')
        else:
            self.get_logger().warn('Received message with incorrect number of values.')

    def update_pixels(self):
        """Update the NeoPixels with the current color and brightness."""
        adjusted_color = self.set_brightness(self.color, self.brightness)

        for i in range(self.NUM_PIXELS):
            self.pixels[i] = adjusted_color  # Set pixel color
        self.pixels.show()  # Update the display

    def set_brightness(self, color, brightness):
        """Adjust the brightness of a given color."""
        # Clamp brightness between 0.0 and 1.0
        brightness = max(0.0, min(1.0, brightness))
        
        r, g, b, w = color  # Unpack the RGBW components
        
        # First ensure input values don't exceed 255
        r = min(r, 255)
        g = min(g, 255)
        b = min(b, 255)
        w = min(w, 255)
        
        # Then scale by brightness
        r = int(r * brightness)
        g = int(g * brightness)
        b = int(b * brightness)
        w = int(w * brightness)

        return (r, g, b, w)  # Return the adjusted RGBW values

    def cleanup(self):
        """Turn off all NeoPixels."""
        for i in range(self.NUM_PIXELS):
            self.pixels[i] = (0, 0, 0, 0)  # Set pixel to off
        self.pixels.show()  # Update the display

def main(args=None):
    rclpy.init(args=args)

    neopixel_controller = NeoPixelController()

    try:
        rclpy.spin(neopixel_controller)
    except KeyboardInterrupt:
        pass
    finally:
        neopixel_controller.cleanup()  # Turn off NeoPixels on exit
        neopixel_controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
