import time
from rpi_ws281x import PixelStrip, Color
# LED configuration
LED_COUNT = 30 # Number of LEDs
LED_PIN = 18 # GPIO pin connected to the data line
LED_FREQ_HZ = 800000 # Frequency in hertz
LED_DMA = 10 # DMA channel
LED_BRIGHTNESS = 255 # Brightness (0-255)
LED_INVERT = False # Invert signal if needed
# Initialize the strip
strip = PixelStrip(LED_COUNT, LED_PIN, LED_FREQ_HZ, LED_DMA, LED_INVERT, LED_BRIGHTNESS)
strip.begin()
# Function to light up LEDs
def color_wipe(strip, color, wait_ms=50):
   for i in range(strip.numPixels()):
       strip.setPixelColor(i, color)
       strip.show()
       time.sleep(wait_ms / 1000.0)
# Main program
if __name__ == '__main__':
   try:
       while True:
           color_wipe(strip, Color(255, 0, 0)) # Red
           color_wipe(strip, Color(0, 255, 0)) # Green
           color_wipe(strip, Color(0, 0, 255)) # Blue
   except KeyboardInterrupt:
       color_wipe(strip, Color(0, 0, 0), 10) # Turn off LEDs



