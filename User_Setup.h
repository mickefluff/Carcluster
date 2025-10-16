// These lines you’ll edit / enable:

#define ST7789_DRIVER

#define TFT_WIDTH  240
#define TFT_HEIGHT 240

// Define the pins you are using:
#define TFT_MOSI  22  // SDA (MOSI)
#define TFT_SCLK  23  // SCK (SPI Clock)
#define TFT_CS    -1   // no CS pin
#define TFT_DC    18   // DC (RS/DC)
#define TFT_RST   4    // RES (Reset)
#define TFT_BL    15   // Shared and connected to gpio15

// --- Second display pinout (no CS) ---
#define TFT_CS2   -1   // no CS on second display
#define TFT_DC2   5    // second display DC
#define TFT_RST2  19   // second display RST
#define TFT_MOSI2 12   // second display MOSI (SDA) = GPIO12
#define TFT_SCLK2 14   // second display SCK  (SCL) = GPIO14
#define TFT_BL2    15   // Shared and connected to gpio15

// NOTE: GPIO1 (TX0) and GPIO3 (RX0) are the ESP32 serial TX/RX pins.
// Using them for SPI (MOSI/SCLK) can interfere with USB/Serial (uploading and Serial0).
// If the second display remains blank prefer other GPIOs for MOSI2/SCLK2 and update these defines.

// BL is now not connected, so remove or comment out TFT_BL