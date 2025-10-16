#include <TFT_eSPI.h>
#include "BluetoothSerial.h"
#include <SPI.h>

TFT_eSPI tft = TFT_eSPI();  // Main screen
BluetoothSerial SerialBT;   // Bluetooth Serial

// --- Second display pinout (no CS) ---
#define TFT_CS2   -1   // no CS on second display
#define TFT_DC2   5    // second display DC
#define TFT_RST2  19   // second display RST
#define TFT_MOSI2 12   // second display MOSI (SDA) = GPIO12
#define TFT_SCLK2 14   // second display SCK  (SCL) = GPIO14

// SPI2 instance for second display (separate MOSI/SCLK)
SPIClass SPI2(HSPI);
SPIClass *disp2SPI = nullptr;
static SPISettings spiSettings2(8000000, MSBFIRST, SPI_MODE0); // Very conservative SPI speed for troublesome wiring/modules; reduce further if needed.

// Speed controller variables
float currentSpeed = 0.0;      // Current speed in km/h
float maxSpeed = 300.0;        // Maximum speed for display scaling (changed to 300)
int speedPin = A0;             // Analog pin for speed input (potentiometer or sensor)
bool useBluetoothSpeed = true; // changed to true so ESP reads values from the app
String bluetoothDeviceName = "ESP32_SpeedMeter"; // Bluetooth device name

// ACS712 Current sensor variables
int currentSensorPin = 34;     // GPIO34 for ACS712 current sensor
float currentAmps = 0.0;       // Current reading in Amperes
float maxCurrent = 30.0;       // Maximum current for display scaling (back to 30A)
float acs712Sensitivity = 0.066; // 66mV/A for ACS712-30A (back to original)
float acs712Offset = 1.65;     // Zero current voltage (3.3V/2 = 1.65V for ESP32)
float acs712ZeroPoint = 1.65;  // Calibrated zero point (will be set during setup)

// Voltage meter variables
int voltagePin = 35;           // Analog pin for 12V battery voltage sensor (GPIO35)
float batteryVoltage = 12.0;   // Current battery voltage
float minVoltage = 8.0;        // Minimum voltage range
float maxVoltage = 16.0;       // Maximum voltage range

// Smooth speed animation variables
float smoothTargetSpeed = 100.0;  // Target for smooth animation
float speedChangeRate = 2.0;      // How fast speed changes (km/h per update)
unsigned long lastDirectionChange = 0;

// Display variables
unsigned long lastUpdate = 0;
const unsigned long updateInterval = 100; // Update every 100ms

// Previous values to reduce flickering
int lastDisplayedSpeed = -1;
float lastDisplayedVoltage = -1.0;
float lastDisplayedCurrent = -1.0;  // Add current tracking
int lastSpeedBarFill = -1;  // Track speed bar fill to reduce gauge flickering
int lastCurrentBarFill = -999;  // Track current bar fill to reduce flickering - set to invalid value to force initial draw
unsigned long lastSpeedUpdate = 0;  // Track when speed counter was last updated

// Individual digit tracking to reduce flickering
int lastHundreds = -1;
int lastTens = -1;
int lastOnes = -1;

// -------------------- Second display manual SPI helpers --------------------
// Toggle reset for display 2
void disp2Reset(int rstPin) {
  pinMode(rstPin, OUTPUT);
  digitalWrite(rstPin, HIGH);
  delay(20);
  digitalWrite(rstPin, LOW);
  delay(20);
  digitalWrite(rstPin, HIGH);
  delay(120);
}

// Send command byte (uses provided SPIClass when using separate bus)
void spi2SendCommand(uint8_t cmd, int csPin, int dcPin, SPIClass *spiDev) {
  SPIClass &spi = spiDev ? *spiDev : SPI;
  spi.beginTransaction(spiSettings2);
  if (csPin >= 0) digitalWrite(csPin, LOW);
  digitalWrite(dcPin, LOW);
  spi.transfer(cmd);
  if (csPin >= 0) digitalWrite(csPin, HIGH);
  spi.endTransaction();
}

// Send data bytes
void spi2SendData(const uint8_t *data, size_t len, int csPin, int dcPin, SPIClass *spiDev) {
  SPIClass &spi = spiDev ? *spiDev : SPI;
  spi.beginTransaction(spiSettings2);
  if (csPin >= 0) digitalWrite(csPin, LOW);
  digitalWrite(dcPin, HIGH);
  for (size_t i = 0; i < len; ++i) spi.transfer(data[i]);
  if (csPin >= 0) digitalWrite(csPin, HIGH);
  spi.endTransaction();
}

// Set address window (ST7789/ILI style)
void setAddrWindow2(int x0, int y0, int x1, int y1, int csPin, int dcPin, SPIClass *spiDev) {
  uint8_t buf[4];
  spi2SendCommand(0x2A, csPin, dcPin, spiDev);
  buf[0] = (x0 >> 8) & 0xFF; buf[1] = x0 & 0xFF; buf[2] = (x1 >> 8) & 0xFF; buf[3] = x1 & 0xFF;
  spi2SendData(buf, 4, csPin, dcPin, spiDev);
  spi2SendCommand(0x2B, csPin, dcPin, spiDev);
  buf[0] = (y0 >> 8) & 0xFF; buf[1] = y0 & 0xFF; buf[2] = (y1 >> 8) & 0xFF; buf[3] = y1 & 0xFF;
  spi2SendData(buf, 4, csPin, dcPin, spiDev);
  spi2SendCommand(0x2C, csPin, dcPin, spiDev);
}

// Fill rectangle on second display with 16-bit RGB565 color
void fillRect2(int x, int y, int w, int h, uint16_t color, int csPin, int dcPin, SPIClass *spiDev) {
  uint8_t hi = (color >> 8) & 0xFF;
  uint8_t lo = color & 0xFF;
  setAddrWindow2(x, y, x + w - 1, y + h - 1, csPin, dcPin, spiDev);

  const int chunkPixels = 1024;
  uint8_t buffer[chunkPixels * 2];
  for (int i = 0; i < chunkPixels; ++i) { buffer[i*2] = hi; buffer[i*2+1] = lo; }

  int total = w * h;
  while (total > 0) {
    int send = (total > chunkPixels) ? chunkPixels : total;
    SPIClass &spi = spiDev ? *spiDev : SPI;
    spi.beginTransaction(spiSettings2);
    if (csPin >= 0) digitalWrite(csPin, LOW);
    digitalWrite(dcPin, HIGH);
    for (int i = 0; i < send * 2; ++i) spi.transfer(buffer[i]);
    if (csPin >= 0) digitalWrite(csPin, HIGH);
    spi.endTransaction();
    total -= send;
  }
}

// Minimal init for typical ST7789-like display (sleep out, pixel format, display on)
void initDisplay2(int csPin, int dcPin, int rstPin, SPIClass *spiDev) {
  if (csPin < 0 && spiDev == nullptr) {
    // OK if csPin < 0 but spiDev must be supplied (we use SPI2). caller ensures spiDev set.
  }
  if (csPin >= 0) pinMode(csPin, OUTPUT);
  pinMode(dcPin, OUTPUT);
  disp2Reset(rstPin);
  spi2SendCommand(0x01, csPin, dcPin, spiDev); // SW reset
  delay(150);
  spi2SendCommand(0x11, csPin, dcPin, spiDev); // sleep out
  delay(150);
  uint8_t pf = 0x55; // 16-bit
  spi2SendCommand(0x3A, csPin, dcPin, spiDev);
  spi2SendData(&pf, 1, csPin, dcPin, spiDev);
  spi2SendCommand(0x29, csPin, dcPin, spiDev); // display on
  delay(50);
}

// Small 5x7 font for a few characters used here (columns LSB=top). Add more patterns if needed.
static const uint8_t font5x7[][5] = {
  // ' ' (space)
  {0x00,0x00,0x00,0x00,0x00},
  // '0'
  {0x3E,0x51,0x49,0x45,0x3E},
  // '1'
  {0x00,0x42,0x7F,0x40,0x00},
  // '2'
  {0x42,0x61,0x51,0x49,0x46},
  // '3'
  {0x21,0x41,0x45,0x4B,0x31},
  // '4'
  {0x18,0x14,0x12,0x7F,0x10},
  // '5'
  {0x27,0x45,0x45,0x45,0x39},
  // '6'
  {0x3C,0x4A,0x49,0x49,0x30},
  // '7'
  {0x01,0x71,0x09,0x05,0x03},
  // '8'
  {0x36,0x49,0x49,0x49,0x36},
  // '9'
  {0x06,0x49,0x49,0x29,0x1E},
  // 'A'
  {0x7E,0x11,0x11,0x11,0x7E},
  // 'E'
  {0x7F,0x49,0x49,0x49,0x41},
  // 'H'
  {0x7F,0x08,0x08,0x08,0x7F},
  // 'L'
  {0x7F,0x40,0x40,0x40,0x40},
  // 'O'
  {0x3E,0x41,0x41,0x41,0x3E},
  // 'P'
  {0x7F,0x09,0x09,0x09,0x06},
  // 'S'
  {0x26,0x49,0x49,0x49,0x32}
};
// Index mapping helper: returns pointer to font row for given char; supported: space, 0-9, A,E,H,L,O,P,S
const uint8_t* getFont5x7(char c) {
  if (c == ' ') return font5x7[0];
  if (c >= '0' && c <= '9') return font5x7[1 + (c - '0')];
  if (c == 'A') return font5x7[11];
  if (c == 'E') return font5x7[12];
  if (c == 'H') return font5x7[13];
  if (c == 'L') return font5x7[14];
  if (c == 'O') return font5x7[15];
  if (c == 'P') return font5x7[16];
  if (c == 'S') return font5x7[17];
  // fallback to space
  return font5x7[0];
}

// Draw a single scaled character on second display using fillRect2
void drawChar2(int x, int y, char c, int scale, uint16_t color, SPIClass *spiDev) {
  const uint8_t *bm = getFont5x7(c);
  for (int col = 0; col < 5; ++col) {
    uint8_t colBits = bm[col];
    for (int row = 0; row < 7; ++row) {
      if (colBits & (1 << row)) {
        // draw scaled pixel
        fillRect2(x + col * scale, y + row * scale, scale, scale, color, TFT_CS2, TFT_DC2, spiDev);
      } else {
        // optionally clear background (keep existing background to reduce writes)
      }
    }
  }
}

// Draw a short string (only supports characters present in the font table)
void drawText2(int x, int y, const char *s, int scale, uint16_t color, SPIClass *spiDev) {
  int pos = 0;
  while (*s) {
    drawChar2(x + pos * (6 * scale), y, *s, scale, color, spiDev);
    ++s; ++pos;
  }
}

// Draw an integer number (simple) onto second display using drawText2 for supported digits
void drawNumber2(int x, int y, int num, int scale, uint16_t color, SPIClass *spiDev) {
  char buf[12];
  itoa(num, buf, 10);
  drawText2(x, y, buf, scale, color, spiDev);
}

// Draw initial simple mirrored bars/textless on second display
void drawSecondScreen(SPIClass *spiDev) {
  int w = 240, h = 240; // match ST7789 240x240
  // Clear screen to black
  fillRect2(0, 0, w, h, 0x0000, TFT_CS2, TFT_DC2, spiDev);

  // Draw title "ESP32" at top center using available font characters (E,S,P,3,2)
  drawText2(40, 10, "ESP32", 4, tft.color565(0,200,255), spiDev);

  // Draw battery bar (left top)
  int barX = 10, barY = 70, barW = 110, barH = 15;
  fillRect2(barX - 3, barY - 3, barW + 6, barH + 6, tft.color565(0,0,255), TFT_CS2, TFT_DC2, spiDev);
  fillRect2(barX - 1, barY - 1, barW + 2, barH + 2, 0x0000, TFT_CS2, TFT_DC2, spiDev);

  // Draw current bar area (right top)
  fillRect2(130 - 3, barY - 3, 100 + 6, 15 + 6, tft.color565(255,255,0), TFT_CS2, TFT_DC2, spiDev);
  fillRect2(130 - 1, barY - 1, 100 + 2, 15 + 2, 0x0000, TFT_CS2, TFT_DC2, spiDev);

  // Draw speed gauge area (bottom)
  fillRect2(6, 186, 220 + 8, 28, tft.color565(255,0,255), TFT_CS2, TFT_DC2, spiDev);
  fillRect2(8, 188, 220 + 4, 24, 0x0000, TFT_CS2, TFT_DC2, spiDev);

  // Draw initial numeric speed below title using drawNumber2
  drawNumber2(80, 40, (int)round(currentSpeed), 6, tft.color565(255,100,0), spiDev);
}

// Update second display bars to mirror main values (called from loop)
void updateSecondDisplay(SPIClass *spiDev) {
  // Voltage bar
  int barX = 10, barY = 15, barW = 110, barH = 15;
  float v = batteryVoltage;
  int fillW = constrain(map((int)(v * 100), (int)(minVoltage*100), (int)(maxVoltage*100), 0, barW - 2), 0, barW - 2);
  uint16_t vcolor = tft.color565(0, 200, 255);
  if (v < 10.0) vcolor = tft.color565(255,0,0);
  fillRect2(barX + 1, barY + 1, fillW, barH - 2, vcolor, TFT_CS2, TFT_DC2, spiDev);

  // Current bar
  int cX = 130, cY = 15, cW = 100, cH = 15;
  int cFill = constrain(map((int)(currentAmps*100), 0, (int)(maxCurrent*100), 0, cW - 2), 0, cW - 2);
  uint16_t ccolor = tft.color565(0,200,255);
  if (currentAmps > 25.0) ccolor = tft.color565(255,0,0);
  fillRect2(cX + 1, cY + 1, cFill, cH - 2, ccolor, TFT_CS2, TFT_DC2, spiDev);

  // Speed gauge (bottom)
  int gX = 10, gY = 190, gW = 220, gH = 20;
  int sFill = constrain(map((int)round(currentSpeed), 0, (int)maxSpeed, 0, gW), 0, gW);
  // Clear gauge area then draw gradient-ish fill as simple blocks
  fillRect2(gX, gY, gW, gH, 0x0000, TFT_CS2, TFT_DC2, spiDev);
  if (sFill > 0) {
    for (int x = 0; x < sFill; x += 4) {
      uint16_t col = tft.color565((x * 255) / gW, 0, 255 - (x * 255) / gW);
      fillRect2(gX + x, gY, min(4, sFill - x), gH, col, TFT_CS2, TFT_DC2, spiDev);
    }
  }
}
// -------------------- End second display helpers --------------------

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("TFT_eSPI Speed Controller with ACS712 Current Sensor init");

  // Initialize SPI2 for the second display (separate MOSI/SCLK)
  SPI2.begin(TFT_SCLK2, -1, TFT_MOSI2, -1);
  disp2SPI = &SPI2;

  // Ensure MOSI/SCLK pins are outputs (benign) and enable backlight for second display
  pinMode(TFT_MOSI2, OUTPUT);
  pinMode(TFT_SCLK2, OUTPUT);

  // If your module has a backlight pin, drive it high. Change pin if different.
  pinMode(15, OUTPUT); // TFT_BL / shared backlight pin used in User_Setup.h
  digitalWrite(15, HIGH);

  // Warn about using UART pins for SPI
  if (!pinsLikelyValid(TFT_MOSI2, TFT_SCLK2)) {
    Serial.println("Warning: TFT_MOSI2 or TFT_SCLK2 uses UART0 pins (GPIO1/GPIO3). This may interfere with Serial and uploading.");
  }

  // prepare DC/RST pins for second display
  pinMode(TFT_DC2, OUTPUT);
  pinMode(TFT_RST2, OUTPUT);
  if (TFT_CS2 >= 0) pinMode(TFT_CS2, OUTPUT);

  // Quick hardware smoke test for second display (draw a small square + raw fills)
  // This helps determine whether SPI2 signals and BL are actually driving the module.
  if (disp2SPI) {
    bool ok = testSecondDisplayHardware(disp2SPI);
    if (!ok) {
      Serial.println("Second display hardware test failed (no confirmation). Check wiring, power and BL.");
    } else {
      Serial.println("Second display hardware test executed (visual confirmation required).");
    }
  } else {
    Serial.println("disp2SPI not set - skipping second display hardware test.");
  }

  // Initialize TFT display (main)
  tft.init();
  tft.setRotation(0);
  tft.fillScreen(TFT_BLACK);

  // Initialize second display (manual SPI)
  Serial.println("Init second display on separate SPI bus...");
  initDisplay2(TFT_CS2, TFT_DC2, TFT_RST2, disp2SPI);
  drawSecondScreen(disp2SPI);

  // Initialize Bluetooth
  if (useBluetoothSpeed) {
    SerialBT.begin(bluetoothDeviceName); // Bluetooth device name
    Serial.println("The device started, now you can pair it with bluetooth!");
    Serial.print("Device Name: ");
    Serial.println(bluetoothDeviceName);
  }

  // Initialize pins
  pinMode(currentSensorPin, INPUT);  // ACS712 current sensor input

  // Calibrate ACS712 zero point (no current flowing)
  calibrateCurrentSensor();

  // Initialize random seed for speed generation
  randomSeed(analogRead(35)); // Use unconnected analog pin for random seed (GPIO35 on ESP32)

  // Draw initial display
  drawSpeedDisplay();

  // Force initial update of voltage and current displays
  updateVoltageDisplay();
  updateCurrentDisplay();

  Serial.println("Speed Controller with ACS712 Ready");
}

void loop() {
  unsigned long currentTime = millis();

  if (currentTime - lastUpdate >= updateInterval) {
    lastUpdate = currentTime;

    if (useBluetoothSpeed) {
      // Read GPS speed from Bluetooth
      readBluetoothSpeed();
    } else {
      // Smooth speed animation instead of random jumps
      updateSmoothSpeed();
    }

    // Read current from ACS712 sensor
    readCurrentSensor();

    // Read real voltage from sensor instead of simulation
    readBatteryVoltage();

    // Update display
    updateSpeedDisplay();

    // Update second display to mirror values (bars only)
    updateSecondDisplay(disp2SPI);

    // Output to serial for debugging
    Serial.print("Current Speed: ");
    Serial.print(currentSpeed);
    Serial.print(" km/h, Battery Voltage: ");
    Serial.print(batteryVoltage);
    Serial.print(" V, Current: ");
    Serial.print(currentAmps);
    Serial.println(" A");
  }
}

void updateSmoothSpeed() {
  unsigned long currentTime = millis();

  // Change direction randomly every 3-8 seconds
  if (currentTime - lastDirectionChange > random(3000, 8000)) {
    lastDirectionChange = currentTime;

    // Pick a new random target speed between 50-300
    smoothTargetSpeed = random(50, 301);

    // Adjust speed change rate based on distance to target
    float distance = abs(smoothTargetSpeed - currentSpeed);
    speedChangeRate = random(10, 30) / 10.0; // Random rate between 1.0 and 3.0 km/h per update

    Serial.print("New target: ");
    Serial.print(smoothTargetSpeed);
    Serial.print(" km/h, Rate: ");
    Serial.println(speedChangeRate);
  }

  // Smoothly move current speed towards target
  if (currentSpeed < smoothTargetSpeed) {
    currentSpeed += speedChangeRate;
    if (currentSpeed > smoothTargetSpeed) {
      currentSpeed = smoothTargetSpeed;
    }
  } else if (currentSpeed > smoothTargetSpeed) {
    currentSpeed -= speedChangeRate;
    if (currentSpeed < smoothTargetSpeed) {
      currentSpeed = smoothTargetSpeed;
    }
  }

  // Ensure speed stays within bounds
  if (currentSpeed < 0) currentSpeed = 0;
  if (currentSpeed > maxSpeed) currentSpeed = maxSpeed;
}

void readBatteryVoltage() {
  // Read real voltage from GPIO35 (replace the simulation)
  int voltageInput = analogRead(voltagePin);

  // Convert ADC reading to voltage
  // Assuming a voltage divider circuit for 12V battery (adjust ratios as needed)
  // For a 12V battery with a voltage divider (e.g., 10k + 30k resistors):
  // Vout = Vin * (R2 / (R1 + R2)) = 12V * (10k / 40k) = 3V max
  float adcVoltage = (voltageInput * 3.3) / 4095.0;  // Convert to actual voltage

  // Calculate battery voltage based on voltage divider ratio
  // Adjust this multiplier based on your voltage divider circuit
  float voltageDividerRatio = 4.0;  // Example: if max 3V input represents 12V battery
  batteryVoltage = adcVoltage * voltageDividerRatio;

  // Apply some smoothing to reduce noise
  static float lastVoltage = 12.0;
  batteryVoltage = (batteryVoltage + lastVoltage) / 2.0;
  lastVoltage = batteryVoltage;

  // Ensure voltage stays within reasonable bounds
  if (batteryVoltage < minVoltage) batteryVoltage = minVoltage;
  if (batteryVoltage > maxVoltage) batteryVoltage = maxVoltage;

  // Debug output for voltage sensor (every 50 readings to avoid flooding)
  static int debugCounter = 0;
  if (++debugCounter >= 50) {
    debugCounter = 0;
    Serial.print("Voltage ADC: ");
    Serial.print(voltageInput);
    Serial.print(", ADC Voltage: ");
    Serial.print(adcVoltage, 3);
    Serial.print("V, Battery Voltage: ");
    Serial.print(batteryVoltage, 2);
    Serial.println("V");
  }
}

void readCurrentSensor() {
  // Read analog value from ACS712
  int sensorValue = analogRead(currentSensorPin);

  // Convert to voltage (ESP32 ADC: 0-4095 = 0-3.3V)
  float voltage = (sensorValue * 3.3) / 4095.0;

  // Convert voltage to current using ACS712 formula with calibrated zero point
  // Current = (Vout - Vzero) / Sensitivity
  currentAmps = (voltage - acs712ZeroPoint) / acs712Sensitivity;

  // Take absolute value since we're measuring magnitude
  currentAmps = abs(currentAmps);

  // Filter out very small readings (noise) - reduced threshold
  if (currentAmps < 0.05) {  // Reduced from 0.1 to 0.05
    currentAmps = 0.0;
  }

  // Apply moderate smoothing - reduced from excessive smoothing
  static float lastCurrent = 0.0;
  currentAmps = (currentAmps * 0.6) + (lastCurrent * 0.4); // Balanced smoothing
  lastCurrent = currentAmps;

  // Ensure current stays within reasonable bounds
  if (currentAmps < 0) currentAmps = 0;
  if (currentAmps > maxCurrent) currentAmps = maxCurrent;

  // Debug output every 50 readings
  static int debugCounter = 0;
  if (++debugCounter >= 50) {
    debugCounter = 0;
    Serial.print("Raw ADC: ");
    Serial.print(sensorValue);
    Serial.print(", Voltage: ");
    Serial.print(voltage, 3);
    Serial.print("V, Zero: ");
    Serial.print(acs712ZeroPoint, 3);
    Serial.print("V, Current: ");
    Serial.print(currentAmps, 3);  // Show 3 decimal places for more precision
    Serial.println("A");
  }
}

void drawSpeedDisplay() {
  tft.fillScreen(TFT_BLACK);

  // Draw voltage and current display at the top
  drawVoltageDisplay();
  drawCurrentDisplay();

  // Draw speed digits
  tft.setTextFont(7);
  tft.setTextSize(2);
  tft.setTextColor(TFT_MAGENTA);

  int currentDisplaySpeed = (int)round(currentSpeed);
  int hundreds = (currentDisplaySpeed / 100) % 10;
  int tens = (currentDisplaySpeed / 10) % 10;
  int ones = currentDisplaySpeed % 10;

  int digit1X = 20;
  int digit2X = 90;
  int digit3X = 160;
  int digitY = 70;

  tft.fillRect(digit1X - 10, digitY - 15, 70, 110, TFT_BLACK);
  tft.fillRect(digit2X - 10, digitY - 15, 70, 110, TFT_BLACK);
  tft.fillRect(digit3X - 10, digitY - 15, 70, 110, TFT_BLACK);

  if (currentDisplaySpeed >= 100) {
    tft.setCursor(digit1X, digitY);
    tft.print(hundreds);
  }
  if (currentDisplaySpeed >= 10) {
    tft.setCursor(digit2X, digitY);
    tft.print(tens);
  }
  tft.setCursor(digit3X, digitY);
  tft.print(ones);

  // Draw the speed gauge at the bottom
  drawSpeedGauge();
}

void updateSpeedDisplay() {
  // Update voltage display at the top (only if changed)
  updateVoltageDisplay();

  // Update current display
  updateCurrentDisplay();

  // Update speed display with individual digit spaces
  int currentDisplaySpeed = (int)round(currentSpeed);  // Round to nearest integer to match speed bar
  unsigned long currentTime = millis();

  // Extract individual digits
  int hundreds = (currentDisplaySpeed / 100) % 10;
  int tens = (currentDisplaySpeed / 10) % 10;
  int ones = currentDisplaySpeed % 10;

  // Check which digits have changed
  bool hundredsChanged = (hundreds != lastHundreds);
  bool tensChanged = (tens != lastTens);
  bool onesChanged = (ones != lastOnes);
  bool anyDigitChanged = hundredsChanged || tensChanged || onesChanged;

  if (anyDigitChanged) {
    // Set font for digits - cyberpunk neon magenta
    tft.setTextFont(7);
    tft.setTextSize(2);  // Increased from 1 to 2 for bigger font
    tft.setTextColor(TFT_MAGENTA);

    // Define positions for each digit space - positioned in black area between bars
    int digit1X = 20;   // First digit (hundreds) - start closer to left edge
    int digit2X = 90;   // Second digit (tens) - spaced out
    int digit3X = 160;  // Third digit (ones) - spaced out
    int digitY = 70;    // Moved up from 80 to 70 for better clearance

    // Update only the digits that have changed
    if (hundredsChanged) {
      // Clear and update hundreds digit
      tft.fillRect(digit1X - 10, digitY - 15, 70, 110, TFT_BLACK);
      if (currentDisplaySpeed >= 100) {
        tft.setCursor(digit1X, digitY);
        tft.print(hundreds);
      }
      lastHundreds = hundreds;
    }

    if (tensChanged) {
      // Clear and update tens digit
      tft.fillRect(digit2X - 10, digitY - 15, 70, 110, TFT_BLACK);
      if (currentDisplaySpeed >= 10) {
        tft.setCursor(digit2X, digitY);
        tft.print(tens);
      }
      lastTens = tens;
    }

    if (onesChanged) {
      // Clear and update ones digit
      tft.fillRect(digit3X - 10, digitY - 15, 70, 110, TFT_BLACK);
      tft.setCursor(digit3X, digitY);
      tft.print(ones);
      lastOnes = ones;
    }

    lastDisplayedSpeed = currentDisplaySpeed;
    lastSpeedUpdate = currentTime;
  }

  // Draw the horizontal speed bar at the bottom (only if fill changed)
  drawSpeedGauge();
}

void drawSpeedGauge() {
  // Horizontal speed gauge at the bottom of the screen
  int gaugeX = 10;            // Start from same position as voltage bar
  int gaugeY = 190;           // Position near bottom (moved down more to use available space)
  int gaugeWidth = 220;       // Same width as voltage bar
  int gaugeHeight = 20;       // Thinner horizontal bar (reduced from 40 to 20)

  // Only update gauge if fill width has changed significantly
  int currentFillWidth = map(currentSpeed, 0, maxSpeed, 0, gaugeWidth);
  if (abs(currentFillWidth - lastSpeedBarFill) > 2) { // Only update if change > 2 pixels
    lastSpeedBarFill = currentFillWidth;

    // Draw gauge background/border (only once)
    static bool borderDrawn = false;
    if (!borderDrawn) {
    // Draw thicker colored border for speed bar - cyberpunk style
      tft.fillRect(gaugeX - 4, gaugeY - 4, gaugeWidth + 8, gaugeHeight + 8, TFT_MAGENTA); // Outer neon magenta border
      tft.fillRect(gaugeX - 2, gaugeY - 2, gaugeWidth + 4, gaugeHeight + 4, TFT_BLACK);   // Inner black border  
      tft.drawRect(gaugeX - 1, gaugeY - 1, gaugeWidth + 2, gaugeHeight + 2, TFT_CYAN);    // Inner cyan outline
      borderDrawn = true;
    }

    // Clear previous fill
    tft.fillRect(gaugeX, gaugeY, gaugeWidth, gaugeHeight, TFT_BLACK);

    // Draw gradient fill from left to right
    if (currentFillWidth > 0) {
      for (int x = 0; x < currentFillWidth; x++) {
        // Calculate position percentage (0.0 to 1.0)
        float position = (float)x / (float)gaugeWidth;

        uint16_t barColor;
        if (position <= 0.3) {
          // Cyan to Blue gradient (0% to 30%) - cyberpunk electric blue
          int blueComponent = 255;
          int greenComponent = 255 - (int)(position * 255 / 0.3);
          barColor = tft.color565(0, greenComponent, blueComponent);
        } else if (position <= 0.6) {
          // Blue to Magenta gradient (30% to 60%) - electric purple
          int redComponent = (int)((position - 0.3) * 255 / 0.3);
          int blueComponent = 255;
          barColor = tft.color565(redComponent, 0, blueComponent);
        } else if (position <= 0.8) {
          // Magenta to Red gradient (60% to 80%) - hot pink to red
          int redComponent = 255;
          int blueComponent = 255 - (int)((position - 0.6) * 255 / 0.2);
          barColor = tft.color565(redComponent, 0, blueComponent);
        } else {
          // Red warning zone (80% to 100%) - danger red
          barColor = tft.color565(255, 0, 0);
        }

        // Draw vertical line for this x position
        tft.drawFastVLine(gaugeX + x, gaugeY, gaugeHeight, barColor);
      }
    }

    // Removed target speed indicator line (blue line at 0 speed mark)

    // Add speed scale markers below the bar (only draw once)
    static bool scaleDrawn = false;
    if (!scaleDrawn) {
      drawSpeedScale(gaugeX, gaugeY + gaugeHeight + 5, gaugeWidth);
      scaleDrawn = true;
    }
  }
}

void drawSpeedScale(int scaleX, int scaleY, int scaleWidth) {
  tft.setTextFont(1);
  tft.setTextSize(1); // Small font size for scale markers
  tft.setTextColor(TFT_CYAN); // Cyberpunk cyan for scale text

  // Draw scale markers every 50 km/h for 0-300 range
  for (int speed = 0; speed <= maxSpeed; speed += 50) {
    int markerX = scaleX + map(speed, 0, maxSpeed, 0, scaleWidth);

    // Draw marker line in neon magenta
    tft.drawFastVLine(markerX, scaleY, 5, TFT_MAGENTA);

    // Draw speed label (adjust position for text width)
    int textOffset = (speed >= 100) ? 9 : (speed >= 10) ? 6 : 3;
    tft.setCursor(markerX - textOffset, scaleY + 8);
    tft.print(speed);
  }
}

void drawVoltageDisplay() {
  // Draw static voltage labels in cyberpunk style
  tft.setTextFont(1);
  tft.setTextSize(1);
  tft.setTextColor(TFT_CYAN); // Cyberpunk cyan for labels
  tft.setCursor(10, 5);
  tft.print("BATTERY:");

  tft.setCursor(100, 5);  // Moved left to make room for current display
  tft.print("V");

  // Draw voltage scale markers below the voltage bar in neon colors - aligned with bar
  tft.setTextColor(TFT_MAGENTA); // Neon magenta for scale markers
  tft.setCursor(10, 35);   // 8V - aligned with bar start
  tft.print("8V");
  tft.setCursor(62, 35);   // 12V - positioned at middle of bar (bar width 110, so middle at ~55+10)
  tft.print("12V");
  tft.setCursor(105, 35);  // 16V - moved left from 110 to 105
  tft.print("16V");

  // Draw voltage value over the bar
  tft.setTextFont(2);
  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE);
  tft.setCursor(55, 22); // Center over voltage bar
  tft.print(batteryVoltage, 1);
}

void drawCurrentDisplay() {
  // Draw static current labels in cyberpunk style
  tft.setTextFont(1);
  tft.setTextSize(1);
  tft.setTextColor(TFT_CYAN); // Cyberpunk cyan for labels
  tft.setCursor(130, 5);
  tft.print("CURRENT:");

  tft.setCursor(220, 5);
  tft.print("A");

  // Draw current scale markers - aligned with current bar
  tft.setTextColor(TFT_MAGENTA);
  tft.setCursor(130, 35);  // 0A - aligned with bar start
  tft.print("0A");
  tft.setCursor(175, 35);  // 15A - positioned at middle of bar (bar width 100, so middle at ~50+130)
  tft.print("15A");
  tft.setCursor(215, 35);  // 30A - aligned with bar end (130 + 100 - 15 for text width)
  tft.print("30A");

  // Draw current value over the bar
  tft.setTextFont(2);
  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE);
  tft.setCursor(170, 22); // Center over current bar
  tft.print(currentAmps, 2);
}

void updateVoltageDisplay() {
  // Only update if voltage has changed significantly (reduce flickering)
  float roundedVoltage = round(batteryVoltage * 100) / 100.0; // Round to 2 decimal places for more precision
  if (abs(roundedVoltage - lastDisplayedVoltage) >= 0.01) { // Reduced threshold for better responsiveness
    lastDisplayedVoltage = roundedVoltage;

    // Clear voltage value area over the bar
    tft.fillRect(50, 18, 20, 12, TFT_BLACK);

    // Determine voltage color based on level (8V-16V range) - cyberpunk colors
    uint16_t voltageColor = TFT_CYAN;  // Default cyberpunk cyan
    if (batteryVoltage < 10.0) {
      voltageColor = TFT_RED;     // Critical low - danger red
    } else if (batteryVoltage < 11.8) {
      voltageColor = TFT_MAGENTA;  // Low battery - neon magenta warning
    } else if (batteryVoltage > 14.5) {
      voltageColor = TFT_BLUE;    // High charging voltage - electric blue
    }

    // Display voltage value over the bar
    tft.setTextFont(2);
    tft.setTextSize(1);
    tft.setTextColor(TFT_WHITE);
    tft.setCursor(55, 22);
    tft.print(batteryVoltage, 1);

    // Draw voltage bar indicator (8V-16V range) - adjusted size
    int barX = 10;
    int barY = 15;
    int barWidth = 110;  // Reduced width to make room for current bar
    int barHeight = 15;

    // Clear previous bar
    tft.fillRect(barX, barY, barWidth, barHeight + 2, TFT_BLACK);

    // Draw thicker colored border for voltage bar - cyberpunk style
    tft.fillRect(barX - 3, barY - 3, barWidth + 6, barHeight + 6, TFT_BLUE);
    tft.fillRect(barX - 1, barY - 1, barWidth + 2, barHeight + 2, TFT_BLACK);
    tft.drawRect(barX, barY, barWidth, barHeight, TFT_MAGENTA);

    // Draw voltage level fill
    int fillWidth = map(batteryVoltage * 10, minVoltage * 10, maxVoltage * 10, 0, barWidth - 2);
    if (fillWidth > 0) {
      tft.fillRect(barX + 1, barY + 1, fillWidth, barHeight - 2, voltageColor);
    }
  }
}

void updateCurrentDisplay() {
  // Only update if current has changed significantly (reduce flickering)
  float roundedCurrent = round(currentAmps * 100) / 100.0; // Round to 2 decimal places for more precision
  if (abs(roundedCurrent - lastDisplayedCurrent) >= 0.02) { // Reduced threshold for better responsiveness
    lastDisplayedCurrent = roundedCurrent;

    // Clear current value area over the bar
    tft.fillRect(165, 18, 25, 12, TFT_BLACK);

    // Determine current color based on level - cyberpunk colors (back to 30A range)
    uint16_t currentColor = TFT_CYAN;  // Default cyberpunk cyan
    if (currentAmps > 25.0) {
      currentColor = TFT_RED;     // High current - danger red (>25A)
    } else if (currentAmps > 15.0) {
      currentColor = TFT_MAGENTA;  // Medium-high current - neon magenta warning (>15A)
    } else if (currentAmps > 5.0) {
      currentColor = TFT_YELLOW;   // Medium current - yellow (>5A)
    }

    // Display current value over the bar
    tft.setTextFont(2);
    tft.setTextSize(1);
    tft.setTextColor(TFT_WHITE);
    tft.setCursor(170, 22);
    tft.print(currentAmps, 2);
  }

  // Update current bar with fixed display logic
  int barX = 130;
  int barY = 15;
  int barWidth = 100;
  int barHeight = 15;

  // Calculate current bar fill
  int currentFillWidth = map(currentAmps * 100, 0, maxCurrent * 100, 0, barWidth - 2);

  // Only update bar if fill width has changed significantly OR if this is the first draw
  if (abs(currentFillWidth - lastCurrentBarFill) > 2 || lastCurrentBarFill == -999) { // Force initial draw
    lastCurrentBarFill = currentFillWidth;

    // Always redraw the complete bar structure
    // Clear the entire bar area first
    tft.fillRect(barX - 3, barY - 3, barWidth + 6, barHeight + 6, TFT_BLACK);

    // Draw border
    tft.fillRect(barX - 3, barY - 3, barWidth + 6, barHeight + 6, TFT_YELLOW);
    tft.fillRect(barX - 1, barY - 1, barWidth + 2, barHeight + 2, TFT_BLACK);
    tft.drawRect(barX, barY, barWidth, barHeight, TFT_CYAN);

    // Draw current level fill
    if (currentFillWidth > 0) {
      // Determine bar color (back to 30A range)
      uint16_t barColor = TFT_CYAN;  // Default cyberpunk cyan
      if (currentAmps > 25.0) {
        barColor = TFT_RED;     // High current - danger red (>25A)
      } else if (currentAmps > 15.0) {
        barColor = TFT_MAGENTA;  // Medium-high current - neon magenta warning (>15A)
      } else if (currentAmps > 5.0) {
        barColor = TFT_YELLOW;   // Medium current - yellow (>5A)
      }

      tft.fillRect(barX + 1, barY + 1, currentFillWidth, barHeight - 2, barColor);
    }
  }
}

void calibrateCurrentSensor() {
  Serial.println("Calibrating ACS712 current sensor...");
  Serial.println("Make sure no current is flowing through the sensor!");

  delay(2000); // Wait 2 seconds

  float totalVoltage = 0;
  int samples = 100;

  // Take multiple readings to get accurate zero point
  for (int i = 0; i < samples; i++) {
    int sensorValue = analogRead(currentSensorPin);
    float voltage = (sensorValue * 3.3) / 4095.0;
    totalVoltage += voltage;
    delay(10);
  }

  acs712ZeroPoint = totalVoltage / samples;

  Serial.print("ACS712 calibrated zero point: ");
  Serial.print(acs712ZeroPoint);
  Serial.println("V");
}

void readBluetoothSpeed() {
  // Read data sent from the app over Bluetooth and parse key:value pairs.
  // Accepted formats:
  //   "S:123.4,V:12.6,C:2.3"
  //   "SPEED:123.4;VOLT:12.6;CUR:2.3"
  //   "123.4"  (single number interpreted as speed)
  if (!SerialBT.available()) return;

  String line = SerialBT.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  // Normalize separators: allow ; or , and remove spaces
  line.replace(';', ',');
  line.replace(" ", ""); // replace spaces with empty string

  // Try simple single-number speed fallback
  bool parsedAny = false;
  // If the line is just a number (possibly with decimal), treat as speed
  bool isNumber = true;
  for (size_t i = 0; i < line.length(); ++i) {
    char c = line.charAt(i);
    if (!( (c >= '0' && c <= '9') || c == '.' || c == '-' )) { isNumber = false; break; }
  }
  if (isNumber) {
    float newSpeed = line.toFloat();
    if (!isnan(newSpeed)) {
      // Smooth speed update
      currentSpeed = (newSpeed * 0.8) + (currentSpeed * 0.2);
      parsedAny = true;
      Serial.print("BT speed only: ");
      Serial.println(currentSpeed);
    }
  } else {
    // Split by comma and parse key:value tokens
    int start = 0;
    while (start < line.length()) {
      int comma = line.indexOf(',', start);
      String token = (comma == -1) ? line.substring(start) : line.substring(start, comma);
      start = (comma == -1) ? line.length() : comma + 1;

      if (token.length() == 0) continue;
      int colon = token.indexOf(':');
      if (colon == -1) colon = token.indexOf('='); // accept S=123
      if (colon == -1) continue;

      String key = token.substring(0, colon);
      String val = token.substring(colon + 1);
      key.toUpperCase();
      val.trim();

      if (val.length() == 0) continue;
      float v = val.toFloat();
      if (isnan(v)) continue;

      if (key.startsWith("S") || key.indexOf("SPEED") != -1) {
        // Speed value
        currentSpeed = (v * 0.8) + (currentSpeed * 0.2); // light smoothing
        parsedAny = true;
        Serial.print("BT SPEED: ");
        Serial.println(currentSpeed);
      } else if (key.startsWith("V") || key.indexOf("VOLT") != -1) {
        // Voltage
        batteryVoltage = v;
        parsedAny = true;
        Serial.print("BT VOLT: ");
        Serial.println(batteryVoltage);
      } else if (key.startsWith("C") || key.indexOf("CUR") != -1 || key.indexOf("I") != -1) {
        // Current (allow CUR or C or I)
        currentAmps = v;
        parsedAny = true;
        Serial.print("BT CURR: ");
        Serial.println(currentAmps);
      }
    }
  }

  if (!parsedAny) {
    Serial.print("BT unparsed: ");
    Serial.println(line);
  }
}

// Quick sanity check whether chosen MOSI/SCLK are UART pins (GPIO1/3) or other risky pins
bool pinsLikelyValid(int mosiPin, int sclkPin) {
  // On many ESP32 boards GPIO1=TX0 and GPIO3=RX0 - avoid if possible
  if (mosiPin == 1 || mosiPin == 3 || sclkPin == 1 || sclkPin == 3) return false;
  // Add other checks if you know pins to avoid
  return true;
}

// Very small hardware smoke-test for the second display.
// - toggles reset
// - ensures backlight is on (user must wire BL to TFT_BL pin or update)
// - draws a solid magenta rectangle in top-left using fillRect2
// Returns true if test ran (visual check required).
bool testSecondDisplayHardware(SPIClass *spiDev) {
  Serial.println("Second display hw test: RESET pulse and raw full-screen fills (R,G,B).");
  Serial.print("Pins: MOSI2=");
  Serial.print(TFT_MOSI2);
  Serial.print(" SCLK2=");
  Serial.print(TFT_SCLK2);
  Serial.print(" DC2=");
  Serial.print(TFT_DC2);
  Serial.print(" RST2=");
  Serial.println(TFT_RST2);
  Serial.println("Checklist: VCC=3.3V, GND common, BL powered (or pin driven HIGH), wiring MOSI/SCLK/ DC/ RST correct.");

  // Reset
  disp2Reset(TFT_RST2);
  delay(50);

  // Ensure DC configured
  pinMode(TFT_DC2, OUTPUT);
  digitalWrite(TFT_DC2, HIGH);

  // Try simple init sequence (already present in initDisplay2) but ensure display is awake
  initDisplay2(TFT_CS2, TFT_DC2, TFT_RST2, spiDev);
  delay(30);

  // Red
  uint16_t red = tft.color565(255, 0, 0);
  rawFillScreen2(red, TFT_CS2, TFT_DC2, spiDev);
  delay(400);

  // Green
  uint16_t green = tft.color565(0, 255, 0);
  rawFillScreen2(green, TFT_CS2, TFT_DC2, spiDev);
  delay(400);

  // Blue
  uint16_t blue = tft.color565(0, 0, 255);
  rawFillScreen2(blue, TFT_CS2, TFT_DC2, spiDev);
  delay(400);

  // Small magenta square to show DC toggling works on a small region too
  uint16_t mag = tft.color565(255, 0, 255);
  rawFillScreen2(0x0000, TFT_CS2, TFT_DC2, spiDev); // clear to black
  fillRect2(0, 0, 40, 40, mag, TFT_CS2, TFT_DC2, spiDev);

  Serial.println("Second display hw test sequence complete - visually check the panel.");
  return true;
}

// Fill the entire second display by issuing memory-write then streaming raw RGB565 pixels.
// Sends in small chunks with short delays to improve compatibility with picky modules.
void rawFillScreen2(uint16_t color, int csPin, int dcPin, SPIClass *spiDev) {
  const int w = 240, h = 240;
  uint8_t hi = (color >> 8) & 0xFF;
  uint8_t lo = color & 0xFF;

  // set full window
  setAddrWindow2(0, 0, w - 1, h - 1, csPin, dcPin, spiDev);

  SPIClass &spi = spiDev ? *spiDev : SPI;
  const int chunkPixels = 512; // smaller chunk to be safe
  uint8_t buf[chunkPixels * 2];
  for (int i = 0; i < chunkPixels; ++i) { buf[i*2] = hi; buf[i*2+1] = lo; }

  int total = w * h;
  while (total > 0) {
    int send = (total > chunkPixels) ? chunkPixels : total;
    spi.beginTransaction(spiSettings2);
    // no CS toggle if csPin < 0; if csPin >= 0 we toggle
    if (csPin >= 0) digitalWrite(csPin, LOW);
    digitalWrite(dcPin, HIGH); // data mode
    for (int i = 0; i < send * 2; ++i) spi.transfer(buf[i]);
    if (csPin >= 0) digitalWrite(csPin, HIGH);
    spi.endTransaction();
    total -= send;
    delay(6); // small pause between chunks to help slow modules
  }
}
