
#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_GC9A01A.h>

// =====================================================
// BMW E60 N52 - DUAL TEMPERATURE GAUGE V11
//
// ESP32 + L9637D + GC9A01 240x240
//
// Coolant: Standard OBD PID 05
// Oil: BMW MSV70 KWP 2C / 21 F0
//
// Coolant displayed above oil temperature.
// No full-screen refresh during normal operation.
//
// Serial Monitor: 115200
//
// i = Reconnect
// s = Status
// x = Disconnect
// =====================================================

// ---------------- PINS ----------------

#define KLINE_RX 16
#define KLINE_TX 17

#define TFT_SCLK 18
#define TFT_MOSI 23
#define TFT_DC   25
#define TFT_CS   26
#define TFT_RST  27

// ---------------- COLORS ----------------

#define BLACK  0x0000
#define WHITE  0xFFFF
#define CYAN   0x07FF
#define GRAY   0x8410
#define GREEN  0x07E0
#define RED    0xF800
#define YELLOW 0xFFE0
#define ORANGE 0xFD20

// ---------------- OBJECTS ----------------

HardwareSerial KLine(2);

Adafruit_GC9A01A tft(
  TFT_CS,
  TFT_DC,
  TFT_RST
);

// Off-screen buffer for smooth number updates.
// 200 x 48 x 2 bytes = 19,200 bytes.
GFXcanvas16 numberCanvas(200, 48);

// ---------------- TIMING ----------------

const unsigned long INIT_RX_TIME = 800;
const unsigned long PID_RX_TIME = 500;
const unsigned long POLL_INTERVAL = 1000;
const unsigned long DATA_TIMEOUT = 6000;

// ---------------- STATE ----------------

bool uartRunning = false;
bool connected = false;
bool blockConfigured = false;

bool coolantValid = false;
bool oilValid = false;

int coolantC = 0;
float oilC = 0.0f;

unsigned long lastCoolantTime = 0;
unsigned long lastOilTime = 0;
unsigned long lastPoll = 0;

// Alternate requests.
bool pollOilNext = false;

// Display caches.
int displayedCoolant = -999;
int displayedOilTenths = -999;

bool displayedCoolantValid = false;
bool displayedOilValid = false;

// =====================================================
// SERIAL HEX HELPERS
// =====================================================

void printHex(uint8_t value) {
  if (value < 0x10) Serial.print('0');
  Serial.print(value, HEX);
}

void printBytes(const uint8_t *data, size_t count) {
  for (size_t i = 0; i < count; i++) {
    printHex(data[i]);
    Serial.print(' ');
  }
  Serial.println();
}

uint8_t kwpChecksum(
  const uint8_t *data,
  size_t count
) {
  uint8_t sum = 0;

  for (size_t i = 0; i < count; i++) {
    sum += data[i];
  }

  return sum;
}

// =====================================================
// DISPLAY TEXT HELPERS
// =====================================================

void centerText(
  String value,
  int y,
  int size,
  uint16_t color
) {
  int16_t x1, y1;
  uint16_t w, h;

  tft.setTextSize(size);

  tft.getTextBounds(
    value, 0, 0,
    &x1, &y1, &w, &h
  );

  int x = (240 - (int)w) / 2 - x1;

  tft.setCursor(x, y);
  tft.setTextColor(color);
  tft.print(value);
}

// Draw the unchanging background once.
void drawBackground() {
  tft.fillScreen(BLACK);

  tft.drawCircle(120, 120, 115, CYAN);
  tft.drawCircle(120, 120, 110, GRAY);

  centerText("BMW E60", 26, 2, WHITE);

  centerText("COOLANT", 62, 2, CYAN);

  tft.drawFastHLine(
    45, 135, 150, GRAY
  );

  centerText("OIL TEMP", 143, 2, ORANGE);

  // Force both numeric regions to be drawn.
  displayedCoolant = -999;
  displayedOilTenths = -999;
  displayedCoolantValid = true;
  displayedOilValid = true;
}

// =====================================================
// DRAW TEMPERATURE STRIP WITHOUT SCREEN FLASH
// =====================================================

void drawNumberStrip(
  int screenY,
  bool valid,
  float tempC,
  uint16_t color
) {
  numberCanvas.fillScreen(BLACK);

  if (valid) {
    int tempF = (int)roundf(
      tempC * 1.8f + 32.0f
    );

    String top = String(tempF) + " F";

    int16_t x1, y1;
    uint16_t w, h;

    numberCanvas.setTextSize(3);

    numberCanvas.getTextBounds(
      top, 0, 0,
      &x1, &y1, &w, &h
    );

    numberCanvas.setCursor(
      (200 - (int)w) / 2 - x1,
      0
    );

    numberCanvas.setTextColor(color);
    numberCanvas.print(top);

    // Celsius below the main Fahrenheit reading.
    String bottom = String(tempC, 1) + " C";

    numberCanvas.setTextSize(2);

    numberCanvas.getTextBounds(
      bottom, 0, 0,
      &x1, &y1, &w, &h
    );

    numberCanvas.setCursor(
      (200 - (int)w) / 2 - x1,
      29
    );

    numberCanvas.setTextColor(GRAY);
    numberCanvas.print(bottom);

  } else {
    String value = "NO DATA";

    int16_t x1, y1;
    uint16_t w, h;

    numberCanvas.setTextSize(2);

    numberCanvas.getTextBounds(
      value, 0, 0,
      &x1, &y1, &w, &h
    );

    numberCanvas.setCursor(
      (200 - (int)w) / 2 - x1,
      14
    );

    numberCanvas.setTextColor(YELLOW);
    numberCanvas.print(value);
  }

  // Copy completed pixels in one operation.
  tft.drawRGBBitmap(
    20,
    screenY,
    numberCanvas.getBuffer(),
    200,
    48
  );
}

// =====================================================
// UPDATE ONLY CHANGED VALUES
// =====================================================

void updateDisplay() {

  if (coolantValid != displayedCoolantValid ||
      (coolantValid &&
       coolantC != displayedCoolant)) {

    uint16_t color = WHITE;

    if (coolantC >= 115) {
      color = RED;
    }
    else if (coolantC >= 105) {
      color = YELLOW;
    }

    drawNumberStrip(
      85,
      coolantValid,
      (float)coolantC,
      color
    );

    displayedCoolant = coolantC;
    displayedCoolantValid = coolantValid;
  }

  int oilTenths = (int)roundf(oilC * 10.0f);

  if (oilValid != displayedOilValid ||
      (oilValid &&
       oilTenths != displayedOilTenths)) {

    uint16_t color = WHITE;

    // Caution threshold for display only.
    if (oilC >= 130.0f) {
      color = RED;
    }
    else if (oilC >= 120.0f) {
      color = YELLOW;
    }

    drawNumberStrip(
      169,
      oilValid,
      oilC,
      color
    );

    displayedOilTenths = oilTenths;
    displayedOilValid = oilValid;
  }
}

// =====================================================
// KWP RECEIVE
// =====================================================

size_t receiveBytes(
  uint8_t *buffer,
  size_t capacity,
  unsigned long timeoutMs
) {
  size_t count = 0;
  unsigned long start = millis();

  while (millis() - start < timeoutMs) {
    while (KLine.available()) {
      uint8_t value = KLine.read();

      if (count < capacity) {
        buffer[count++] = value;
      }
    }

    delay(1);
  }

  return count;
}

// Handles short and extended KWP frames.
// Ignores TX echoes.
bool findResponse(
  const uint8_t *rx,
  size_t count,
  uint8_t expectedService,
  uint8_t *payload,
  size_t capacity,
  size_t &payloadLength
) {
  for (size_t i = 0; i + 5 <= count; i++) {

    uint8_t format = rx[i];

    if ((format & 0xC0) != 0x80 &&
        (format & 0xC0) != 0xC0) {
      continue;
    }

    size_t dataLength = format & 0x3F;
    size_t headerLength = 3;

    if (dataLength == 0) {
      if (i + 4 > count) continue;

      dataLength = rx[i + 3];
      headerLength = 4;
    }

    if (dataLength == 0) continue;

    size_t frameLength =
      headerLength + dataLength + 1;

    if (i + frameLength > count) {
      continue;
    }

    if (kwpChecksum(
          rx + i,
          frameLength - 1
        ) != rx[i + frameLength - 1]) {
      continue;
    }

    if (rx[i + 1] != 0xF1 ||
        rx[i + 2] != 0x12) {
      continue;
    }

    if (rx[i + headerLength] !=
        expectedService) {
      continue;
    }

    if (dataLength > capacity) continue;

    payloadLength = dataLength;

    memcpy(
      payload,
      rx + i + headerLength,
      dataLength
    );

    return true;
  }

  return false;
}

// =====================================================
// SEND REQUEST
// =====================================================

size_t exchange(
  const uint8_t *frame,
  size_t frameSize,
  uint8_t *rx,
  size_t capacity,
  unsigned long timeoutMs
) {
  while (KLine.available()) {
    KLine.read();
  }

  Serial.print("TX: ");
  printBytes(frame, frameSize);

  KLine.write(frame, frameSize);
  KLine.flush();

  size_t count = receiveBytes(
    rx,
    capacity,
    timeoutMs
  );

  Serial.print("RX: ");
  printBytes(rx, count);

  return count;
}

// =====================================================
// STOP COMMUNICATION
// =====================================================

void stopKLine() {
  if (uartRunning) {
    KLine.end();
    uartRunning = false;
  }

  pinMode(KLINE_TX, OUTPUT);
  digitalWrite(KLINE_TX, HIGH);

  connected = false;
  blockConfigured = false;

  coolantValid = false;
  oilValid = false;

  updateDisplay();
}

// =====================================================
// FAST INITIALIZATION
// =====================================================

bool initializeKLine() {

  Serial.println();
  Serial.println("KWP2000 INITIALIZATION");

  stopKLine();

  unsigned long start = millis();

  while (millis() - start < 500) {
    if (digitalRead(KLINE_RX) == LOW) {
      Serial.println("RX not idle HIGH.");
      return false;
    }
    delay(1);
  }

  digitalWrite(KLINE_TX, LOW);
  delay(25);
  digitalWrite(KLINE_TX, HIGH);

  KLine.begin(
    10400,
    SERIAL_8N1,
    KLINE_RX,
    KLINE_TX
  );

  uartRunning = true;

  delay(25);

  const uint8_t initFrame[] = {
    0xC1, 0x33, 0xF1, 0x81, 0x66
  };

  uint8_t rx[256];

  size_t count = exchange(
    initFrame,
    sizeof(initFrame),
    rx,
    sizeof(rx),
    INIT_RX_TIME
  );

  uint8_t payload[128];
  size_t length = 0;

  if (!findResponse(
        rx, count, 0xC1,
        payload, sizeof(payload), length
      )) {

    Serial.println("INIT FAILED");
    stopKLine();
    return false;
  }

  connected = true;

  Serial.println("KWP CONNECTED");
  return true;
}

// =====================================================
// CONFIGURE BMW MEASUREMENT BLOCK F0
//
// Same definition used in working V10.
// =====================================================

bool configureOilBlock() {

  if (!connected) return false;

  const uint8_t definition[] = {
    0x80, 0x12, 0xF1, 0x56,

    0x2C, 0xF0, 0x02,

    0x01, 0x01, 0x46, 0x09, 0x01, 0x02,
    0x02, 0x01, 0x5A, 0xB1, 0x01, 0x02,
    0x03, 0x02, 0x48, 0x07, 0x01, 0x02,
    0x05, 0x02, 0x48, 0x08, 0x01, 0x02,
    0x07, 0x01, 0x5A, 0xB7, 0x01, 0x02,
    0x08, 0x01, 0x5A, 0x21, 0x01, 0x02,
    0x09, 0x01, 0x5A, 0xB6, 0x01, 0x02,
    0x0A, 0x02, 0x44, 0x02, 0x01, 0x02,
    0x0C, 0x02, 0x5A, 0xBC, 0x01, 0x02,
    0x0E, 0x02, 0x42, 0x01, 0x01, 0x02,
    0x10, 0x02, 0x5A, 0x24, 0x01, 0x02,
    0x12, 0x01, 0x5A, 0x29, 0x01, 0x02,
    0x13, 0x02, 0x5A, 0x06, 0x01, 0x02,
    0x15, 0x02, 0x5A, 0x07, 0x01
  };

  // Keep the exact working definition length.
  if (sizeof(definition) != 90) {
    Serial.println("Definition length mismatch.");
    return false;
  }

  uint8_t frame[91];

  memcpy(frame, definition, 90);

  frame[90] = kwpChecksum(
    definition, 90
  );

  uint8_t rx[256];

  size_t count = exchange(
    frame, sizeof(frame),
    rx, sizeof(rx), 700
  );

  uint8_t payload[128];
  size_t length = 0;

  if (!findResponse(
        rx, count, 0x6C,
        payload, sizeof(payload), length
      ) ||
      length < 2 ||
      payload[1] != 0xF0) {

    Serial.println("OIL BLOCK CONFIG FAILED");
    return false;
  }

  blockConfigured = true;

  Serial.println("OIL BLOCK READY");
  return true;
}

// =====================================================
// READ COOLANT - STANDARD OBD MODE 01 PID 05
// =====================================================

bool readCoolant() {

  if (!connected) return false;

  const uint8_t request[] = {
    0xC2, 0x33, 0xF1,
    0x01, 0x05, 0xEC
  };

  uint8_t rx[160];

  size_t count = exchange(
    request, sizeof(request),
    rx, sizeof(rx), PID_RX_TIME
  );

  uint8_t payload[64];
  size_t length = 0;

  if (!findResponse(
        rx, count, 0x41,
        payload, sizeof(payload), length
      ) ||
      length < 3 ||
      payload[1] != 0x05) {

    Serial.println("COOLANT READ FAILED");
    return false;
  }

  coolantC = (int)payload[2] - 40;

  coolantValid = true;
  lastCoolantTime = millis();

  Serial.print("COOLANT: ");
  Serial.print(coolantC);
  Serial.println(" C");

  return true;
}

// =====================================================
// READ OIL - BMW MSV70 SERVICE 21 F0
// =====================================================

bool readOil() {

  if (!connected || !blockConfigured) {
    return false;
  }

  const uint8_t request[] = {
    0x82, 0x12, 0xF1,
    0x21, 0xF0, 0x96
  };

  uint8_t rx[256];

  size_t count = exchange(
    request, sizeof(request),
    rx, sizeof(rx), PID_RX_TIME
  );

  uint8_t payload[128];
  size_t length = 0;

  if (!findResponse(
        rx, count, 0x61,
        payload, sizeof(payload), length
      ) ||
      length != 24 ||
      payload[1] != 0xF0) {

    Serial.println("OIL READ FAILED");
    return false;
  }

  // Confirmed against working V10.
  uint16_t rawOil =
    ((uint16_t)payload[11] << 8) |
    payload[12];

  float result = rawOil / 10.0f;

  if (result < -40.0f || result > 180.0f) {
    Serial.println("OIL VALUE OUT OF RANGE");
    return false;
  }

  oilC = result;

  oilValid = true;
  lastOilTime = millis();

  Serial.print("OIL: ");
  Serial.print(oilC, 1);
  Serial.println(" C");

  return true;
}

// =====================================================
// CONNECT
// =====================================================

void connectGauge() {

  if (!initializeKLine()) return;

  delay(150);

  if (!configureOilBlock()) {
    Serial.println("Oil block unavailable.");
    // Coolant can still be tested independently.
  }

  delay(150);

  // Initial readings.
  readOil();
  delay(100);
  readCoolant();

  updateDisplay();

  lastPoll = millis();
  pollOilNext = false;
}

// =====================================================
// STATUS
// =====================================================

void printStatus() {

  Serial.println();
  Serial.println("===== STATUS =====");

  Serial.print("Connected: ");
  Serial.println(connected ? "YES" : "NO");

  Serial.print("Oil block: ");
  Serial.println(blockConfigured ? "READY" : "NO");

  Serial.print("Coolant: ");
  if (coolantValid) {
    Serial.print(coolantC);
    Serial.println(" C");
  } else {
    Serial.println("NO DATA");
  }

  Serial.print("Oil: ");
  if (oilValid) {
    Serial.print(oilC, 1);
    Serial.println(" C");
  } else {
    Serial.println("NO DATA");
  }
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);
  delay(700);

  pinMode(KLINE_RX, INPUT);
  pinMode(KLINE_TX, OUTPUT);

  digitalWrite(KLINE_TX, HIGH);

  SPI.begin(
    TFT_SCLK,
    -1,
    TFT_MOSI,
    TFT_CS
  );

  tft.begin(10000000);
  tft.setRotation(0);
  tft.setTextWrap(false);

  drawBackground();
  updateDisplay();

  Serial.println();
  Serial.println("==============================");
  Serial.println("BMW E60 DUAL TEMP GAUGE V11");
  Serial.println("==============================");

  Serial.println("i = Reconnect");
  Serial.println("s = Status");
  Serial.println("x = Disconnect");

  delay(1000);

  connectGauge();
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

  if (Serial.available()) {
    char command = Serial.read();

    if (command == 'i' || command == 'I') {
      connectGauge();
    }
    else if (command == 's' || command == 'S') {
      printStatus();
    }
    else if (command == 'x' || command == 'X') {
      stopKLine();
      Serial.println("Disconnected.");
    }
  }

  unsigned long now = millis();

  if (connected &&
      now - lastPoll >= POLL_INTERVAL) {

    lastPoll = now;

    if (pollOilNext) {
      readOil();
    } else {
      readCoolant();
    }

    pollOilNext = !pollOilNext;

    updateDisplay();
  }

  // Reject old readings after 6 seconds.
  if (coolantValid &&
      millis() - lastCoolantTime > DATA_TIMEOUT) {

    coolantValid = false;
    updateDisplay();
  }

  if (oilValid &&
      millis() - lastOilTime > DATA_TIMEOUT) {

    oilValid = false;
    updateDisplay();
  }

  delay(10);
}
