
#include <Arduino.h>
#include <SPI.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Adafruit_GFX.h>
#include <Adafruit_GC9A01A.h>
#include <math.h>

// =====================================================
// BMW E60 530i - ESP32 GAUGE V14
//
// FEATURES:
// - Engine coolant temperature
// - BMW MSV70 oil temperature
// - GC9A01 240x240 round LCD
// - Wi-Fi hotspot
// - iPhone CSV download
// - RAM-based data logging
// - GPIO32 next / GPIO33 previous: six display pages
// - Display rotated 180 degrees
//
// Serial Monitor: 115200 baud
//
// Commands:
//   i = Reconnect to DME
//   s = Print status
//   x = Disconnect
//   c = Clear CSV log
// =====================================================

// =====================================================
// PIN DEFINITIONS
// =====================================================

// L9637D K-line interface
#define KLINE_RX 16
#define KLINE_TX 17

// GC9A01 LCD
#define TFT_SCLK 18
#define TFT_MOSI 23
#define TFT_DC   25
#define TFT_CS   26
#define TFT_RST  27
#define BUTTON_NEXT 32  // Active LOW, switch to GND
#define BUTTON_PREV 33  // Active LOW, switch to GND

// =====================================================
// DISPLAY COLORS
// =====================================================

#define BLACK  0x0000
#define WHITE  0xFFFF
#define CYAN   0x07FF
#define GRAY   0x8410
#define GREEN  0x07E0
#define RED    0xF800
#define YELLOW 0xFFE0
#define ORANGE 0xFD20

// =====================================================
// OBJECTS
// =====================================================

HardwareSerial KLine(2);

Adafruit_GC9A01A tft(
  TFT_CS,
  TFT_DC,
  TFT_RST
);

GFXcanvas16 numberCanvas(200, 48);

WebServer server(80);

// =====================================================
// WIFI SETTINGS
// =====================================================

// Change the password before uploading.
// Minimum 8 characters.

const char* WIFI_NAME = "BMW-GAUGE";
const char* WIFI_PASSWORD = "ribbit67";

// =====================================================
// TIMING SETTINGS
// =====================================================

const unsigned long INIT_RX_TIME = 800;
const unsigned long PID_RX_TIME = 500;
const unsigned long POLL_INTERVAL = 1000;
const unsigned long DATA_TIMEOUT = 6000;

// =====================================================
// DIAGNOSTIC VARIABLES
// =====================================================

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

bool pollOilNext = false;

// =====================================================
// DISPLAY CACHE
// =====================================================

int displayedCoolant = -999;
int displayedOilTenths = -999;

bool displayedCoolantValid = false;
bool displayedOilValid = false;

// Page 0: dual temperatures; 1: coolant; 2: oil;
// 3: RPM; 4: speed; 5: engine data.
const uint8_t PAGE_COUNT = 6;
uint8_t currentPage = 0;
bool pageDirty = true;
const uint8_t buttonPins[2] = {BUTTON_NEXT, BUTTON_PREV};
bool buttonRaw[2] = {HIGH, HIGH};
bool buttonStable[2] = {HIGH, HIGH};
unsigned long buttonChangedAt[2] = {0, 0};
const unsigned long BUTTON_DEBOUNCE = 40;

struct ExtraReading {
  uint8_t pid;
  float value;
  bool valid;
  unsigned long updated;
};
// RPM, speed (km/h), control-module voltage, intake air,
// calculated load, absolute throttle position.
ExtraReading extra[] = {
  {0x0C, 0, false, 0}, {0x0D, 0, false, 0},
  {0x42, 0, false, 0}, {0x0F, 0, false, 0},
  {0x04, 0, false, 0}, {0x11, 0, false, 0}
};
uint8_t engineNext = 2;
String previousRows[4];

void handleButton() {
  unsigned long now = millis();
  for (uint8_t i = 0; i < 2; i++) {
    bool reading = digitalRead(buttonPins[i]);
    if (reading != buttonRaw[i]) {
      buttonRaw[i] = reading;
      buttonChangedAt[i] = now;
    }
    if (reading != buttonStable[i] &&
        now - buttonChangedAt[i] >= BUTTON_DEBOUNCE) {
      buttonStable[i] = reading;
      if (reading == LOW) {
        if (i == 0) {
          currentPage = (currentPage + 1) % PAGE_COUNT;
        } else {
          currentPage = (currentPage + PAGE_COUNT - 1) % PAGE_COUNT;
        }
        pageDirty = true;
        Serial.print(i == 0 ? "Next page: " : "Previous page: ");
        Serial.println(currentPage + 1);
      }
    }
  }
}

// =====================================================
// CSV LOGGING
// =====================================================

// 900 samples, approximately 30 minutes
// when logging every 2 seconds.
//
// Stored in RAM. Lost on power-off/reset.

const int MAX_LOG_SAMPLES = 900;

struct LogSample {
  uint32_t timeMs;
  int16_t coolantTenths;
  int16_t oilTenths;
};

LogSample logSamples[MAX_LOG_SAMPLES];

int logCount = 0;

// =====================================================
// HEX AND CHECKSUM HELPERS
// =====================================================

void printHex(uint8_t value) {
  if (value < 0x10) {
    Serial.print('0');
  }

  Serial.print(value, HEX);
}

void printBytes(
  const uint8_t* data,
  size_t count
) {
  for (size_t i = 0; i < count; i++) {
    printHex(data[i]);
    Serial.print(' ');
  }

  Serial.println();
}

uint8_t kwpChecksum(
  const uint8_t* data,
  size_t count
) {
  uint8_t sum = 0;

  for (size_t i = 0; i < count; i++) {
    sum += data[i];
  }

  return sum;
}

// =====================================================
// DISPLAY HELPERS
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
    value,
    0,
    0,
    &x1,
    &y1,
    &w,
    &h
  );

  int x = (240 - (int)w) / 2 - x1;

  tft.setCursor(x, y);
  tft.setTextColor(color);
  tft.print(value);
}

// =====================================================
// STATIC SCREEN BACKGROUND
// =====================================================

void drawDualBackground() {

  tft.fillScreen(BLACK);

  tft.drawCircle(120, 120, 115, CYAN);
  tft.drawCircle(120, 120, 110, GRAY);

  centerText("BMW E60", 26, 2, WHITE);
  centerText("COOLANT", 62, 2, CYAN);

  tft.drawFastHLine(
    45,
    135,
    150,
    GRAY
  );

  centerText("OIL TEMP", 143, 2, ORANGE);

  // Force both temperature regions to redraw.
  displayedCoolant = -999;
  displayedOilTenths = -999;

  displayedCoolantValid = !coolantValid;
  displayedOilValid = !oilValid;
}

// =====================================================
// DRAW ONE TEMPERATURE AREA
// =====================================================

void drawNumberStrip(
  int screenY,
  bool valid,
  float tempC,
  uint16_t color
) {
  numberCanvas.fillScreen(BLACK);

  int16_t x1, y1;
  uint16_t w, h;

  if (valid) {

    int tempF =
      (int)roundf(tempC * 1.8f + 32.0f);

    String fahrenheit =
      String(tempF) + " F";

    numberCanvas.setTextSize(3);

    numberCanvas.getTextBounds(
      fahrenheit,
      0,
      0,
      &x1,
      &y1,
      &w,
      &h
    );

    numberCanvas.setCursor(
      (200 - (int)w) / 2 - x1,
      0
    );

    numberCanvas.setTextColor(color);
    numberCanvas.print(fahrenheit);

    String celsius =
      String(tempC, 1) + " C";

    numberCanvas.setTextSize(2);

    numberCanvas.getTextBounds(
      celsius,
      0,
      0,
      &x1,
      &y1,
      &w,
      &h
    );

    numberCanvas.setCursor(
      (200 - (int)w) / 2 - x1,
      29
    );

    numberCanvas.setTextColor(GRAY);
    numberCanvas.print(celsius);

  } else {

    String message = "NO DATA";

    numberCanvas.setTextSize(2);

    numberCanvas.getTextBounds(
      message,
      0,
      0,
      &x1,
      &y1,
      &w,
      &h
    );

    numberCanvas.setCursor(
      (200 - (int)w) / 2 - x1,
      14
    );

    numberCanvas.setTextColor(YELLOW);
    numberCanvas.print(message);
  }

  // Update only this part of the LCD.
  tft.drawRGBBitmap(
    20,
    screenY,
    numberCanvas.getBuffer(),
    200,
    48
  );
}

// =====================================================
// UPDATE DISPLAY
// =====================================================

void updateDualDisplay() {

  if (
    coolantValid != displayedCoolantValid ||
    (coolantValid &&
     coolantC != displayedCoolant)
  ) {

    uint16_t color = WHITE;

    // Display-only caution indicators.
    if (coolantValid) {
      if (coolantC >= 115) {
        color = RED;
      } else if (coolantC >= 105) {
        color = YELLOW;
      }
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

  int oilTenths =
    (int)roundf(oilC * 10.0f);

  if (
    oilValid != displayedOilValid ||
    (oilValid &&
     oilTenths != displayedOilTenths)
  ) {

    uint16_t color = WHITE;

    if (oilValid) {
      if (oilC >= 130.0f) {
        color = RED;
      } else if (oilC >= 120.0f) {
        color = YELLOW;
      }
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

// Render a page only when selected; update changed rows without
// clearing the entire screen. All values are real ECU readings.
bool extraFresh(uint8_t index) {
  return connected && extra[index].valid &&
         millis() - extra[index].updated <= DATA_TIMEOUT;
}

void drawBackground() {
  if (currentPage == 0) {
    drawDualBackground();
  } else {
    tft.fillScreen(BLACK);
    tft.drawCircle(120, 120, 115, CYAN);
    tft.drawCircle(120, 120, 110, GRAY);
    const char* titles[] = {"", "COOLANT", "OIL TEMP", "ENGINE RPM", "SPEED", "ENGINE DATA"};
    centerText(titles[currentPage], 37, 2, WHITE);
    if (currentPage == 5) {
      centerText("Module voltage", 66, 1, GRAY);
      centerText("Intake air", 102, 1, GRAY);
      centerText("Engine load", 138, 1, GRAY);
      centerText("Throttle", 174, 1, GRAY);
    } else {
      centerText(currentPage == 3 ? "RPM" : currentPage == 4 ? "MPH" : "TEMPERATURE", 159, 2, GRAY);
    }
    centerText(String(currentPage + 1) + "/" + String(PAGE_COUNT), 207, 1, GRAY);
  }
  for (int i = 0; i < 4; i++) previousRows[i] = "";
  pageDirty = false;
}

void drawValueRow(uint8_t row, String value, int y, int size, uint16_t color) {
  // Include color in cache so warning transitions redraw correctly.
  String key = value + ":" + String(color);
  if (previousRows[row] == key) return;
  previousRows[row] = key;
  numberCanvas.fillScreen(BLACK);
  numberCanvas.setTextSize(size);
  numberCanvas.setTextWrap(false);
  numberCanvas.setTextColor(color);
  int16_t x1, y1;
  uint16_t w, h;
  numberCanvas.getTextBounds(value, 0, 0, &x1, &y1, &w, &h);
  numberCanvas.setCursor((200 - (int)w) / 2 - x1, 0);
  numberCanvas.print(value);
  // Fixed row height clears old larger text when a reading becomes invalid.
  int rowHeight = (currentPage == 3 || currentPage == 4) ? 40 :
                  (currentPage == 1 || currentPage == 2) && row == 0 ? 32 : 16;
  tft.drawRGBBitmap(20, y, numberCanvas.getBuffer(), 200, rowHeight);
}

void updateDisplay() {
  if (pageDirty) drawBackground();
  if (currentPage == 0) {
    updateDualDisplay();
    return;
  }
  if (currentPage == 1 || currentPage == 2) {
    bool isOil = currentPage == 2;
    bool valid = isOil ? oilValid : coolantValid;
    float temp = isOil ? oilC : (float)coolantC;
    uint16_t color = WHITE;
    if (valid && temp >= (isOil ? 130 : 115)) color = RED;
    else if (valid && temp >= (isOil ? 120 : 105)) color = YELLOW;
    String f = valid ? String((int)roundf(temp * 1.8f + 32)) + " F" : "NO DATA";
    String c = valid ? String(temp, 1) + " C" : "--";
    drawValueRow(0, f, 94, valid ? 4 : 3, valid ? color : YELLOW);
    drawValueRow(1, c, 132, 2, GRAY);
  } else if (currentPage == 3 || currentPage == 4) {
    uint8_t i = currentPage == 3 ? 0 : 1;
    bool valid = extraFresh(i);
    float value = extra[i].value * (i == 1 ? 0.621371f : 1.0f);
    drawValueRow(0, valid ? String((int)roundf(value)) : "NO DATA", 100, valid ? 5 : 3, valid ? CYAN : YELLOW);
  } else {
    const char* units[] = {" V", " C", "%", "%"};
    for (uint8_t i = 0; i < 4; i++) {
      bool valid = extraFresh(i + 2);
      String v = valid ? String(extra[i + 2].value, i == 0 ? 1 : 0) + units[i] : "NO DATA";
      drawValueRow(i, v, 78 + i * 36, 2, valid ? WHITE : YELLOW);
    }
  }
}

// =====================================================
// CSV LOGGER
// =====================================================

void logMeasurements() {

  // Log only when both measurements are valid.
  if (!coolantValid || !oilValid) {
    return;
  }

  // Avoid logging stale data.
  unsigned long now = millis();

  if (
    now - lastCoolantTime > DATA_TIMEOUT ||
    now - lastOilTime > DATA_TIMEOUT
  ) {
    return;
  }

  // Stop when RAM buffer is full.
  if (logCount >= MAX_LOG_SAMPLES) {
    return;
  }

  LogSample &sample = logSamples[logCount];

  sample.timeMs = now;

  sample.coolantTenths =
    (int16_t)roundf(coolantC * 10.0f);

  sample.oilTenths =
    (int16_t)roundf(oilC * 10.0f);

  logCount++;
}

// =====================================================
// WIFI WEB PAGE
// =====================================================

void handleHomePage() {

  String html;

  html.reserve(1800);

  html += "<!DOCTYPE html><html>";
  html += "<head>";
  html += "<meta name='viewport' ";
  html += "content='width=device-width,initial-scale=1'>";
  html += "<meta charset='utf-8'>";
  html += "<meta http-equiv='refresh' content='5'>";
  html += "<title>BMW E60 Logger</title>";

  html += "<style>";
  html += "body{background:#0d1520;color:white;";
  html += "font-family:Arial;text-align:center;";
  html += "padding:20px}";
  html += ".card{background:#1d2b3b;";
  html += "border-radius:15px;padding:20px;";
  html += "margin:15px auto;max-width:350px}";
  html += ".value{font-size:34px;font-weight:bold}";
  html += ".btn{display:inline-block;";
  html += "background:#24a8d8;color:white;";
  html += "padding:15px 25px;";
  html += "border-radius:10px;";
  html += "text-decoration:none;font-size:18px}";
  html += "</style></head><body>";

  html += "<h2>BMW E60 PERFORMANCE LOGGER</h2>";

  html += "<div class='card'>";
  html += "<h3>Coolant Temperature</h3>";

  if (coolantValid) {
    html += "<div class='value'>";
    html += String(coolantC);
    html += " &deg;C</div>";
  } else {
    html += "<div class='value'>NO DATA</div>";
  }

  html += "</div>";

  html += "<div class='card'>";
  html += "<h3>Engine Oil Temperature</h3>";

  if (oilValid) {
    html += "<div class='value'>";
    html += String(oilC, 1);
    html += " &deg;C</div>";
  } else {
    html += "<div class='value'>NO DATA</div>";
  }

  html += "</div>";

  html += "<div class='card'>";
  html += "<h3>Data Logger</h3>";

  html += "<p>Samples recorded: ";
  html += String(logCount);
  html += " / ";
  html += String(MAX_LOG_SAMPLES);
  html += "</p>";

  if (logCount >= MAX_LOG_SAMPLES) {
    html += "<p>Log full - download your CSV.</p>";
  }

  html += "<a class='btn' href='/download'>";
  html += "Download CSV</a>";
  html += "</div>";

  html += "<p>Page refreshes every 5 seconds.</p>";
  html += "</body></html>";

  server.send(
    200,
    "text/html",
    html
  );
}

// =====================================================
// CSV DOWNLOAD
// =====================================================

void handleCSVDownload() {

  server.sendHeader(
    "Content-Disposition",
    "attachment; filename=\"bmw_e60_log.csv\""
  );

  server.setContentLength(
    CONTENT_LENGTH_UNKNOWN
  );

  server.send(
    200,
    "text/csv",
    ""
  );

  server.sendContent(
    "Time_s,Coolant_C,Oil_C\r\n"
  );

  // Snapshot number of samples at download start.
  int samplesToSend = logCount;

  char row[80];

  for (int i = 0; i < samplesToSend; i++) {

    const LogSample &sample = logSamples[i];

    snprintf(
      row,
      sizeof(row),
      "%.3f,%.1f,%.1f\r\n",
      sample.timeMs / 1000.0,
      sample.coolantTenths / 10.0,
      sample.oilTenths / 10.0
    );

    server.sendContent(row);

    // Give the Wi-Fi stack processing time.
    if (i % 20 == 0) {
      yield();
    }
  }

  server.sendContent("");
}

// =====================================================
// START WIFI
// =====================================================

void startWiFiLogger() {

  WiFi.mode(WIFI_AP);

  bool started = WiFi.softAP(
    WIFI_NAME,
    WIFI_PASSWORD
  );

  if (!started) {
    Serial.println("WIFI START FAILED");
    return;
  }

  server.on(
    "/",
    HTTP_GET,
    handleHomePage
  );

  server.on(
    "/download",
    HTTP_GET,
    handleCSVDownload
  );

  server.begin();

  Serial.println();
  Serial.println("===== WIFI LOGGER READY =====");

  Serial.print("SSID: ");
  Serial.println(WIFI_NAME);

  Serial.print("PASSWORD: ");
  Serial.println(WIFI_PASSWORD);

  Serial.print("URL: http://");
  Serial.println(WiFi.softAPIP());

  Serial.println("=============================");
}

// =====================================================
// KWP RECEIVE BYTES
// =====================================================

size_t receiveBytes(
  uint8_t* buffer,
  size_t capacity,
  unsigned long timeoutMs
) {

  size_t count = 0;
  unsigned long start = millis();

  while (millis() - start < timeoutMs) {
    handleButton();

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

// =====================================================
// FIND POSITIVE KWP RESPONSE
// =====================================================

bool findResponse(
  const uint8_t* rx,
  size_t count,
  uint8_t expectedService,
  uint8_t* payload,
  size_t capacity,
  size_t &payloadLength
) {

  for (size_t i = 0; i + 5 <= count; i++) {

    uint8_t format = rx[i];

    if (
      (format & 0xC0) != 0x80 &&
      (format & 0xC0) != 0xC0
    ) {
      continue;
    }

    size_t dataLength = format & 0x3F;
    size_t headerLength = 3;

    if (dataLength == 0) {

      if (i + 4 > count) {
        continue;
      }

      dataLength = rx[i + 3];
      headerLength = 4;
    }

    if (dataLength == 0) {
      continue;
    }

    size_t frameLength =
      headerLength + dataLength + 1;

    if (i + frameLength > count) {
      continue;
    }

    // Verify checksum.
    if (
      kwpChecksum(
        rx + i,
        frameLength - 1
      ) != rx[i + frameLength - 1]
    ) {
      continue;
    }

    // Response must be addressed to tester F1.
    if (rx[i + 1] != 0xF1) {
      continue;
    }

    // Accept observed BMW DME source addresses.
    if (
      rx[i + 2] != 0x12 &&
      rx[i + 2] != 0x18
    ) {
      continue;
    }

    if (
      rx[i + headerLength] !=
      expectedService
    ) {
      continue;
    }

    if (dataLength > capacity) {
      continue;
    }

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
// KWP TRANSMIT / RECEIVE
// =====================================================

size_t exchange(
  const uint8_t* frame,
  size_t frameSize,
  uint8_t* rx,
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
// STOP K-LINE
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
  for (auto &reading : extra) reading.valid = false;

  updateDisplay();
}

// =====================================================
// KWP2000 FAST INITIALIZATION
// =====================================================

bool initializeKLine() {

  Serial.println();
  Serial.println("===== KWP INITIALIZATION =====");

  stopKLine();

  unsigned long start = millis();

  // Check for idle HIGH before initialization.
  while (millis() - start < 500) {

    if (digitalRead(KLINE_RX) == LOW) {
      Serial.println("K-LINE NOT IDLE HIGH");
      return false;
    }

    delay(1);
  }

  // Fast-init pulse.
  digitalWrite(KLINE_TX, LOW);
  delay(25);

  digitalWrite(KLINE_TX, HIGH);

  // ESP32 UART2.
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
  size_t payloadLength = 0;

  bool success = findResponse(
    rx,
    count,
    0xC1,
    payload,
    sizeof(payload),
    payloadLength
  );

  if (!success) {

    Serial.println("KWP INIT FAILED");

    stopKLine();
    return false;
  }

  connected = true;

  Serial.println("KWP CONNECTED");

  return true;
}

// =====================================================
// CONFIGURE MSV70 OIL MEASUREMENT BLOCK F0
//
// Same BMW definition as working V10 / V11.
// =====================================================

bool configureOilBlock() {

  if (!connected) {
    return false;
  }

  Serial.println();
  Serial.println("CONFIGURING BMW BLOCK F0");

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

  if (sizeof(definition) != 90) {

    Serial.println("DEFINITION LENGTH ERROR");
    return false;
  }

  uint8_t frame[91];

  memcpy(
    frame,
    definition,
    sizeof(definition)
  );

  frame[90] = kwpChecksum(
    definition,
    sizeof(definition)
  );

  uint8_t rx[256];

  size_t count = exchange(
    frame,
    sizeof(frame),
    rx,
    sizeof(rx),
    700
  );

  uint8_t payload[128];
  size_t length = 0;

  bool success = findResponse(
    rx,
    count,
    0x6C,
    payload,
    sizeof(payload),
    length
  );

  if (
    !success ||
    length < 2 ||
    payload[1] != 0xF0
  ) {

    Serial.println("OIL BLOCK FAILED");
    return false;
  }

  blockConfigured = true;

  Serial.println("OIL BLOCK CONFIGURED");

  return true;
}

// =====================================================
// READ COOLANT
//
// OBD MODE 01 PID 05
// =====================================================

bool readCoolant() {

  if (!connected) {
    return false;
  }

  const uint8_t request[] = {
    0xC2, 0x33, 0xF1,
    0x01, 0x05, 0xEC
  };

  uint8_t rx[160];

  size_t count = exchange(
    request,
    sizeof(request),
    rx,
    sizeof(rx),
    PID_RX_TIME
  );

  uint8_t payload[64];
  size_t length = 0;

  bool success = findResponse(
    rx,
    count,
    0x41,
    payload,
    sizeof(payload),
    length
  );

  if (
    !success ||
    length < 3 ||
    payload[1] != 0x05
  ) {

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
// READ ENGINE OIL TEMPERATURE
//
// BMW MSV70 - SERVICE 21 F0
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
    request,
    sizeof(request),
    rx,
    sizeof(rx),
    PID_RX_TIME
  );

  uint8_t payload[128];
  size_t length = 0;

  bool success = findResponse(
    rx,
    count,
    0x61,
    payload,
    sizeof(payload),
    length
  );

  if (
    !success ||
    length != 24 ||
    payload[1] != 0xF0
  ) {

    Serial.println("OIL READ FAILED");
    return false;
  }

  // Oil data location from working V10/V11.
  uint16_t rawOil =
    ((uint16_t)payload[11] << 8) |
    payload[12];

  float result = rawOil / 10.0f;

  if (
    result < -40.0f ||
    result > 180.0f
  ) {

    Serial.println("INVALID OIL VALUE");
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

// Read standard Mode 01 PIDs using the original KWP exchange/parser.
// No guessed values: unsupported or failed requests remain NO DATA.
void readExtra(uint8_t index) {
  if (!connected || index >= 6) return;
  uint8_t request[] = {0xC2, 0x33, 0xF1, 0x01, extra[index].pid, 0};
  request[5] = kwpChecksum(request, 5);
  uint8_t rx[160], payload[64];
  size_t length = 0;
  size_t count = exchange(request, sizeof(request), rx, sizeof(rx), PID_RX_TIME);
  bool success = findResponse(rx, count, 0x41, payload, sizeof(payload), length);
  bool twoBytes = index == 0 || index == 2;
  if (!success || length < (twoBytes ? 4u : 3u) || payload[1] != extra[index].pid) {
    extra[index].valid = false;
    return;
  }
  float a = payload[2];
  switch (index) {
    case 0: extra[index].value = (a * 256 + payload[3]) / 4.0f; break;
    case 1: extra[index].value = a; break;
    case 2: extra[index].value = (a * 256 + payload[3]) / 1000.0f; break;
    case 3: extra[index].value = a - 40; break;
    case 4: case 5: extra[index].value = a * 100.0f / 255.0f; break;
  }
  extra[index].updated = millis();
  extra[index].valid = true;
}

void pollSelectedExtra() {
  if (currentPage == 3) readExtra(0);
  else if (currentPage == 4) readExtra(1);
  else if (currentPage == 5) {
    readExtra(engineNext);
    engineNext = 2 + (engineNext - 2 + 1) % 4;
  }
}

// =====================================================
// CONNECT AND READ INITIAL VALUES
// =====================================================

void connectGauge() {

  if (!initializeKLine()) {
    return;
  }

  delay(150);

  if (!configureOilBlock()) {
    Serial.println("BMW OIL BLOCK UNAVAILABLE");
  }

  delay(150);

  // Initial readings.
  bool oilSuccess = readOil();

  delay(100);

  bool coolantSuccess = readCoolant();

  if (oilSuccess && coolantSuccess) {
    logMeasurements();
  }

  updateDisplay();

  lastPoll = millis();

  pollOilNext = false;
}

// =====================================================
// SERIAL STATUS
// =====================================================

void printStatus() {

  Serial.println();
  Serial.println("===== STATUS =====");

  Serial.print("KWP Connected: ");
  Serial.println(
    connected ? "YES" : "NO"
  );

  Serial.print("Oil Block: ");
  Serial.println(
    blockConfigured ? "READY" : "NO"
  );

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

  Serial.print("Samples: ");
  Serial.print(logCount);
  Serial.print("/");
  Serial.println(MAX_LOG_SAMPLES);

  Serial.print("Wi-Fi IP: ");
  Serial.println(WiFi.softAPIP());
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);
  delay(700);

  for (uint8_t i = 0; i < 2; i++) {
    pinMode(buttonPins[i], INPUT_PULLUP);
    buttonRaw[i] = buttonStable[i] = digitalRead(buttonPins[i]);
    buttonChangedAt[i] = millis();
  }

  // K-line pin setup.
  pinMode(KLINE_RX, INPUT);

  pinMode(KLINE_TX, OUTPUT);
  digitalWrite(KLINE_TX, HIGH);

  // SPI for GC9A01.
  SPI.begin(
    TFT_SCLK,
    -1,
    TFT_MOSI,
    TFT_CS
  );

  tft.begin(10000000);

  tft.setRotation(2);
  tft.setTextWrap(false);

  // Draw display once.
  drawBackground();
  updateDisplay();

  Serial.println();
  Serial.println("============================");
  Serial.println("BMW E60 GAUGE V14");
  Serial.println("WIFI + CSV DATA LOGGER");
  Serial.println("============================");

  Serial.println("i = Reconnect");
  Serial.println("s = Status");
  Serial.println("x = Disconnect");
  Serial.println("c = Clear log");

  // Start Wi-Fi hotspot.
  startWiFiLogger();

  delay(500);

  // Start BMW diagnostics.
  connectGauge();
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

  handleButton();
  // Handle HTTP requests from phone.
  server.handleClient();

  // Serial Monitor controls.
  if (Serial.available()) {

    char command = Serial.read();

    if (
      command == 'i' ||
      command == 'I'
    ) {
      connectGauge();
    }

    else if (
      command == 's' ||
      command == 'S'
    ) {
      printStatus();
    }

    else if (
      command == 'x' ||
      command == 'X'
    ) {
      stopKLine();
      Serial.println("DISCONNECTED");
    }

    else if (
      command == 'c' ||
      command == 'C'
    ) {
      logCount = 0;
      Serial.println("CSV LOG CLEARED");
    }
  }

  unsigned long now = millis();

  // Alternate coolant and oil requests.
  if (
    connected &&
    now - lastPoll >= POLL_INTERVAL
  ) {

    lastPoll = now;

    if (pollOilNext) {

      // Log after a successful oil update.
      if (readOil()) {
        logMeasurements();
      }

    } else {

      readCoolant();
    }

    pollOilNext = !pollOilNext;

    // Preserve alternating temperature requests; add at most one
    // extra request per poll, only on pages that need it.
    pollSelectedExtra();
    updateDisplay();
  }

  // Coolant timeout.
  if (
    coolantValid &&
    millis() - lastCoolantTime > DATA_TIMEOUT
  ) {

    coolantValid = false;
    updateDisplay();
  }

  // Oil timeout.
  if (
    oilValid &&
    millis() - lastOilTime > DATA_TIMEOUT
  ) {

    oilValid = false;
    updateDisplay();
  }

  handleButton();
  updateDisplay();
  delay(10);
}
