#include <Arduino.h>
#include <math.h>
#include <SPI.h>

void setup() {

// L9637D K-line interface
#define KLINE_RX 16
#define KLINE_TX 17

// GC9A01 LCD
#define TFT_SCLK 18
#define TFT_MOSI 23
#define TFT_DC   25
#define TFT_CS   26
#define TFT_RST  27

bool uartRunning = false;
bool connected = false;

//this is used for collecting info from the car and collecting hte incoming bytes
size_t exchange(const uint8_t frame, size_t frameSize, uint8_t rx, size_t capacity unsigned long timeoutMs);

// the pull up resistor keeps Kline pin RX high, and it should be idling high before anything happens
// LCD uses SPI so this is to connected the Kline chip to UART
HardwareSerial Kline(2);






//initialize the Kline 
bool initializeKline(){

    unsigned long start = millis();
    while (millis() - start < 500){

if(digitalRead(KLINE_RX) == LOW){

Serial.printIn("Kline is not at Idle High");

return false;

}
delay(1);
    }
//beggin the pulse
digitalWrite(KLINE_TX, LOW);
delay(25);

digitalWrite(KLINE_TX,HIGH);


// start coms  at a 10400 baud with no parity bit and 8 data bits a byte, 1 stop bit
Kline.begin(10400, SERIAL_8N1,KLINE_RX, KLINE_TX);

uartRunning = true;

delay(25);

// this code is used to initialize the Kline
const uint8_t initialCon[] = {0xC1 0x33 0xF1 0x81 0x66};

// only take this amount from the response
uint8_t rx[256];
// this should be sending data do the car to tell it we want to initalize data and then it should send us a response backl it receives that initializion and then sends something throguh find response
size_t count = exchange(initialCon, sizeof(initalCon),rx,sizeof(rx),INIT_RX_TIME);

  uint8_t replyData[128];
  size_t replyDataLength = 0;

//this only returns true if a bit also containing 0xC1 is available and if so, that means the car sent back the proper data
bool success = findResponse(rx,count,0xC1,replyData,sizeof(replyData),replyDataLength);







}



void loop() {
    Serial.println("Hello, Serial Monitor!");
    delay(1000);  // Print every 1 second
}