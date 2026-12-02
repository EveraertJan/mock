/*
  ESP32-CAM network node: raw video to TouchDesigner + flash LED + status LEDs, over OSC
  ====================================================================================
  Board: AI-Thinker ESP32-CAM ("ESP32-S" module), "esp32" core 3.x by Espressif.
  No extra libraries needed (the camera driver comes with the core).
  Works with the GC2145 camera this board came with, and with an OV2640.

  ARDUINO IDE SETTINGS
    Board: "ESP32 Wrover Module",  PSRAM: Enabled,  Upload Speed: 115200 (when using an Uno)
    Partition Scheme: default ("Default 4MB with spiffs") is fine and allows WiFi updates.

  WHAT THIS DOES
    1. Connects to the WiFi network below (and reconnects if it drops).
    2. Sends  /NAME/wake  once when it comes online, followed by
              /NAME/camera "ok" or "failed",  /NAME/camera/sensor <chip>,
              /NAME/light/state 0..255,       /NAME/video/state 0|1
    3. Sends  /NAME/ping  every minute.
    4. VIDEO: raw pictures (no JPEG, so no compression delay) in UDP packets
       to the computer that asked for it. Read them in TouchDesigner with
       td_eye_receiver.py in a Script TOP.

         /NAME/video 1               start sending video to the computer that sent this message,
                                     on port 9100 (a 2nd number picks another port: /NAME/video 1 9200)
         /NAME/video 0               stop
         /NAME/video/gray 1          send grayscale: half the data, about twice the frame rate
         While sending, the node reports /NAME/video/fps <frames per second> every 2 seconds.

       Packet layout (all numbers little-endian), max 1412 bytes:
         uint16 frame number, uint16 chunk index, uint16 chunk count,
         uint16 width, uint16 height, uint8 format (0 = RGB565 big-endian, 1 = gray 8-bit),
         uint8 0, then up to 1400 bytes of pixels (chunk index * 1400 = byte offset).

    5. Other commands, on port 8000, starting with /NAME/ or /all/ :

         /NAME/camera/framesize qvga qqvga (160x120, fastest)  qvga (320x240)  cif (400x296)  vga (640x480)
         /NAME/camera/brightness 0   -2..2
         /NAME/camera/contrast 0     -2..2
         /NAME/camera/saturation 0   -2..2
         /NAME/camera/flip 1         upside down 0|1
         /NAME/camera/mirror 1       left-right 0|1
           (every camera/... command without a value reports /NAME/camera/<setting>/state)

         /NAME/light 255             flash LED brightness 0..255 ("on" / "off" / "toggle" also work)
         /NAME/light                 ask for the level, answer: /NAME/light/state <0..255>
         /NAME/flash 200             flash LED on for 200 ms, then off   (optional 2nd number: level)
         /NAME/identify 10           blink the status LEDs white for 10 seconds (find the box)
         /NAME/ping                  answer: /NAME/pong
         /NAME/reboot                restart the board
         /all/who                    every node answers /NAME/iam with its IP address

    6. Accepts new firmware over WiFi (in the Arduino IDE: pick the network port).

  ROUGH SPEEDS (depend a lot on the WiFi signal)
    qqvga colour ~15-25 fps    qvga gray ~8-15 fps    qvga colour ~4-8 fps    vga: slideshow

  STATUS LED COLOURS (strip pixel)
    blue blinking      : connecting          dim green  : online
    red blinking slow  : WiFi lost           dim yellow : sending video
    red blinking fast  : camera failed       green flash: ping sent
    cyan flash         : message received    purple     : firmware update running
  The small red LED on the back (GPIO33) is on whenever the pixel is lit.

  WIRING
    Status LED (one pixel of an APA102 / SK9822 strip):
      ESP32-CAM IO13 -> strip DI,  IO14 -> strip CI,  strip 5V -> 5V,  strip GND -> GND
      (IO13 / IO14 are also SD-card pins: don't use the SD card with this sketch)
    Onboard: flash LED = GPIO4, small red LED = GPIO33 (no wiring needed).
    Use a solid 5V supply (>= 1 A): video + WiFi + flash LED draw a lot.

  TO MAKE A NEW NODE: change NAME below and flash it once over USB/serial.
*/

#include <WiFi.h>
#include <WiFiUdp.h>
#include <ArduinoOTA.h>
#include "esp_camera.h"


// =====================================================================
//  SETTINGS
// =====================================================================

const char* NAME          = "eye";               // unique per node: a-z, 0-9 and -
const char* WIFI_SSID     = "MOCK";
const char* WIFI_PASS     = "BlockedAndLoaded";
const char* OTA_PASSWORD  = "change-me";         // asked when updating over WiFi

// Where the node sends its OSC messages to (video always goes to whoever asked for it).
const bool  SEND_TO_BROADCAST = true;
IPAddress   COMPUTER_IP(192, 168, 8, 100);
const int   SEND_PORT   = 9000;                  // the computer listens for OSC on this port
const int   LISTEN_PORT = 8000;                  // this node listens on this port
const int   VIDEO_PORT  = 9100;                  // default port for the video packets

// Pins
const int  PIN_STRIP_DATA  = 13;                 // strip DI
const int  PIN_STRIP_CLOCK = 14;                 // strip CI
const int  PIN_FLASH_LED   = 4;                  // the big white LED on the front
const int  PIN_ONBOARD_LED = 33;                 // the small red LED on the back (on = LOW)

const int  STRIP_BRIGHTNESS = 31;                // APA102 / SK9822: 0 (off) to 31 (full)
const int  LIGHT_ON_LEVEL   = 255;               // what "on" means for the flash LED (0..255)

// Camera start settings (can be changed later over OSC)
const framesize_t START_FRAMESIZE = FRAMESIZE_QVGA;  // 320 x 240
const bool        START_FLIP      = false;
const bool        START_MIRROR    = false;


// =====================================================================
//  VARIABLES (the node's memory; you normally don't change these)
// =====================================================================

// network
WiFiUDP       udp;                               // OSC in and out
bool          online = false;                    // true while WiFi is connected
bool          hasBeenOnline = false;             // true once WiFi connected at least once
bool          otaStarted = false;                // true once WiFi updates are switched on
unsigned long lastWifiTry = 0;                   // when we last tried to (re)connect
unsigned long lastPing = 0;                      // when we last sent /ping
IPAddress     senderIP;                          // who sent the last OSC message

// camera + video
bool          cameraOk = false;                  // false if the camera did not start
const char*   sensorName = "unknown";            // which camera chip was found
WiFiUDP       videoUdp;                          // video packets out
bool          videoOn = false;
bool          videoGray = false;
IPAddress     videoIP;                           // where the video goes
int           videoPort = VIDEO_PORT;
uint16_t      frameNumber = 0;
int           framesSent = 0;                    // since the last fps report
unsigned long lastFpsReport = 0;
const int     CHUNK_SIZE = 1400;                 // pixels per packet (fits in one WiFi frame)
uint8_t       videoPacket[12 + CHUNK_SIZE];

// status LED
int           flashRed = 0, flashGreen = 0, flashBlue = 0;
unsigned long flashUntil = 0;                    // short colour flash until this time
unsigned long identifyUntil = 0;                 // white blinking until this time
int           lastRed = -1, lastGreen = -1, lastBlue = -1;  // colour last sent to the strip
unsigned long lastSent = 0;                      // when it was last sent

// flash LED
const int     LIGHT_PWM_CHANNEL = 4;             // the camera itself uses channel 0
int           lightLevel = 0;                    // 0..255
unsigned long lightOffAt = 0;                    // 0 = no timer running

// OSC message being sent
uint8_t       packet[160];
int           packetLength = 0;

// OSC message just received (filled in by readMessage)
uint8_t       buffer[256];                       // the raw bytes
char          messageName[32];                   // "light" for /eye/light or /all/light
float         number[3];                         // the numbers in the message
int           numberCount = 0;                   // how many numbers there were
char          textArgument[16];                  // the text in the message, if any


// =====================================================================
//  SETUP AND LOOP
// =====================================================================

void setup() {
  Serial.begin(115200);

  pinMode(PIN_STRIP_DATA, OUTPUT);
  pinMode(PIN_STRIP_CLOCK, OUTPUT);
  digitalWrite(PIN_STRIP_CLOCK, LOW);
  pinMode(PIN_ONBOARD_LED, OUTPUT);
  showColor(0, 0, 80);                           // blue: starting

  ledcAttachChannel(PIN_FLASH_LED, 5000, 8, LIGHT_PWM_CHANNEL);
  setLight(0);                                   // flash LED always starts off

  cameraOk = startCamera(START_FRAMESIZE);
  Serial.println(cameraOk ? "camera ok" : "CAMERA FAILED (ribbon cable? power? PSRAM enabled?)");
  if (cameraOk) {
    sensor_t* s = esp_camera_sensor_get();
    if (s->set_vflip)   s->set_vflip(s, START_FLIP);
    if (s->set_hmirror) s->set_hmirror(s, START_MIRROR);
  }

  connectWifi();
}

void loop() {
  bool connected = (WiFi.status() == WL_CONNECTED);

  // --- WiFi just came back / connected for the first time ---
  if (connected && !online) {
    online = true;
    hasBeenOnline = true;
    Serial.print(NAME);
    Serial.print(" online, IP ");
    Serial.println(WiFi.localIP());
    udp.stop();
    udp.begin(LISTEN_PORT);
    sendText("wake", WiFi.localIP().toString().c_str());
    sendText("camera", cameraOk ? "ok" : "failed");
    sendText("camera/sensor", sensorName);
    sendNumber("light/state", lightLevel);
    sendNumber("video/state", videoOn ? 1 : 0);
    startOta();
    lastPing = millis();
  }

  // --- WiFi just went away ---
  if (!connected && online) {
    online = false;
    Serial.println("WiFi lost");
  }

  // --- not connected: try again every 10 seconds ---
  if (!connected && millis() - lastWifiTry > 10000) {
    WiFi.disconnect();
    connectWifi();
  }

  if (connected) {
    ArduinoOTA.handle();

    // --- incoming messages? (read them all before the next video frame) ---
    while (udp.parsePacket() > 0) {
      senderIP = udp.remoteIP();
      int length = udp.read(buffer, sizeof(buffer) - 1);
      if (length > 0) {
        buffer[length] = 0;
        if (readMessage(buffer, length)) handleMessage();
      }
    }

    // --- video ---
    if (videoOn && cameraOk) sendVideoFrame();

    if (videoOn && millis() - lastFpsReport >= 2000) {
      sendNumber("video/fps", framesSent * 1000 / (millis() - lastFpsReport));
      framesSent = 0;
      lastFpsReport = millis();
    }

    // --- ping every minute ---
    if (millis() - lastPing >= 60000) {
      lastPing = millis();
      sendNumber("ping", millis() / 1000);
      flashColor(0, 255, 0, 60);                 // green flash
    }
  }

  // --- end of a /flash ---
  if (lightOffAt != 0 && (long)(millis() - lightOffAt) >= 0) {
    setLight(0);
    lightOffAt = 0;
    sendNumber("light/state", 0);
  }

  updateStatusLed();
}


// =====================================================================
//  STATUS LEDS (strip pixel + small red onboard LED)
// =====================================================================

// Send one byte to the strip, one bit at a time (data line + clock line).
void sendByteToStrip(uint8_t value) {
  for (int bit = 7; bit >= 0; bit--) {
    digitalWrite(PIN_STRIP_DATA, (value >> bit) & 1);
    digitalWrite(PIN_STRIP_CLOCK, HIGH);
    delayMicroseconds(1);
    digitalWrite(PIN_STRIP_CLOCK, LOW);
    delayMicroseconds(1);
  }
}

// Show a colour on the pixel (0-255 per colour). The onboard red LED is on
// whenever the pixel shows any colour, off when the pixel is dark.
// Only talks to the strip when the colour changes, plus once every half second.
void showColor(uint8_t red, uint8_t green, uint8_t blue) {
  bool same = (red == lastRed && green == lastGreen && blue == lastBlue);
  if (same && millis() - lastSent < 500) return;
  lastRed = red;  lastGreen = green;  lastBlue = blue;
  lastSent = millis();

  bool lit = (red | green | blue) != 0;
  digitalWrite(PIN_ONBOARD_LED, lit ? LOW : HIGH);              // this LED is on when LOW

  for (int i = 0; i < 4; i++) sendByteToStrip(0x00);            // start of message
  sendByteToStrip(0xE0 | STRIP_BRIGHTNESS);                     // brightness
  sendByteToStrip(blue);                                        // this chip wants blue first
  sendByteToStrip(green);
  sendByteToStrip(red);
  for (int i = 0; i < 4; i++) sendByteToStrip(0xFF);            // end of message
}

// Short colour flash that overrides the status colour
void flashColor(int red, int green, int blue, int milliseconds) {
  flashRed = red;  flashGreen = green;  flashBlue = blue;
  flashUntil = millis() + milliseconds;
}

// Decide what colour the LED shows right now. Called on every loop.
void updateStatusLed() {
  unsigned long now = millis();
  bool blinkSlow = (now / 1000) % 2;
  bool blinkFast = (now / 250) % 2;

  if ((long)(identifyUntil - now) > 0) {         // /identify: white blinking
    if ((now / 150) % 2) showColor(255, 255, 255); else showColor(0, 0, 0);
  } else if ((long)(flashUntil - now) > 0) {     // short flash (ping, message)
    showColor(flashRed, flashGreen, flashBlue);
  } else if (online && !cameraOk) {              // camera broken: fast red blinking
    if (blinkFast) showColor(80, 0, 0); else showColor(0, 0, 0);
  } else if (online && videoOn) {                // sending video: dim yellow
    showColor(10, 8, 0);
  } else if (online) {                           // normal: dim green
    showColor(0, 10, 0);
  } else if (hasBeenOnline) {                    // lost the network: slow red blinking
    if (blinkSlow) showColor(80, 0, 0); else showColor(0, 0, 0);
  } else {                                       // still connecting: blue blinking
    if (blinkFast) showColor(0, 0, 80); else showColor(0, 0, 0);
  }
}


// =====================================================================
//  FLASH LED
// =====================================================================

void setLight(int level) {
  lightLevel = constrain(level, 0, 255);
  ledcWrite(PIN_FLASH_LED, lightLevel);
}


// =====================================================================
//  CAMERA
// =====================================================================

framesize_t currentFrameSize = START_FRAMESIZE;

// Raw pictures have a fixed size: the camera is started at exactly that size.
// Changing the size later means stopping and restarting the camera (see changeFrameSize).
bool startCamera(framesize_t size) {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  // AI-Thinker ESP32-CAM pins
  config.pin_d0 = 5;   config.pin_d1 = 18;  config.pin_d2 = 19;  config.pin_d3 = 21;
  config.pin_d4 = 36;  config.pin_d5 = 39;  config.pin_d6 = 34;  config.pin_d7 = 35;
  config.pin_xclk = 0;
  config.pin_pclk = 22;
  config.pin_vsync = 25;
  config.pin_href = 23;
  config.pin_sccb_sda = 26;
  config.pin_sccb_scl = 27;
  config.pin_pwdn = 32;
  config.pin_reset = -1;
  config.xclk_freq_hz = 10000000;                // raw pictures are big: 10 MHz gives fewer broken frames
  config.pixel_format = PIXFORMAT_RGB565;        // raw colour, 2 bytes per pixel, no JPEG
  config.frame_size   = size;
  config.jpeg_quality = 12;                      // not used, but the driver wants a value
  if (psramFound()) {
    config.fb_count    = 2;                      // camera fills one picture while we send the other
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.grab_mode   = CAMERA_GRAB_LATEST;     // always the newest picture, less delay
  } else {
    config.frame_size  = FRAMESIZE_QQVGA;        // no PSRAM: only tiny pictures fit
    config.fb_count    = 1;
    config.fb_location = CAMERA_FB_IN_DRAM;
    config.grab_mode   = CAMERA_GRAB_WHEN_EMPTY;
  }

  if (esp_camera_init(&config) != ESP_OK) return false;
  currentFrameSize = config.frame_size;

  sensor_t* s = esp_camera_sensor_get();
  camera_sensor_info_t* info = esp_camera_sensor_get_info(&s->id);
  if (info) sensorName = info->name;
  Serial.printf("camera sensor: %s (PID 0x%04x), %s\n", sensorName, s->id.PID,
                frameSizeName(currentFrameSize));
  return true;
}

// Restart the camera at another size, keeping flip, mirror, brightness etc.
void changeFrameSize(framesize_t size) {
  sensor_t* s = esp_camera_sensor_get();
  camera_status_t saved = s->status;             // remember the current settings

  esp_camera_deinit();
  cameraOk = startCamera(size);
  if (!cameraOk) {
    cameraOk = startCamera(currentFrameSize);    // didn't work: go back to the old size
    if (!cameraOk) return;
  }

  s = esp_camera_sensor_get();
  if (s->set_vflip)      s->set_vflip(s, saved.vflip);
  if (s->set_hmirror)    s->set_hmirror(s, saved.hmirror);
  if (s->set_brightness) s->set_brightness(s, saved.brightness);
  if (s->set_contrast)   s->set_contrast(s, saved.contrast);
  if (s->set_saturation) s->set_saturation(s, saved.saturation);
}

// Names for the picture sizes, used by /camera/framesize
struct FrameSizeName { const char* name; framesize_t size; };
const FrameSizeName FRAME_SIZES[] = {
  {"qqvga", FRAMESIZE_QQVGA},   // 160 x 120
  {"qvga",  FRAMESIZE_QVGA},    // 320 x 240
  {"cif",   FRAMESIZE_CIF},     // 400 x 296
  {"vga",   FRAMESIZE_VGA},     // 640 x 480
};

const char* frameSizeName(framesize_t size) {
  for (const FrameSizeName& f : FRAME_SIZES) if (f.size == size) return f.name;
  return "other";
}

// Shared code for the number settings (brightness, flip, ...):
// with a number: change it. Always: answer with the current value.
void cameraSetting(const char* what, int (*setter)(sensor_t*, int),
                   int current, int lowest, int highest) {
  if (setter == NULL) {                          // this camera chip doesn't have this setting
    sendText("camera", "not supported");
    return;
  }
  if (numberCount > 0) {
    current = constrain((int)roundf(number[0]), lowest, highest);
    setter(esp_camera_sensor_get(), current);
  }
  char reply[40];
  snprintf(reply, sizeof(reply), "%s/state", what);
  sendNumber(reply, current);
}


// =====================================================================
//  VIDEO (raw pictures in UDP packets)
// =====================================================================

void putUint16(uint8_t* where, uint16_t value) {  // little-endian
  where[0] = value & 0xFF;
  where[1] = value >> 8;
}

void sendVideoFrame() {
  camera_fb_t* frame = esp_camera_fb_get();
  if (!frame) return;                            // no picture this time, try again next loop

  int width = frame->width, height = frame->height;
  size_t length = frame->len;

  if (videoGray) {
    // RGB565 (2 bytes per pixel, high byte first) -> 1 byte gray, in the same buffer
    uint8_t* pixels = frame->buf;
    int count = width * height;
    for (int i = 0; i < count; i++) {
      uint16_t p = (pixels[2 * i] << 8) | pixels[2 * i + 1];
      uint16_t red = (p >> 8) & 0xF8, green = (p >> 3) & 0xFC, blue = (p << 3) & 0xF8;
      pixels[i] = (red * 77 + green * 150 + blue * 29) >> 8;
    }
    length = count;
  }

  int chunks = (length + CHUNK_SIZE - 1) / CHUNK_SIZE;
  putUint16(videoPacket + 0, frameNumber);
  putUint16(videoPacket + 4, chunks);
  putUint16(videoPacket + 6, width);
  putUint16(videoPacket + 8, height);
  videoPacket[10] = videoGray ? 1 : 0;
  videoPacket[11] = 0;

  for (int chunk = 0; chunk < chunks; chunk++) {
    int start = chunk * CHUNK_SIZE;
    int size = min(CHUNK_SIZE, (int)length - start);
    putUint16(videoPacket + 2, chunk);
    memcpy(videoPacket + 12, frame->buf + start, size);

    // if the WiFi send queue is full, wait a moment and try once more
    for (int attempt = 0; attempt < 2; attempt++) {
      videoUdp.beginPacket(videoIP, videoPort);
      videoUdp.write(videoPacket, 12 + size);
      if (videoUdp.endPacket()) break;
      delay(2);
    }
  }

  esp_camera_fb_return(frame);
  frameNumber++;
  framesSent++;
}

void startVideo(IPAddress where, int port) {
  videoIP = where;
  videoPort = port;
  videoOn = true;
  framesSent = 0;
  lastFpsReport = millis();
  char target[32];
  snprintf(target, sizeof(target), "%s:%d", where.toString().c_str(), port);
  Serial.print("video to ");
  Serial.println(target);
  sendText("video/target", target);
}


// =====================================================================
//  SENDING OSC MESSAGES
// =====================================================================
// An OSC message is a list of items: the address ("/eye/ping"), the type of
// the argument (",i" = integer, ",s" = text) and the argument itself. Every item
// is padded with zeros to a multiple of 4 bytes. We build it in "packet".

void addText(const char* text) {
  int length = strlen(text);
  if (packetLength + length + 4 >= (int)sizeof(packet)) return;   // too long, skip
  for (int i = 0; i <= length; i++) packet[packetLength++] = text[i];
  while (packetLength % 4 != 0) packet[packetLength++] = 0;
}

void addInteger(int32_t value) {
  packet[packetLength++] = value >> 24;
  packet[packetLength++] = value >> 16;
  packet[packetLength++] = value >> 8;
  packet[packetLength++] = value;
}

IPAddress whereToSend() {
  if (!SEND_TO_BROADCAST) return COMPUTER_IP;
  return WiFi.broadcastIP();                     // our network's broadcast address
}

void sendPacket() {
  if (WiFi.status() != WL_CONNECTED) return;
  udp.beginPacket(whereToSend(), SEND_PORT);
  udp.write(packet, packetLength);
  udp.endPacket();
}

// sendNumber("ping", 12)  sends  /eye/ping 12
void sendNumber(const char* what, int32_t value) {
  char address[64];
  snprintf(address, sizeof(address), "/%s/%s", NAME, what);
  packetLength = 0;
  addText(address);
  addText(",i");
  addInteger(value);
  sendPacket();
}

// sendText("wake", "192.168.8.237")  sends  /eye/wake 192.168.8.237
void sendText(const char* what, const char* text) {
  char address[64];
  snprintf(address, sizeof(address), "/%s/%s", NAME, what);
  packetLength = 0;
  addText(address);
  addText(",s");
  addText(text);
  sendPacket();
}


// =====================================================================
//  RECEIVING OSC MESSAGES
// =====================================================================
// readMessage() takes the raw bytes and fills in messageName, number[],
// numberCount and textArgument (listed under VARIABLES at the top).

int roundUpTo4(int n) {
  return (n + 3) & ~3;
}

bool readMessage(uint8_t* data, int length) {
  // 1. Is it for us? The address must start with /eye/ or /all/
  const char* address = (const char*)data;
  char ourPrefix[40];
  snprintf(ourPrefix, sizeof(ourPrefix), "/%s/", NAME);

  const char* rest;
  if (strncmp(address, ourPrefix, strlen(ourPrefix)) == 0) {
    rest = address + strlen(ourPrefix);
  } else if (strncmp(address, "/all/", 5) == 0) {
    rest = address + 5;
  } else {
    return false;
  }
  strncpy(messageName, rest, sizeof(messageName) - 1);
  messageName[sizeof(messageName) - 1] = 0;

  // 2. Find the type tags (",ifs" etc.) that follow the address
  numberCount = 0;
  textArgument[0] = 0;
  int position = roundUpTo4(strlen(address) + 1);
  if (position >= length || data[position] != ',') return true;      // no arguments
  const char* types = (const char*)data + position + 1;
  position += roundUpTo4(strlen((const char*)data + position) + 1);

  // 3. Read the arguments one by one
  for (const char* type = types; *type; type++) {
    if (*type == 'i' || *type == 'f') {
      if (position + 4 > length) break;
      uint32_t raw = ((uint32_t)data[position] << 24) | ((uint32_t)data[position + 1] << 16) |
                     ((uint32_t)data[position + 2] << 8) | (uint32_t)data[position + 3];
      position += 4;
      float value;
      if (*type == 'i') value = (int32_t)raw; else memcpy(&value, &raw, 4);
      if (numberCount < 3) number[numberCount++] = value;
    } else if (*type == 's') {
      if (position >= length) break;
      const char* text = (const char*)data + position;
      strncpy(textArgument, text, sizeof(textArgument) - 1);
      textArgument[sizeof(textArgument) - 1] = 0;
      position += roundUpTo4(strlen(text) + 1);
    } else if (*type == 'T' || *type == 'F') {                       // true / false
      if (numberCount < 3) number[numberCount++] = (*type == 'T') ? 1 : 0;
    } else {
      break;                                                         // unknown type: stop
    }
  }
  return true;
}

bool isMessage(const char* name) {
  return strcmp(messageName, name) == 0;
}

// What to do with each message. Add new commands here.
void handleMessage() {
  flashColor(0, 60, 60, 80);                     // cyan flash: message received

  // camera and video commands need a working camera
  if ((strncmp(messageName, "camera/", 7) == 0 || strncmp(messageName, "video", 5) == 0)
      && !cameraOk) {
    sendText("camera", "failed");
    return;
  }
  sensor_t* s = cameraOk ? esp_camera_sensor_get() : NULL;

  if (isMessage("video")) {
    if (numberCount > 0 && number[0] >= 0.5) {
      int port = (numberCount > 1) ? (int)number[1] : VIDEO_PORT;
      startVideo(senderIP, port);
    } else if (numberCount > 0) {
      videoOn = false;
    }
    sendNumber("video/state", videoOn ? 1 : 0);

  } else if (isMessage("video/gray")) {
    if (numberCount > 0) videoGray = number[0] >= 0.5;
    sendNumber("video/gray/state", videoGray ? 1 : 0);

  } else if (isMessage("camera/framesize")) {
    for (const FrameSizeName& f : FRAME_SIZES) {
      if (strcmp(textArgument, f.name) == 0 && f.size != currentFrameSize) {
        changeFrameSize(f.size);                 // takes a moment: the camera restarts
      }
    }
    sendText("camera/framesize/state", frameSizeName(currentFrameSize));

  } else if (isMessage("camera/brightness")) {
    cameraSetting("camera/brightness", s->set_brightness, s->status.brightness, -2, 2);
  } else if (isMessage("camera/contrast")) {
    cameraSetting("camera/contrast", s->set_contrast, s->status.contrast, -2, 2);
  } else if (isMessage("camera/saturation")) {
    cameraSetting("camera/saturation", s->set_saturation, s->status.saturation, -2, 2);
  } else if (isMessage("camera/flip")) {
    cameraSetting("camera/flip", s->set_vflip, s->status.vflip, 0, 1);
  } else if (isMessage("camera/mirror")) {
    cameraSetting("camera/mirror", s->set_hmirror, s->status.hmirror, 0, 1);

  } else if (isMessage("light")) {
    if (numberCount == 0 && textArgument[0] == 0) {
      // no argument: just report the level
    } else if (strcmp(textArgument, "on") == 0) {
      setLight(LIGHT_ON_LEVEL);
    } else if (strcmp(textArgument, "off") == 0) {
      setLight(0);
    } else if (strcmp(textArgument, "toggle") == 0) {
      setLight(lightLevel > 0 ? 0 : LIGHT_ON_LEVEL);
    } else if (numberCount > 0) {
      setLight((int)roundf(number[0]));          // 0..255
    }
    lightOffAt = 0;                              // cancel a running /flash
    sendNumber("light/state", lightLevel);

  } else if (isMessage("flash")) {
    float milliseconds = (numberCount > 0) ? number[0] : 200;
    int   level        = (numberCount > 1) ? (int)number[1] : LIGHT_ON_LEVEL;
    if (milliseconds < 1) milliseconds = 1;
    setLight(level);
    lightOffAt = millis() + (unsigned long)milliseconds;
    if (lightOffAt == 0) lightOffAt = 1;         // 0 is reserved for "no timer"
    sendNumber("light/state", lightLevel);

  } else if (isMessage("identify")) {
    float seconds = (numberCount > 0) ? number[0] : 10;
    identifyUntil = millis() + (unsigned long)(seconds * 1000);

  } else if (isMessage("ping")) {
    sendNumber("pong", millis() / 1000);

  } else if (isMessage("who")) {
    sendText("iam", WiFi.localIP().toString().c_str());

  } else if (isMessage("reboot")) {
    delay(100);
    ESP.restart();
  }
}


// =====================================================================
//  FIRMWARE UPDATES OVER WIFI
// =====================================================================

void otaStart() {
  videoOn = false;                               // free the WiFi for the update
  setLight(0);
  showColor(120, 0, 120);                        // purple
  sendText("ota", "start");
}

void otaProgress(unsigned int done, unsigned int total) {
  // the update blocks everything else, so blink the LED from here
  bool bright = ((done * 8 / (total ? total : 1)) % 2) == 1;
  if (bright) showColor(120, 0, 120); else showColor(40, 0, 40);
}

void otaEnd() {
  showColor(0, 120, 0);                          // green: done, board restarts
  sendText("ota", "done");
}

void otaError(ota_error_t error) {
  showColor(255, 0, 0);                          // red: something went wrong
  sendText("ota", "error");
}

void startOta() {
  if (otaStarted) return;
  ArduinoOTA.setHostname(NAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.onStart(otaStart);
  ArduinoOTA.onProgress(otaProgress);
  ArduinoOTA.onEnd(otaEnd);
  ArduinoOTA.onError(otaError);
  ArduinoOTA.begin();
  otaStarted = true;
}


// =====================================================================
//  WIFI
// =====================================================================

void connectWifi() {
  WiFi.setHostname(NAME);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                          // stay awake: faster video, broadcasts arrive
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  lastWifiTry = millis();
}