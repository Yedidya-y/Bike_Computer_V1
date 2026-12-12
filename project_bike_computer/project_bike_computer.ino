/*
 * ESP32 Smart Bike Computer
 *
 * Reads speed and cadence from BLE sensors and position from a GPS module,
 * then looks ahead on a GPX route stored on an SD card to suggest a gear
 * change before a climb starts.
 */

#include <Wire.h>
#include <SPI.h>
#include <SD.h>

#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <BLEDevice.h>
#include <TinyGPS++.h>

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

// BLE addresses of the sensors. Replace these with your own.
const char* const SPEED_SENSOR_ADDRESS   = "fa:77:64:cc:c4:fb";
const char* const CADENCE_SENSOR_ADDRESS = "ce:30:ae:74:5e:32";

// These sensors use random static addresses, not public ones.
const uint8_t SENSOR_ADDRESS_TYPE = 1;  // 0 = public, 1 = random

const char* const ROUTE_FILE = "/route.gpx";

const int SD_CS_PIN  = 5;
const int GPS_RX_PIN = 16;  // ESP32 receives from the GPS module
const int GPS_TX_PIN = 17;  // ESP32 transmits to the GPS module
const uint32_t GPS_BAUD = 9600;

const int SCREEN_WIDTH  = 128;
const int SCREEN_HEIGHT = 64;
const uint8_t SCREEN_ADDRESS = 0x3C;

const uint32_t DISPLAY_INTERVAL_MS    = 200;
const uint32_t ROUTE_CHECK_INTERVAL_MS = 10000;
const uint32_t BLE_RETRY_INTERVAL_MS  = 5000;
const uint32_t BLE_CONNECT_TIMEOUT_MS = 5000;
const uint32_t RPM_TIMEOUT_MS         = 3000;  // no new revolution: stopped
const uint32_t ALERT_DURATION_MS      = 3000;

const float ROUTE_MATCH_RADIUS_M = 25.0;   // rider counts as "on" a route point
const float LOOK_AHEAD_M         = 100.0;
const float CLIMB_THRESHOLD_M    = 5.0;    // climb within the look-ahead
const float CADENCE_THRESHOLD_RPM = 70.0;

// ---------------------------------------------------------------------------
// Global state
// ---------------------------------------------------------------------------

// Bluetooth Cycling Speed and Cadence (CSC) service and measurement UUIDs
static BLEUUID CSC_SERVICE_UUID((uint16_t)0x1816);
static BLEUUID CSC_MEASUREMENT_UUID((uint16_t)0x2A5B);

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
TinyGPSPlus gps;
HardwareSerial gpsSerial(1);

bool displayReady = false;
bool sdReady = false;

// Written by the BLE notification callback, read by loop()
volatile float wheelRPM = 0.0;
volatile float crankRPM = 0.0;
volatile uint32_t lastWheelUpdateMs = 0;
volatile uint32_t lastCrankUpdateMs = 0;

// Previous packet, used to calculate the change between packets
uint32_t prevWheelRevs = 0;
uint16_t prevWheelTime = 0;
volatile bool hasPrevWheel = false;

uint16_t prevCrankRevs = 0;
uint16_t prevCrankTime = 0;
volatile bool hasPrevCrank = false;

bool alertActive = false;
uint32_t alertStartMs = 0;
uint32_t lastDisplayMs = 0;
uint32_t lastRouteCheckMs = 0;

// ---------------------------------------------------------------------------
// BLE sensors
// ---------------------------------------------------------------------------

// Decodes a CSC measurement packet. Event times are in units of 1/1024 s.
// Unsigned subtraction keeps the differences correct when a counter wraps.
static void onCscNotify(BLERemoteCharacteristic* characteristic,
                        uint8_t* data, size_t length, bool isNotify) {
  if (length < 1) return;

  const uint8_t flags = data[0];
  size_t i = 1;

  if (flags & 0x01) {  // wheel data present
    if (i + 6 > length) return;
    const uint32_t revs = (uint32_t)data[i] | ((uint32_t)data[i + 1] << 8) |
                          ((uint32_t)data[i + 2] << 16) | ((uint32_t)data[i + 3] << 24);
    const uint16_t eventTime = data[i + 4] | (data[i + 5] << 8);
    i += 6;

    const uint32_t deltaRevs = revs - prevWheelRevs;
    const uint16_t deltaTime = eventTime - prevWheelTime;
    if (hasPrevWheel && deltaTime > 0) {
      wheelRPM = deltaRevs * 60.0f * 1024.0f / deltaTime;
      lastWheelUpdateMs = millis();
    }
    prevWheelRevs = revs;
    prevWheelTime = eventTime;
    hasPrevWheel = true;
  }

  if (flags & 0x02) {  // crank data present
    if (i + 4 > length) return;
    const uint16_t revs = data[i] | (data[i + 1] << 8);
    const uint16_t eventTime = data[i + 2] | (data[i + 3] << 8);

    const uint16_t deltaRevs = revs - prevCrankRevs;
    const uint16_t deltaTime = eventTime - prevCrankTime;
    if (hasPrevCrank && deltaTime > 0) {
      crankRPM = deltaRevs * 60.0f * 1024.0f / deltaTime;
      lastCrankUpdateMs = millis();
    }
    prevCrankRevs = revs;
    prevCrankTime = eventTime;
    hasPrevCrank = true;
  }
}

// One BLE sensor and its connection state
class CscSensor : public BLEClientCallbacks {
 public:
  CscSensor(const char* name, const char* address, volatile bool& hasPrevious)
      : name(name), address(address), hasPrevious(hasPrevious) {}

  bool isConnected() const { return connected; }

  bool connect() {
    // The previous client is freed here, not on failure, because its
    // disconnect event can still arrive after disconnect() returns.
    delete client;
    client = BLEDevice::createClient();
    client->setClientCallbacks(this);

    Serial.printf("Connecting to %s sensor (%s)\n", name, address);
    if (!client->connect(BLEAddress(address, SENSOR_ADDRESS_TYPE),
                         SENSOR_ADDRESS_TYPE, BLE_CONNECT_TIMEOUT_MS)) {
      return false;
    }

    BLERemoteService* service = client->getService(CSC_SERVICE_UUID);
    BLERemoteCharacteristic* measurement =
        service ? service->getCharacteristic(CSC_MEASUREMENT_UUID) : nullptr;
    if (!measurement || !measurement->canNotify()) {
      Serial.printf("%s sensor: CSC measurement not available\n", name);
      client->disconnect();
      return false;
    }

    hasPrevious = false;  // counters may have restarted
    measurement->registerForNotify(onCscNotify);
    connected = client->isConnected();
    if (connected) Serial.printf("%s sensor connected\n", name);
    return connected;
  }

  void onConnect(BLEClient*) override {}

  void onDisconnect(BLEClient*) override {
    connected = false;  // bleTask() will reconnect
  }

 private:
  const char* name;
  const char* address;
  volatile bool& hasPrevious;
  BLEClient* client = nullptr;
  volatile bool connected = false;
};

CscSensor speedSensor("speed", SPEED_SENSOR_ADDRESS, hasPrevWheel);
CscSensor cadenceSensor("cadence", CADENCE_SENSOR_ADDRESS, hasPrevCrank);

// Connecting can block for seconds, so it runs outside loop().
void bleTask(void*) {
  for (;;) {
    if (!speedSensor.isConnected()) speedSensor.connect();
    if (!cadenceSensor.isConnected()) cadenceSensor.connect();
    vTaskDelay(pdMS_TO_TICKS(BLE_RETRY_INTERVAL_MS));
  }
}

// Sensors repeat the same event time when nothing moves, so a stop shows up
// as missing updates rather than as a packet with zero RPM.
void clearStaleRpm() {
  // Read the timestamp before millis(): the callback may update it in between.
  const uint32_t wheelMs = lastWheelUpdateMs;
  if (millis() - wheelMs > RPM_TIMEOUT_MS) wheelRPM = 0.0;

  const uint32_t crankMs = lastCrankUpdateMs;
  if (millis() - crankMs > RPM_TIMEOUT_MS) crankRPM = 0.0;
}

// ---------------------------------------------------------------------------
// GPS and route
// ---------------------------------------------------------------------------

void readGps() {
  while (gpsSerial.available() > 0) gps.encode(gpsSerial.read());
}

// Returns the number that follows `tag`, up to the `end` marker.
double parseNumberAfter(const String& line, const char* tag, const char* end) {
  const int start = line.indexOf(tag) + strlen(tag);
  return line.substring(start, line.indexOf(end, start)).toDouble();
}

// Returns the elevation change in meters over the next LOOK_AHEAD_M of the
// route, or 0 if there is no GPS fix, no route, or the rider is off the route.
float getUpcomingClimb() {
  if (!sdReady || !gps.location.isValid() || !gps.location.isUpdated()) return 0.0;

  const double riderLat = gps.location.lat();
  const double riderLon = gps.location.lng();

  File route = SD.open(ROUTE_FILE);
  if (!route) return 0.0;

  bool onRoute = false;
  double prevLat = 0.0, prevLon = 0.0;
  float startElevation = 0.0, elevation = 0.0, distance = 0.0, climb = 0.0;

  while (route.available()) {
    String line = route.readStringUntil('\n');
    if (line.indexOf("<trkpt") == -1) continue;

    const double lat = parseNumberAfter(line, "lat=\"", "\"");
    const double lon = parseNumberAfter(line, "lon=\"", "\"");

    // <ele> is on the same line as <trkpt> or on the next one
    if (line.indexOf("<ele>") == -1) line = route.readStringUntil('\n');
    if (line.indexOf("<ele>") != -1) elevation = parseNumberAfter(line, "<ele>", "</ele>");

    if (!onRoute) {
      if (TinyGPSPlus::distanceBetween(riderLat, riderLon, lat, lon) >= ROUTE_MATCH_RADIUS_M) continue;
      onRoute = true;
      startElevation = elevation;
    } else {
      distance += TinyGPSPlus::distanceBetween(prevLat, prevLon, lat, lon);
      if (distance >= LOOK_AHEAD_M) {
        climb = elevation - startElevation;
        break;
      }
    }
    prevLat = lat;
    prevLon = lon;
  }

  route.close();
  return climb;
}

// ---------------------------------------------------------------------------
// Output
// ---------------------------------------------------------------------------

void showStatus() {
  const float wheel = wheelRPM;
  const float crank = crankRPM;
  const float gearRatio = crank > 0.0f ? wheel / crank : 0.0f;

  Serial.printf("Speed sensor: %s | Cadence sensor: %s | Wheel RPM: %.1f | Crank RPM: %.1f | Gear: %.2f\n",
                speedSensor.isConnected() ? "OK" : "-",
                cadenceSensor.isConnected() ? "OK" : "-",
                wheel, crank, gearRatio);

  if (!displayReady) return;
  display.clearDisplay();
  display.setCursor(0, 0);
  display.printf("BLE:%s%s GPS:%s SD:%s\n",
                 speedSensor.isConnected() ? "S" : "-",
                 cadenceSensor.isConnected() ? "C" : "-",
                 gps.location.isValid() ? "OK" : "NO",
                 sdReady ? "OK" : "NO");
  display.printf("Crank RPM: %.1f\n", crank);
  display.printf("Wheel RPM: %.1f\n", wheel);
  display.printf("Gear Ratio: %.2f\n", gearRatio);
  if (alertActive) display.println("SHIFT DOWN!");
  display.display();
}

// ---------------------------------------------------------------------------
// Setup and main loop
// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);

  displayReady = display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS);
  if (displayReady) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println("ESP32 Bike Computer");
    display.println("Initializing...");
    display.display();
  } else {
    Serial.println("Display initialization failed");
  }

  gpsSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

  sdReady = SD.begin(SD_CS_PIN);
  if (!sdReady) Serial.println("SD card not found: climb alerts are disabled");

  BLEDevice::init("ESP32 Bike Computer");
  xTaskCreate(bleTask, "ble", 8192, nullptr, 1, nullptr);
}

void loop() {
  const uint32_t now = millis();

  readGps();
  clearStaleRpm();

  if (now - lastRouteCheckMs >= ROUTE_CHECK_INTERVAL_MS) {
    lastRouteCheckMs = now;
    if (getUpcomingClimb() > CLIMB_THRESHOLD_M && crankRPM > CADENCE_THRESHOLD_RPM) {
      alertActive = true;
      alertStartMs = now;
    }
  }
  if (alertActive && now - alertStartMs > ALERT_DURATION_MS) alertActive = false;

  if (now - lastDisplayMs >= DISPLAY_INTERVAL_MS) {
    lastDisplayMs = now;
    showStatus();
  }
}
