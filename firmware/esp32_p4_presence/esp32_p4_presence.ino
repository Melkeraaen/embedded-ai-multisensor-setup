// ESP32-P4 leser sju sensorer og sender målingene til Pi-en over MQTT.

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <ArduinoMqttClient.h>
#include <DFRobot_C4001.h>
#include <SensirionI2cScd4x.h>
#include <DFRobot_MatrixLidar.h>
#include <Adafruit_MLX90640.h>
#include <ESP_I2S.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <math.h>
#include "secrets.h"

#if !defined(CONFIG_IDF_TARGET_ESP32P4)
#error "Denne firmwaren skal bygges for ESP32-P4."
#endif

#if !CONFIG_ESP_HOSTED_ENABLED
#error "Arduino-kjernen mangler ESP-Hosted. Bruk det separate P4-miljoet."
#endif

const char *DEVICE_ID = "esp01";

const int PIR_PIN = 20;
const uint32_t SAMPLE_INTERVAL = 1000;
const uint32_t PIR_WARMUP = 60000;
const uint32_t AUDIO_RATE = 16000;
// Start P4 på nytt hvis C6 eller Wi-Fi låser seg.
const uint32_t NETWORK_RESTART_MS = 90000;
const uint32_t LOOP_WATCHDOG_MS = 60000;
// Lavere terskel gir mer følsom radar. Biblioteket støtter opptil 25 m.
const uint16_t RADAR_MIN_CM = 30;
const uint16_t RADAR_MAX_CM = 2500;
const uint16_t RADAR_THRESHOLD = 5;

SensirionI2cScd4x scd41;
DFRobot_C4001_UART radar(&Serial1, 9600, 23, 26);
DFRobot_MatrixLidar_I2C tof(0x33, &Wire);

TwoWire thermalWire(1);
Adafruit_MLX90640 thermal;
I2SClass microphone;

WiFiClient wifiClient;
MqttClient mqtt(wifiClient);

// 4x4 gir lengre rekkevidde enn 8x8 (VL53L7CX-databladet, tabell 17-18).
#ifndef TOF_SIZE
#define TOF_SIZE 4
#endif
#if TOF_SIZE != 4 && TOF_SIZE != 8
#error "TOF_SIZE må være 4 eller 8"
#endif
// getAllData kan fylle 64 celler selv om vi har valgt 4x4.
uint16_t distances[64];
float temperatures[768];

bool radarReady = false;
bool scdReady = false;
bool tofReady = false;
bool thermalReady = false;
bool microphoneReady = false;

uint32_t pirStart = 0;
uint32_t lastSample = 0;
uint32_t lastScdCheck = 0;
uint32_t lastNetworkTry = 0;
uint32_t lastStatus = 0;

uint32_t sequence = 0;
uint32_t bootId = 0;
uint32_t failedSends = 0;
uint32_t lastSendOk = 0;

QueueHandle_t audioQueue = nullptr;
QueueHandle_t ldQueue = nullptr;
bool ldReady = false;
uint64_t ldLastFrameMs = 0;
uint32_t ldLastSend = 0;
uint64_t ldWindowStartMs = 0;
volatile uint32_t ldDropped = 0;
int ldTrackingMode = 0;

struct LdFrame {
  uint8_t data[24];
  uint64_t sampledMs;
};

// C4001 i hastighetsmodus sender linjer som
// $DFDMD,antall,id,avstand_m,fart_m_s,energi,,*
struct RadarFrame {
  int count;
  int id;
  float range;
  float speed;
  uint32_t energy;
  char raw[96];
};

struct RadarConfig {
  uint16_t minRange;
  uint16_t maxRange;
  uint16_t threshold;
  int microMotion;
};

RadarFrame radarFrame;
RadarConfig radarConfig;
char radarLine[96];
size_t radarLineLength = 0;
uint32_t radarFrames = 0;
uint32_t radarFramesWithTarget = 0;
// Vinduet en radarmelding dekker, og min/maks over rammer med mål i vinduet
uint64_t radarWindowStartMs = 0;
uint64_t radarLastFrameMs = 0;
float radarRangeMin = 0;
float radarRangeMax = 0;
uint32_t radarEnergyMax = 0;

struct AudioLevel {
  float rms;
  float peak;
  uint32_t samples;
  uint32_t index;
  uint64_t startedMs;
  uint64_t endedMs;
};

// Ferdige lydvinduer går i en kø, så ingen overskrives. Tap telles i audioDropped.
volatile uint32_t audioDropped = 0;
volatile uint32_t audioLastWindow = 0;

uint64_t uptimeMs() {
  return (uint64_t)esp_timer_get_time() / 1000;
}

bool hasDevice(TwoWire &bus, uint8_t address) {
  bus.beginTransmission(address);
  return bus.endTransmission() == 0;
}

// uptimeRef sier hva uptime_ms betyr, f.eks. "read_start" eller "window_end"
String messageStart(const char *sensorId, uint64_t sampledAt,
                    const char *unit, const char *uptimeRef,
                    const char *type = "measurement") {
  String message;
  message.reserve(512);

  message = "{\"type\":\"" + String(type) + "\",\"device_id\":\"";
  message += DEVICE_ID;
  message += "\",\"sensor_id\":\"" + String(sensorId) + "\"";
  message += ",\"boot_id\":" + String(bootId);
  message += ",\"seq\":" + String(++sequence);
  message += ",\"uptime_ms\":" + String((unsigned long long)sampledAt);
  message += ",\"uptime_ref\":\"" + String(uptimeRef) + "\"";
  message += ",\"data_stage\":\"collection\",\"board\":\"ESP32-P4-WIFI6\"";
  message += ",\"firmware_version\":\"p4-mqtt-6\",\"unit\":\"";
  message += unit;
  message += "\"";

  return message;
}

void sendMessage(const char *sensorId, const String &message) {
  if (!mqtt.connected()) {
    failedSends++;
    return;
  }

  String topic = "presence/sensors/" + String(sensorId);

  if (!mqtt.beginMessage(
        topic.c_str(), (unsigned long)message.length(), false, 1)) {
    failedSends++;
    mqtt.stop();
    Serial.println("MQTT: kunne ikke starte sending.");
    return;
  }

  size_t written = mqtt.print(message);
  int result = mqtt.endMessage();

  if (written != message.length() || result != 1) {
    failedSends++;
    mqtt.stop();
    Serial.println("MQTT: sending feilet. Maalingen kan mangle.");
    return;
  }

  lastSendOk = millis();

  Serial.printf(
    "Sendt %s | seq=%lu | bytes=%u\n",
    sensorId,
    (unsigned long)sequence,
    (unsigned)message.length()
  );

  mqtt.poll();
}

void sendError(const char *sensorId, const char *unit, const char *error) {
  String message = messageStart(
    sensorId, uptimeMs(), unit, "status", "sensor_status"
  );

  message += ",\"value\":null,\"error\":\"" + String(error) + "\"}";
  sendMessage(sensorId, message);
}

void sendBinary(const char *sensorId, int value, uint64_t sampledAt) {
  String message = messageStart(sensorId, sampledAt, "binary", "read");
  message += ",\"value\":" + String(value) + "}";
  sendMessage(sensorId, message);
}

bool parseRadarLine(const char *line, RadarFrame &frame) {
  if (strncmp(line, "$DFDMD,", 7) != 0) return false;

  char copy[96];
  strncpy(copy, line, sizeof(copy) - 1);
  copy[sizeof(copy) - 1] = 0;

  // Tomme felt må beholde plassen sin i rammen.
  char *fields[8];
  int count = 0;
  char *p = copy + 7;
  fields[count++] = p;

  while (*p && count < 8) {
    if (*p == ',') {
      *p = 0;
      fields[count++] = p + 1;
    } else if (*p == '*') {
      *p = 0;
      break;
    }
    p++;
  }

  if (count < 5 || !*fields[0]) return false;

  frame.count = atoi(fields[0]);

  if (frame.count > 0) {
    if (!*fields[1] || !*fields[2] || !*fields[3] || !*fields[4]) {
      return false;
    }

    frame.id = atoi(fields[1]);
    frame.range = atof(fields[2]);
    frame.speed = atof(fields[3]);
    frame.energy = strtoul(fields[4], nullptr, 10);
  }

  // Rålinjen skal kunne stå i en JSON-streng.
  size_t j = 0;
  for (size_t i = 0; line[i] && j < sizeof(frame.raw) - 1; i++) {
    if (line[i] >= 32 && line[i] < 127 &&
        line[i] != '"' && line[i] != '\\') {
      frame.raw[j++] = line[i];
    }
  }
  frame.raw[j] = 0;

  return true;
}

void pollRadar() {
  if (!radarReady) return;

  while (Serial1.available()) {
    char c = Serial1.read();

    if (c != '\n' && c != '\r') {
      if (radarLineLength < sizeof(radarLine) - 1) {
        radarLine[radarLineLength++] = c;
      } else {
        radarLineLength = 0;
      }
      continue;
    }

    if (!radarLineLength) continue;

    radarLine[radarLineLength] = 0;
    radarLineLength = 0;

    RadarFrame frame = {};

    if (parseRadarLine(radarLine, frame)) {
      radarFrame = frame;
      radarLastFrameMs = uptimeMs();
      radarFrames++;
      if (frame.count > 0) {
        if (!radarFramesWithTarget++) {
          radarRangeMin = radarRangeMax = frame.range;
          radarEnergyMax = frame.energy;
        } else {
          radarRangeMin = min(radarRangeMin, frame.range);
          radarRangeMax = max(radarRangeMax, frame.range);
          radarEnergyMax = max(radarEnergyMax, frame.energy);
        }
      }
    }
  }
}

void sendRadar(uint64_t sampledAt) {
  String message = messageStart("radar01", sampledAt, "target", "window_end");

  // Rammetid er når P4 leste linjen fra UART, ikke radarens måletid.
  message += ",\"window_start_ms\":";
  message += String((unsigned long long)radarWindowStartMs);
  message += ",\"window_end_ms\":" + String((unsigned long long)sampledAt);
  message += ",\"last_frame_ms\":";
  message += radarFrames
    ? String((unsigned long long)radarLastFrameMs) : String("null");

  message += ",\"config\":{\"mode\":\"speed\"";
  message += ",\"min_range_cm\":" + String(radarConfig.minRange);
  message += ",\"max_range_cm\":" + String(radarConfig.maxRange);
  message += ",\"threshold\":" + String(radarConfig.threshold);
  message += ",\"micro_motion\":" + String(radarConfig.microMotion);
  message += "}";

  message += ",\"value\":{\"frames\":" + String(radarFrames);
  message += ",\"frames_with_target\":" + String(radarFramesWithTarget);

  // Over alle rammer med mål i vinduet, ikke bare den siste.
  if (radarFramesWithTarget) {
    message += ",\"range_min_m\":" + String(radarRangeMin, 3);
    message += ",\"range_max_m\":" + String(radarRangeMax, 3);
    message += ",\"energy_max\":" + String((unsigned long)radarEnergyMax);
  } else {
    message += ",\"range_min_m\":null,\"range_max_m\":null";
    message += ",\"energy_max\":null";
  }

  // Siste ramme i intervallet. Uten rammer er alle feltene null.
  if (!radarFrames) {
    message += ",\"presence\":null,\"target_count\":null";
    message += ",\"target_id\":null,\"range_m\":null";
    message += ",\"speed_m_s\":null,\"energy\":null,\"raw\":null}}";
  } else {
    const RadarFrame &f = radarFrame;
    bool target = f.count > 0;

    message += ",\"presence\":" + String(target ? 1 : 0);
    message += ",\"target_count\":" + String(f.count);

    if (target) {
      message += ",\"target_id\":" + String(f.id);
      message += ",\"range_m\":" + String(f.range, 3);
      message += ",\"speed_m_s\":" + String(f.speed, 3);
      message += ",\"energy\":" + String((unsigned long)f.energy);
    } else {
      message += ",\"target_id\":null,\"range_m\":null";
      message += ",\"speed_m_s\":null,\"energy\":null";
    }

    message += ",\"raw\":\"" + String(f.raw) + "\"}}";
  }

  radarFrames = 0;
  radarFramesWithTarget = 0;
  radarWindowStartMs = sampledAt;

  sendMessage("radar01", message);
}

// Leser LD2450-rammer (30 byte) fra UART mens hovedløkken gjør resten
void ldTask(void *unused) {
  uint8_t frame[30];
  size_t used = 0;

  while (true) {
    while (Serial2.available()) {
      uint8_t b = Serial2.read();
      if (used == sizeof(frame)) {
        memmove(frame, frame + 1, sizeof(frame) - 1);
        used--;
      }
      frame[used++] = b;
      if (used != sizeof(frame)) continue;

      if (frame[0] == 0xAA && frame[1] == 0xFF &&
          frame[2] == 0x03 && frame[3] == 0x00 &&
          frame[28] == 0x55 && frame[29] == 0xCC) {
        LdFrame sample;
        memcpy(sample.data, frame + 4, sizeof(sample.data));
        sample.sampledMs = uptimeMs();
        if (xQueueSend(ldQueue, &sample, 0) != pdTRUE) ldDropped = ldDropped + 1;
        used = 0;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

uint16_t ldRead16(const uint8_t *p) {
  return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
}

int ldSigned(const uint8_t *p) {
  uint16_t raw = ldRead16(p);
  int value = raw & 0x7fff;
  return (raw & 0x8000) ? value : -value;
}

// Et mål er 8 byte: X, Y, fart og oppløsning. Tom plass er bare nuller.
bool ldHasTarget(const uint8_t *p) {
  for (int i = 0; i < 8; i++) {
    if (p[i]) return true;
  }
  return false;
}

int ldTargetCount(const LdFrame &frame) {
  int count = 0;
  for (int i = 0; i < 3; i++) {
    if (ldHasTarget(frame.data + i * 8)) count++;
  }
  return count;
}

// Hi-Link-kommando: FD FC FB FA, lengde, kommandoord, verdi, 04 03 02 01.
// Svaret har kommandoord | 0x0100 og status 0. Gir antall databyte, eller -1.
int ldCommand(uint16_t command, const uint8_t *value, uint8_t valueLength,
              uint8_t *reply = nullptr, size_t replySize = 0) {
  static const uint8_t head[] = {0xFD, 0xFC, 0xFB, 0xFA};
  static const uint8_t tail[] = {0x04, 0x03, 0x02, 0x01};

  while (Serial2.available()) Serial2.read();
  Serial2.write(head, sizeof(head));
  Serial2.write(uint8_t(2 + valueLength));
  Serial2.write(uint8_t(0));
  Serial2.write(uint8_t(command & 0xff));
  Serial2.write(uint8_t(command >> 8));
  if (valueLength) Serial2.write(value, valueLength);
  Serial2.write(tail, sizeof(tail));
  Serial2.flush();

  uint8_t buf[40];
  size_t used = 0;
  uint32_t start = millis();

  while (millis() - start < 500) {
    if (!Serial2.available()) {
      delay(1);
      continue;
    }
    uint8_t b = Serial2.read();
    // Datarammer kan ligge foran svaret. Synkroniser på hodet.
    if (used < sizeof(head) && b != head[used]) {
      used = 0;
      if (b != head[0]) continue;
    }
    buf[used++] = b;
    if (used < 6) continue;

    size_t total = 6 + ldRead16(buf + 4) + sizeof(tail);
    if (total < 14 || total > sizeof(buf)) {
      used = 0;
      continue;
    }
    if (used < total) continue;
    used = 0;

    if (memcmp(buf + total - 4, tail, sizeof(tail)) != 0) continue;
    if (ldRead16(buf + 6) != (command | 0x0100)) continue;
    if (ldRead16(buf + 8) != 0) return -1;

    size_t length = total - 14;
    if (reply) memcpy(reply, buf + 10, min(length, replySize));
    return length;
  }
  return -1;
}

// LD2450 kan trenge flere forsøk rett etter oppstart.
void configureLd2450() {
  static const uint8_t enableValue[] = {0x01, 0x00};

  for (int attempt = 0; attempt < 5 && ldTrackingMode != 2; attempt++) {
    if (attempt) delay(1000);
    if (ldCommand(0x00FF, enableValue, sizeof(enableValue)) < 0) continue;

    ldCommand(0x0090, nullptr, 0);

    uint8_t mode[2];
    if (ldCommand(0x0091, nullptr, 0, mode, sizeof(mode)) == 2) {
      ldTrackingMode = ldRead16(mode);
    }

    ldCommand(0x00FE, nullptr, 0);
  }

  Serial.printf(
    "LD2450: sporingsmodus=%d (1 enkeltmal, 2 flermal, 0 ukjent)\n",
    ldTrackingMode
  );
}

void startLd2450() {
  ldQueue = xQueueCreate(128, sizeof(LdFrame));
  if (!ldQueue) return;
  Serial2.setRxBufferSize(2048);
  Serial2.begin(256000, SERIAL_8N1, 22, 21);
  configureLd2450();
  ldWindowStartMs = uptimeMs();
  ldReady = xTaskCreate(ldTask, "ld2450", 4096, nullptr, 2, nullptr) == pdPASS;
  if (!ldReady) {
    Serial2.end();
    vQueueDelete(ldQueue);
    ldQueue = nullptr;
  }
}

const char *ldModeName() {
  if (ldTrackingMode == 2) return "\"multi\"";
  if (ldTrackingMode == 1) return "\"single\"";
  return "null";
}

// Mål som [x_mm, y_mm, speed_cm_s, resolution_mm], eller som objekt.
String ldTargets(const LdFrame &frame, bool compact, int &count) {
  String targets = "[";
  count = 0;
  for (int i = 0; i < 3; i++) {
    const uint8_t *p = frame.data + i * 8;
    if (!ldHasTarget(p)) continue;
    if (count++) targets += ",";
    if (compact) {
      targets += "[" + String(ldSigned(p)) + "," + String(ldSigned(p + 2));
      targets += "," + String(ldSigned(p + 4)) + "," + String(ldRead16(p + 6)) + "]";
    } else {
      targets += "{\"x_mm\":" + String(ldSigned(p));
      targets += ",\"y_mm\":" + String(ldSigned(p + 2));
      targets += ",\"speed_cm_s\":" + String(ldSigned(p + 4));
      targets += ",\"resolution_mm\":" + String(ldRead16(p + 6)) + "}";
    }
  }
  return targets + "]";
}

LdFrame ldFrames[128];

// Én melding i sekundet: siste ramme, høyeste antall mål og alle rammene
// (frame_targets). uptime_ms er når P4 leste siste ramme.
void sendLd2450() {
  if (!ldReady || millis() - ldLastSend < SAMPLE_INTERVAL) return;
  ldLastSend = millis();

  int frames = 0;
  int maxTargets = 0;

  while (frames < 128 &&
         xQueueReceive(ldQueue, &ldFrames[frames], 0) == pdTRUE) {
    maxTargets = max(maxTargets, ldTargetCount(ldFrames[frames]));
    frames++;
  }
  if (!frames) return;

  const LdFrame &last = ldFrames[frames - 1];
  uint64_t windowEnd = uptimeMs();
  ldLastFrameMs = last.sampledMs;

  // [ms relativt til uptime_ms (<= 0), [[x, y, fart, oppløsning], ...]]
  String all;
  all.reserve(frames * 48);
  all = "[";
  int count = 0;
  for (int i = 0; i < frames; i++) {
    if (i) all += ",";
    all += "[" + String((long)((int64_t)ldFrames[i].sampledMs - (int64_t)last.sampledMs)) + ",";
    all += ldTargets(ldFrames[i], true, count) + "]";
  }
  all += "]";

  String targets = ldTargets(last, false, count);

  String message = messageStart(
    "ld2450", last.sampledMs, "targets", "last_frame_read"
  );
  message += ",\"window_start_ms\":" + String((unsigned long long)ldWindowStartMs);
  message += ",\"window_end_ms\":" + String((unsigned long long)windowEnd);
  message += ",\"first_frame_ms\":";
  message += String((unsigned long long)ldFrames[0].sampledMs);
  message += ",\"queue_dropped_total\":" + String((unsigned long)ldDropped);
  message += ",\"tracking_mode\":" + String(ldModeName());
  message += ",\"value\":{\"frames\":" + String(frames);
  message += ",\"max_target_count\":" + String(maxTargets);
  message += ",\"target_count\":" + String(count);
  message += ",\"targets\":" + targets;
  message += ",\"frame_targets\":" + all + "}}";

  ldWindowStartMs = windowEnd;
  sendMessage("ld2450", message);
}

void readScd41() {
  if (!scdReady || millis() - lastScdCheck < 1000) return;

  lastScdCheck = millis();

  bool ready = false;
  int16_t error = scd41.getDataReadyStatus(ready);

  if (error != 0) {
    sendError("scd01", "environment", "data_ready_failed");
    return;
  }

  if (!ready) return;

  uint16_t co2 = 0;
  float temperature = NAN;
  float humidity = NAN;

  uint64_t sampledAt = uptimeMs();
  error = scd41.readMeasurement(co2, temperature, humidity);

  if (error != 0 || co2 == 0 ||
      !isfinite(temperature) || !isfinite(humidity)) {
    sendError("scd01", "environment", "measurement_failed");
    return;
  }

  String message = messageStart(
    "scd01", sampledAt, "environment", "read_start"
  );

  message += ",\"value\":{\"co2_ppm\":" + String(co2);
  message += ",\"temperature_C\":" + String(temperature, 2);
  message += ",\"humidity_pct\":" + String(humidity, 2) + "}}";

  sendMessage("scd01", message);
}

void readTof() {
  if (!tofReady) return;

  for (int i = 0; i < TOF_SIZE * TOF_SIZE; i++) distances[i] = 65535;

  uint64_t sampledAt = uptimeMs();
  uint8_t error = tof.getAllData(distances);
  uint64_t duration = uptimeMs() - sampledAt;

  if (error != 0) {
    sendError("tof01", "mm", "read_failed");
    return;
  }

  int valid = 0;

  // values: gyldige avstander, ellers null. raw: ufiltrert fra biblioteket
  // (ingen status per sone; 65535 kan bety at cellen ikke ble fylt).
  String values;
  String raw;
  values.reserve(512);
  raw.reserve(512);
  values = "[";
  raw = "[";

  for (int row = 0; row < TOF_SIZE; row++) {
    if (row) {
      values += ",";
      raw += ",";
    }
    values += "[";
    raw += "[";

    for (int col = 0; col < TOF_SIZE; col++) {
      if (col) {
        values += ",";
        raw += ",";
      }

      uint16_t value = distances[row * TOF_SIZE + col];
      raw += String(value);

      if (value >= 20 && value < 4000) {
        values += String(value);
        valid++;
      } else {
        values += "null";
      }
    }

    values += "]";
    raw += "]";
  }

  values += "]";
  raw += "]";

  String message = messageStart("tof01", sampledAt, "mm", "read_start");

  message += ",\"read_duration_ms\":";
  message += String((unsigned long long)duration);
  message += ",\"rows\":" + String(TOF_SIZE) + ",\"cols\":" + String(TOF_SIZE);
  message += ",\"valid_cells\":" + String(valid);
  message += ",\"valid_range_mm\":[20,3999]";
  message += ",\"raw_mm\":" + raw;
  message += ",\"value\":" + values + "}";

  sendMessage("tof01", message);
}

void readThermal() {
  if (!thermalReady) return;

  for (int i = 0; i < 768; i++) temperatures[i] = NAN;

  uint64_t sampledAt = uptimeMs();
  int error = thermal.getFrame(temperatures);
  uint64_t duration = uptimeMs() - sampledAt;

  if (error != 0) {
    sendError("mlx01", "degC", "read_failed");
    return;
  }

  String values;

  if (!values.reserve(8192)) {
    sendError("mlx01", "degC", "memory_failed");
    return;
  }

  int valid = 0;
  values = "[";

  for (int row = 0; row < 24; row++) {
    if (row) values += ",";
    values += "[";

    for (int col = 0; col < 32; col++) {
      if (col) values += ",";

      float value = temperatures[row * 32 + col];

      if (isfinite(value) && value >= -40 && value <= 300) {
        values += String(value, 2);
        valid++;
      } else {
        values += "null";
      }
    }

    values += "]";
  }

  values += "]";

  if (!valid) {
    sendError("mlx01", "degC", "no_valid_cells");
    return;
  }

  String message = messageStart("mlx01", sampledAt, "degC", "read_start");

  message += ",\"read_duration_ms\":";
  message += String((unsigned long long)duration);
  // Samme verdier som startSensors() setter. Emissivitet 0,95 og
  // Ta-8 °C som reflektert temperatur er faste i Adafruit-biblioteket.
  message += ",\"config\":{\"mode\":\"chess\",\"adc_bits\":18";
  message += ",\"refresh_hz\":8,\"emissivity\":0.95}";
  message += ",\"rows\":24,\"cols\":32,\"valid_cells\":" + String(valid);
  message += ",\"value\":" + values + "}";

  sendMessage("mlx01", message);
}

void microphoneTask(void *unused) {
  int32_t buffer[256];

  double sum = 0;
  double sumSquares = 0;
  double minimum = 1;
  double maximum = -1;

  uint32_t count = 0;
  uint32_t index = 0;
  uint64_t startedMs = uptimeMs();

  while (true) {
    size_t bytes = microphone.readBytes(
      (char *)buffer, sizeof(buffer)
    );

    if (!bytes) {
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }

    for (size_t i = 0; i < bytes / sizeof(int32_t); i++) {
      double value = (buffer[i] >> 8) / 8388608.0;

      sum += value;
      sumSquares += value * value;

      if (value < minimum) minimum = value;
      if (value > maximum) maximum = value;

      count++;
    }

    if (count >= AUDIO_RATE) {
      double mean = sum / count;
      double variance = fmax(0, sumSquares / count - mean * mean);

      AudioLevel level;
      level.rms = sqrt(variance);
      level.peak = fmax(
        fabs(minimum - mean), fabs(maximum - mean)
      );
      level.samples = count;
      level.index = ++index;
      level.startedMs = startedMs;
      level.endedMs = uptimeMs();

      if (xQueueSend(audioQueue, &level, 0) != pdTRUE) audioDropped = audioDropped + 1;
      audioLastWindow = millis();

      startedMs = level.endedMs;
      sum = 0;
      sumSquares = 0;
      minimum = 1;
      maximum = -1;
      count = 0;
    }
  }
}

void startMicrophone() {
  // INMP441: SCK=27, WS=32, SD=33, L/R=GND.
  microphone.setPins(27, 32, -1, 33);

  if (!microphone.begin(
        I2S_MODE_STD, AUDIO_RATE,
        I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO)) {
    return;
  }

  audioQueue = xQueueCreate(8, sizeof(AudioLevel));
  audioLastWindow = millis();

  if (!audioQueue) {
    microphone.end();
    return;
  }

  microphoneReady = (
    xTaskCreate(
      microphoneTask, "microphone", 4096, nullptr, 2, nullptr
    ) == pdPASS
  );

  if (!microphoneReady) {
    microphone.end();
    vQueueDelete(audioQueue);
    audioQueue = nullptr;
  }
}

// window_start_ms til window_end_ms er når P4 fikk første og siste
// I2S-blokk. DMA-forsinkelsen er ikke trukket fra.
void sendAudio(const AudioLevel &level) {
  String message = messageStart(
    "sound01", level.endedMs, "normalized", "window_end"
  );

  message += ",\"window_start_ms\":";
  message += String((unsigned long long)level.startedMs);
  message += ",\"window_end_ms\":";
  message += String((unsigned long long)level.endedMs);
  message += ",\"window_index\":" + String((unsigned long)level.index);
  message += ",\"queue_dropped_total\":";
  message += String((unsigned long)audioDropped);

  message += ",\"value\":{\"rms\":" + String(level.rms, 7);
  message += ",\"peak\":" + String(level.peak, 7);
  message += ",\"dbfs\":";
  message += level.rms > 0
    ? String(20.0 * log10(level.rms), 2)
    : "null";
  message += ",\"samples\":" + String(level.samples);
  message += ",\"sample_rate_hz\":" + String(AUDIO_RATE) + "}}";

  sendMessage("sound01", message);
}

void readMicrophone() {
  if (!microphoneReady) return;

  AudioLevel level;
  bool sent = false;

  while (xQueueReceive(audioQueue, &level, 0) == pdTRUE) {
    sendAudio(level);
    sent = true;
  }

  if (!sent && millis() - audioLastWindow > 2500) {
    sendError("sound01", "normalized", "stale_audio");
  }
}

void startSensors() {
  pinMode(PIR_PIN, INPUT);
  pirStart = millis();

  Wire.begin(2, 3);
  Wire.setClock(100000);
  Wire.setTimeOut(100);

  scd41.begin(Wire, 0x62);

  int16_t error = scd41.stopPeriodicMeasurement();

  if (error == 0) {
    delay(500);
    scdReady = scd41.startPeriodicMeasurement() == 0;
  }

  // UART må ha plass til rammer mens MLX og MQTT blokkerer hovedløkken.
  Serial1.setRxBufferSize(4096);

  for (int attempt = 0; attempt < 3 && !radarReady; attempt++) {
    radarReady = radar.begin();
    if (!radarReady) delay(1000);
  }

  if (radarReady) {
    // Hastighetsmodus gir antall, avstand, fart og energi (ikke bare 0/1)
    radar.setSensorMode(eSpeedMode);
    radar.setDetectThres(RADAR_MIN_CM, RADAR_MAX_CM, RADAR_THRESHOLD);
    radar.setFrettingDetection(eON);

    radarConfig.minRange = radar.getTMinRange();
    radarConfig.maxRange = radar.getTMaxRange();
    radarConfig.threshold = radar.getThresRange();
    radarConfig.microMotion = radar.getFrettingDetection();

    radar.setSensor(eStartSen);
    // Over UART returnerer setDetectThres alltid true, så verdiene
    // sjekkes ved å lese dem tilbake. Avstand leses som meter i flyttall.
    radarReady = radarConfig.threshold == RADAR_THRESHOLD &&
                 radarConfig.microMotion == eON &&
                 abs((int)radarConfig.maxRange - RADAR_MAX_CM) <= 1;
    radarWindowStartMs = uptimeMs();

    Serial.printf(
      "Radar: min=%u cm maks=%u cm terskel=%u mikrobevegelse=%d\n",
      radarConfig.minRange, radarConfig.maxRange,
      radarConfig.threshold, radarConfig.microMotion
    );
  }

  if (hasDevice(Wire, 0x33) && tof.begin() == 0) {
    tofReady = tof.setRangingMode(TOF_SIZE == 8 ? eMatrix_8X8 : eMatrix_4x4) == 0;
  }

  thermalWire.begin(4, 5);
  thermalWire.setClock(400000);
  thermalWire.setTimeOut(100);

  if (hasDevice(thermalWire, 0x33)) {
    thermalReady = thermal.begin(0x33, &thermalWire);

    if (thermalReady) {
      thermal.setMode(MLX90640_CHESS);
      thermal.setResolution(MLX90640_ADC_18BIT);
      thermal.setRefreshRate(MLX90640_8_HZ);
    }
  }

  startMicrophone();
  startLd2450();

  Serial.printf(
    "Oppstart: radar=%d SCD41=%d ToF=%d MLX=%d lyd=%d\n",
    radarReady, scdReady, tofReady, thermalReady, microphoneReady
  );
}

void maintainNetwork() {
  if (WiFi.status() == WL_CONNECTED && mqtt.connected()) {
    mqtt.poll();
    return;
  }

  if (millis() - lastNetworkTry < 5000) return;
  lastNetworkTry = millis();

  if (WiFi.status() != WL_CONNECTED) {
    mqtt.stop();
    Serial.println("Venter pa Wi-Fi / C6. Prover igjen.");
    WiFi.reconnect();
    return;
  }

  if (mqtt.connect(MQTT_HOST, MQTT_PORT)) {
    Serial.print("MQTT tilkoblet. P4-adresse: ");
    Serial.println(WiFi.localIP());

    Serial.printf(
      "Ikke bekreftede sendinger siden oppstart: %lu\n",
      (unsigned long)failedSends
    );
  } else {
    Serial.printf(
      "MQTT-tilkobling feilet: %d\n", mqtt.connectError()
    );
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  bootId = esp_random();

  Serial.println(
    "ESP32-P4-WIFI6: sju sensorer -> MQTT -> SQLite"
  );

  startSensors();

  // Interne P4-pinner for SDIO-forbindelsen til C6.
  if (!WiFi.setPins(18, 19, 14, 15, 16, 17, 54)) {
    Serial.println("Kunne ikke konfigurere ESP-Hosted-pinner.");
    return;
  }

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_NAME, WIFI_PASSWORD);

  mqtt.setId("presence-p4-esp01");
  mqtt.setUsernamePassword(MQTT_USER, MQTT_PASSWORD);
  mqtt.setConnectionTimeout(2000);

  // Vakthund på hovedløkken og idle-oppgaven på kjerne 0 (frist LOOP_WATCHDOG_MS)
  esp_task_wdt_config_t watchdog = {
    .timeout_ms = LOOP_WATCHDOG_MS,
    .idle_core_mask = 1 << 0,
    .trigger_panic = true,
  };
  esp_task_wdt_reconfigure(&watchdog);
  esp_task_wdt_add(NULL);

  lastSendOk = millis();
}

void loop() {
  esp_task_wdt_reset();

  if (millis() - lastSendOk > NETWORK_RESTART_MS) {
    Serial.println("Ingen vellykket MQTT-sending pa 90 s. Starter P4 pa nytt.");
    Serial.flush();
    esp_restart();
  }

  maintainNetwork();
  pollRadar();
  sendLd2450();
  readScd41();

  if (millis() - lastSample >= SAMPLE_INTERVAL) {
    lastSample = millis();

    if (millis() - pirStart >= PIR_WARMUP) {
      uint64_t sampledAt = uptimeMs();
      sendBinary("pir01", digitalRead(PIR_PIN), sampledAt);
    }

    if (radarReady) {
      pollRadar();
      sendRadar(uptimeMs());
    }

    readTof();
    readThermal();
    readMicrophone();
  }

  if (mqtt.connected() && millis() - lastStatus >= 30000) {
    lastStatus = millis();

    if (!ldReady) {
      sendError("ld2450", "targets", "startup_failed");
    } else if (!ldLastFrameMs || uptimeMs() - ldLastFrameMs > 5000) {
      sendError("ld2450", "targets", "no_recent_frames");
    }

    if (!radarReady) {
      sendError("radar01", "target", "startup_failed");
    }

    if (!scdReady) {
      sendError("scd01", "environment", "startup_failed");
    }

    if (!tofReady) {
      sendError("tof01", "mm", "startup_failed");
    }

    if (!thermalReady) {
      sendError("mlx01", "degC", "startup_failed");
    }

    if (!microphoneReady) {
      sendError("sound01", "normalized", "startup_failed");
    }
  }

  delay(10);
}
