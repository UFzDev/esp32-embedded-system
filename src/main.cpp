#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <PubSubClient.h>

// ==================== CONFIGURACIÓN DE RED Y MQTT ====================
const char *WIFI_SSID = "POCO X8 PRO";
const char *WIFI_PASS = "12345678a";

const uint16_t MQTT_PORT = 1883;
const uint16_t UDP_DISCOVERY_PORT = 8888;
WiFiUDP udp;
IPAddress g_mqttServerIp;
bool g_serverDiscovered = false;

// IP de respaldo por si el auto-discovery no responde
const char *FALLBACK_MQTT_SERVER = "10.131.205.25";

// Identidad del equipo y temas MQTT
const char *DEVICE_ID = "DIPREMO-001";
const char *MQTT_TOPIC = "dipremo/DIPREMO-001/telemetria";

// Pines I2C del ESP32
const uint8_t PIN_SDA = 21;
const uint8_t PIN_SCL = 22;

// Dirección I2C del ADXL345 (SDO a GND = 0x53)
const uint8_t ADXL_ADDR = 0x53;

// Registros del ADXL345
const uint8_t REG_POWER_CTL   = 0x2D;
const uint8_t REG_BW_RATE     = 0x2C;
const uint8_t REG_DATA_FORMAT = 0x31;
const uint8_t REG_DATAX0      = 0x32;

// ==================== MUESTREO DE ALTA PRECISIÓN (400 Hz) ====================
// Periodo exacto en microsegundos: 1 / 400 Hz = 2500 us
const uint32_t SAMPLE_PERIOD_US = 2500;
const float SAMPLE_RATE_HZ = 1000000.0f / SAMPLE_PERIOD_US; // 400.0 Hz

// BATCHING: 20 muestras acumuladas por ráfaga -> 20 envíos MQTT/segundo
const uint8_t BATCH_SIZE = 20;

struct VibrationData {
  int16_t rawX = 0;
  int16_t rawY = 0;
  int16_t rawZ = 0;
};

VibrationData g_batchBuffer[BATCH_SIZE];
uint8_t g_batchIndex = 0;

// Variables globales de tiempo y diagnóstico (microsegundos)
uint32_t g_nextSampleUs = 0;
uint32_t g_sampleId = 0;
uint32_t g_prevSampleUs = 0;
uint32_t g_bootId = 0;
uint32_t g_i2cErrorCount = 0;

WiFiClient espClient;
PubSubClient mqttClient(espClient);

// Escritura en registros I2C
bool writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(ADXL_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission(true) == 0;
}

// Configuración optimizada del ADXL345 para alta frecuencia
bool configureAdxl345() {
  // 1. Standby
  if (!writeReg(REG_POWER_CTL, 0x00)) return false;

  // 2. ODR = 400 Hz (Registro BW_RATE = 0x0C). Ancho de banda analógico útil = 200 Hz
  if (!writeReg(REG_BW_RATE, 0x0C)) return false;

  // 3. 0x0B = FULL_RES (Bit 3) + Rango +/-16g (Bits 0-1 en 11)
  // Mantiene la sensibilidad exacta de 3.9 mg/LSB hasta +/-156 m/s^2 sin saturación
  if (!writeReg(REG_DATA_FORMAT, 0x0B)) return false;

  // 4. Modo Medición activo
  return writeReg(REG_POWER_CTL, 0x08);
}

// Lectura de los 6 registros de aceleración triaxial (210 us a 400 kHz)
bool readXYZ(int16_t &x, int16_t &y, int16_t &z) {
  Wire.beginTransmission(ADXL_ADDR);
  Wire.write(REG_DATAX0);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  if (Wire.requestFrom((int)ADXL_ADDR, 6, (int)true) != 6) {
    return false;
  }
  uint8_t d[6] = {0};
  for (uint8_t i = 0; i < 6; i++) {
    d[i] = Wire.read();
  }
  x = (int16_t)((d[1] << 8) | d[0]);
  y = (int16_t)((d[3] << 8) | d[2]);
  z = (int16_t)((d[5] << 8) | d[4]);
  return true;
}

// Auto-Discovery UDP local
bool discoverServer() {
  Serial.println("\n[Auto-Discovery] Buscando servidor DIPREMO en la red...");
  udp.begin(UDP_DISCOVERY_PORT);

  for (int attempt = 1; attempt <= 4; attempt++) {
    Serial.printf("[Auto-Discovery] Intento %d/4: Broadcast al puerto %d...\n", attempt, UDP_DISCOVERY_PORT);
    
    udp.beginPacket(IPAddress(255, 255, 255, 255), UDP_DISCOVERY_PORT);
    udp.write((const uint8_t *)"DIPREMO_DISCOVER", 16);
    udp.endPacket();

    uint32_t startWait = millis();
    while (millis() - startWait < 800) {
      int packetSize = udp.parsePacket();
      if (packetSize > 0) {
        char reply[64] = {0};
        int len = udp.read(reply, sizeof(reply) - 1);
        reply[len] = 0;

        if (strstr(reply, "DIPREMO_SERVER_ACK") != NULL) {
          g_mqttServerIp = udp.remoteIP();
          g_serverDiscovered = true;
          Serial.print("[Auto-Discovery] Servidor DIPREMO encontrado en IP: ");
          Serial.println(g_mqttServerIp);
          udp.stop();
          mqttClient.setServer(g_mqttServerIp, MQTT_PORT);
          return true;
        }
      }
      delay(10);
    }
  }

  udp.stop();
  Serial.print("[Auto-Discovery] Sin respuesta. Usando IP respaldo: ");
  Serial.println(FALLBACK_MQTT_SERVER);
  mqttClient.setServer(FALLBACK_MQTT_SERVER, MQTT_PORT);
  return false;
}

void setupWiFi() {
  delay(10);
  Serial.println();
  Serial.print("Conectando a Wi-Fi: ");
  Serial.println(WIFI_SSID);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                       // Cero reposo Wi-Fi (cero latencia de transmisión)
  WiFi.setTxPower(WIFI_POWER_19_5dBm);         // Potencia máxima de RF
  espClient.setNoDelay(true);                 // Desactiva algoritmo de Nagle

  WiFi.begin(WIFI_SSID, WIFI_PASS);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nConectado a Wi-Fi.");
  Serial.print("IP asignada al ESP32: ");
  Serial.println(WiFi.localIP());

  discoverServer();
}

void reconnectMQTT() {
  static uint32_t lastReconnectAttempt = 0;
  uint32_t now = millis();
  
  if (now - lastReconnectAttempt > 3000) {
    lastReconnectAttempt = now;
    
    if (!g_serverDiscovered) {
      discoverServer();
    }

    Serial.print("Conectando a MQTT Broker... ");
    String clientID = "ESP32-DIPREMO-" + String(g_bootId);
    if (mqttClient.connect(clientID.c_str())) {
      Serial.println("Conectado exitosamente.");
    } else {
      Serial.printf("Fallo rc=%d. Reintento en 3s.\n", mqttClient.state());
      g_serverDiscovered = false;
    }
  }
}

float computeDeltaMs() {
  const uint32_t nowUs = micros();
  const float deltaMs = (nowUs - g_prevSampleUs) / 1000.0f;
  g_prevSampleUs = nowUs;
  return deltaMs;
}

// Empaquetado del lote de 20 muestras en JSON comprimido
void buildBatchJson(float deltaMs, char *out, size_t outSize) {
  const float chipTempC = temperatureRead();
  const int32_t rssiDbm = WiFi.RSSI();

  int offset = snprintf(out, outSize,
    "{\"device_id\":\"%s\",\"boot_id\":%lu,\"sample_id\":%lu,\"sample_rate_hz\":%.1f,\"uptime_ms\":%lu,\"delta_ms\":%.3f,\"samples\":[",
    DEVICE_ID,
    (unsigned long)g_bootId,
    (unsigned long)g_sampleId,
    SAMPLE_RATE_HZ,
    (unsigned long)millis(),
    deltaMs);

  for (uint8_t i = 0; i < BATCH_SIZE && offset < (int)outSize; i++) {
    offset += snprintf(out + offset, outSize - offset,
      "{\"x\":%d,\"y\":%d,\"z\":%d}%s",
      g_batchBuffer[i].rawX,
      g_batchBuffer[i].rawY,
      g_batchBuffer[i].rawZ,
      (i == BATCH_SIZE - 1) ? "" : ",");
  }

  snprintf(out + offset, outSize - offset,
    "],\"diag\":{\"temp_c\":%.2f,\"free_heap\":%lu,\"rssi_dbm\":%ld,\"i2c_error_count\":%lu}}",
    chipTempC,
    (unsigned long)ESP.getFreeHeap(),
    (long)rssiDbm,
    (unsigned long)g_i2cErrorCount);
}

void setup() {
  pinMode(PIN_SDA, INPUT_PULLUP);
  pinMode(PIN_SCL, INPUT_PULLUP);
  Wire.begin(PIN_SDA, PIN_SCL);
  
  // I2C Fast-Mode a 400 kHz (Estricto para 400 Hz de muestreo sin bloqueo)
  Wire.setClock(400000);

  Serial.begin(115200);
  delay(1000);
  g_bootId = esp_random();
  
  Serial.println("\n==========================================");
  Serial.println("  DIPREMO - Telemetría 400 Hz Alta Fidelidad ");
  Serial.println("==========================================");
  
  if (!configureAdxl345()) {
    Serial.println("Error critico al configurar ADXL345.");
  } else {
    Serial.println("ADXL345 configurado: +-16g Full-Res, 400 Hz ODR, I2C 400 kHz.");
  }

  setupWiFi();
  
  // Buffer MQTT de 1536 bytes para alojar el lote de 20 muestras con holgura
  mqttClient.setBufferSize(1536);

  g_nextSampleUs = micros();
  g_prevSampleUs = micros();
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    setupWiFi();
  }
  
  if (!mqttClient.connected()) {
    reconnectMQTT();
    return;
  }
  
  mqttClient.loop();

  // Control temporal determinista en microsegundos (400 Hz = 2500 us)
  uint32_t nowUs = micros();
  if ((int32_t)(nowUs - g_nextSampleUs) >= 0) {
    // Si hubo retardo de red imprevisto, resincroniza reloj para evitar ráfagas desfasadas
    if (nowUs - g_nextSampleUs > (SAMPLE_PERIOD_US * 5)) {
      g_nextSampleUs = nowUs;
    }
    g_nextSampleUs += SAMPLE_PERIOD_US;

    VibrationData sample;
    if (!readXYZ(sample.rawX, sample.rawY, sample.rawZ)) {
      g_i2cErrorCount++;
      return;
    }

    g_sampleId++;
    g_batchBuffer[g_batchIndex++] = sample;

    // Al acumular 20 muestras (cada 50 ms), publica el lote completo por MQTT
    if (g_batchIndex >= BATCH_SIZE) {
      const float deltaMs = computeDeltaMs();
      char payload[1536] = {0};
      buildBatchJson(deltaMs, payload, sizeof(payload));
      
      if (!mqttClient.publish(MQTT_TOPIC, payload)) {
        Serial.println("Aviso: Buffer MQTT saturado o paquete descartado.");
      }
      g_batchIndex = 0;
    }
  }
}
