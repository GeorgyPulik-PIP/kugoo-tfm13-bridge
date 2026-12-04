/*
 * ESP32-C3: BLE-клиент к VESC ("VESC BLE UART", Nordic UART Service)
 * -> сырые пакеты VESC в UART для STM32.
 *
 * Пины (ESP32-C3):
 *   UART1 TX = GPIO20 -> PC7 (STM32 USART6_RX)
 *   UART1 RX = GPIO21 <- PC6 (STM32 USART6_TX, не обязателен)
 *   115200 8N1, GND общий.
 *
 * Опрос VESC: COMM_GET_VALUES (0x04) 20 раз в секунду,
 * пакет [0x02][len=1][0x04][crc_hi][crc_lo][0x03].
 * Ответ VESC пересылается в UART как есть (STM32 парсит сам).
 */

#include <Arduino.h>
#include <NimBLEDevice.h>

#define UART_TX_PIN 20
#define UART_RX_PIN 21

#define NUS_SVC_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_RX_UUID  "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_TX_UUID  "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

static NimBLERemoteCharacteristic *s_rxChr = nullptr;
static NimBLERemoteCharacteristic *s_txChr = nullptr;
static NimBLEClient *s_client = nullptr;
static volatile bool connected = false;
static uint32_t rxBytes = 0;
static uint32_t txReq = 0;

static uint16_t crc16(const uint8_t *data, size_t len) {
  uint16_t crc = 0;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)((uint16_t)data[i] << 8);
    for (int j = 0; j < 8; j++) {
      if (crc & 0x8000) crc = (uint16_t)((crc << 1) ^ 0x1021);
      else crc <<= 1;
    }
  }
  return crc;
}

static void notifyCallback(NimBLERemoteCharacteristic *p, uint8_t *data,
                           size_t len, bool isNotify) {
  (void)p;
  (void)isNotify;
  if (len == 0) return;
  rxBytes += len;
  Serial1.write(data, len);          /* VESC -> STM32 */
  Serial1.flush();
}

class ClientCallbacks : public NimBLEClientCallbacks {
  void onConnect(NimBLEClient *client) override {
    (void)client;
    connected = true;
    Serial.println("C3BR: CONNECTED");
  }
  void onDisconnect(NimBLEClient *client, int reason) override {
    (void)client;
    connected = false;
    Serial.printf("C3BR: DISCONNECT reason=%d\n", reason);
  }
};

static bool setupService(NimBLEClient *client) {
  NimBLERemoteService *svc = client->getService(NUS_SVC_UUID);
  if (!svc) { Serial.println("C3BR: no NUS service"); return false; }
  s_txChr = svc->getCharacteristic(NUS_TX_UUID);
  s_rxChr = svc->getCharacteristic(NUS_RX_UUID);
  if (!s_txChr || !s_rxChr) { Serial.println("C3BR: no NUS chars"); return false; }
  if (!s_txChr->canNotify()) { Serial.println("C3BR: TX not notifiable"); return false; }
  if (!s_txChr->subscribe(true, notifyCallback, false)) {
    Serial.println("C3BR: subscribe FAILED");
    return false;
  }
  Serial.println("C3BR: subscribed to TX");
  return true;
}

static bool tryConnect(const char *mac, uint8_t addrType) {
  Serial.printf("C3BR: connect %s type=%d\n", mac, addrType);
  NimBLEClient *client = NimBLEDevice::createClient();
  client->setClientCallbacks(new ClientCallbacks(), false);
  client->setConnectTimeout(8);
  NimBLEAddress addr(std::string(mac), (uint8_t)addrType);
  if (!client->connect(addr)) {
    Serial.println("C3BR: connect failed");
    NimBLEDevice::deleteClient(client);
    return false;
  }
  if (setupService(client)) {
    s_client = client;
    return true;
  }
  NimBLEDevice::deleteClient(client);
  s_client = nullptr;
  return false;
}

static bool scanAndConnect(void) {
  Serial.println("C3BR: scanning");
  NimBLEScan *scan = NimBLEDevice::getScan();
  scan->setActiveScan(true);
  scan->setInterval(97);
  scan->setWindow(67);
  scan->start(3, false);
  scan->stop();

  NimBLEScanResults results = scan->getResults();
  int best = -1000;
  NimBLEAddress bestAddr;
  bool found = false;

  for (int i = 0; i < results.getCount(); i++) {
    const NimBLEAdvertisedDevice *dev = results.getDevice(i);
    if (!dev) continue;
    String name = dev->getName().c_str();
    bool isVesc = dev->isAdvertisingService(NimBLEUUID(NUS_SVC_UUID)) ||
                  name.indexOf("VESC") >= 0 || name.indexOf("vesc") >= 0;
    Serial.printf("C3BR: see '%s' rssi=%d vesc=%d\n", name.c_str(), dev->getRSSI(), isVesc ? 1 : 0);
    if (!isVesc) continue;
    if (dev->getRSSI() > best) {
      best = dev->getRSSI();
      bestAddr = dev->getAddress();
      found = true;
    }
  }
  if (!found) return false;

  NimBLEClient *client = NimBLEDevice::createClient();
  client->setClientCallbacks(new ClientCallbacks(), false);
  client->setConnectTimeout(8);
  if (!client->connect(bestAddr)) {
    Serial.println("C3BR: connect failed");
    NimBLEDevice::deleteClient(client);
    return false;
  }
  if (setupService(client)) {
    s_client = client;
    return true;
  }
  NimBLEDevice::deleteClient(client);
  return false;
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(115200, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
  delay(200);
  Serial.println();
  Serial.println("C3BR: TFM13 VESC bridge start");

  NimBLEDevice::init("TFM13 Bridge");
  NimBLEDevice::setMTU(23);
}

void loop() {
  static uint32_t lastTry = 0;
  static uint32_t lastPoll = 0;
  static uint32_t lastStat = 0;
  static int phase = 0;

  if (!connected) {
    uint32_t now = millis();
    if (now - lastTry > 1500) {
      lastTry = now;
      if (phase == 0) tryConnect("F4:23:50:84:11:0D", BLE_ADDR_RANDOM);
      else if (phase == 1) tryConnect("F4:23:50:84:11:0D", BLE_ADDR_PUBLIC);
      else scanAndConnect();
      phase = (phase + 1) % 3;
    }
    delay(20);
    return;
  }

  /* опрос VESC 20 Гц */
  uint32_t now = millis();
  if (s_rxChr && now - lastPoll > 50) {
    lastPoll = now;
    uint8_t payload = 0x04;                 /* COMM_GET_VALUES */
    uint16_t crc = crc16(&payload, 1);
    uint8_t pkt[6] = { 0x02, 0x01, 0x04, (uint8_t)(crc >> 8), (uint8_t)(crc & 0xFF), 0x03 };
    s_rxChr->writeValue(pkt, sizeof(pkt), false);
    txReq++;
  }

  if (now - lastStat > 2000) {
    lastStat = now;
    Serial.printf("C3BR: tx=%lu rx=%lu\n", (unsigned long)txReq, (unsigned long)rxBytes);
  }
  delay(5);
}
