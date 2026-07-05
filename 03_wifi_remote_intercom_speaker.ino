/*
  03_wifi_remote_intercom_speaker.ino
  -------------------------------------------------------------
  TUJUAN
  Speaker ini bisa di-remote lewat jaringan WiFi (dihandle oleh
  laptop/komputer/server), tapi SETTING koneksi WiFi ke access
  point dilakukan lewat Bluetooth (BLE) -- jadi tidak perlu hardcode
  SSID/password di kode, dan tidak perlu tombol/layar di speaker.

  ALUR:
  1. Saat nyala, device coba konek pakai kredensial WiFi yang
     tersimpan di flash (NVS).
  2. Kalau belum ada / gagal konek -> otomatis masuk mode BLE
     "provisioning": device advertise sebagai "SpeakerAI-Setup".
  3. HP/laptop (lihat index.html - halaman Web Bluetooth companion)
     kirim perintah "SCAN" -> device scan jaringan WiFi sekitar dan
     kirim balik daftar SSID+kekuatan sinyal satu per satu lewat BLE
     notify, supaya web app bisa nampilin sebagai list buat dipilih
     (bukan diketik manual).
  4. User pilih SSID dari list + isi password -> kirim ke device
     lewat BLE characteristic (SSID|PASSWORD).
  5. Device simpan kredensial ke NVS & konek ke WiFi tersebut.
  6. Begitu WiFi konek, device jalanin WebSocket SERVER di port 81.
     Laptop/komputer/server mana pun di jaringan yang sama tinggal
     connect ke ws://speakerai.local:81 (atau pakai IP-nya).
  7. Tekan & tahan tombol BOOT (GPIO9) saat power-on kalau mau
     reset kredensial WiFi dan masuk mode provisioning lagi.

  PROTOKOL WEBSOCKET (per client, bisa lebih dari satu terhubung):
    Client -> Device : teks "LISTEN_START"  -> device mulai kirim
                        audio mic (I2S RX) ke client itu
    Client -> Device : teks "LISTEN_STOP"   -> device berhenti kirim
    Client -> Device : binary frame(s)      -> langsung diputar ke
                        speaker (I2S TX) -- ini yang dipakai untuk
                        "bicara" ke ruangan / play audio apa pun.
    Device -> Client : binary frame(s)      -> audio mic real-time
                        (kalau client itu sedang LISTEN_START)

  CATATAN PENTING (feedback/echo):
  Sketch ini TIDAK punya acoustic echo cancellation (AEC) -- itu
  butuh hardware dgn PSRAM yang tidak dimiliki XIAO ESP32-C6.
  Supaya tidak ada feedback/dengung, atur di sisi APLIKASI/SERVER:
  jangan kirim audio play SEKALIGUS minta LISTEN_START ke ruangan
  yang sama secara bersamaan -- gantian aja (mode "bicara" vs
  mode "dengar"), mirip walkie-talkie. Ini pola half-duplex yang
  paling aman untuk hardware ini.

  LED (GPIO15, di bawah tombol BOOT): kedip cepat (300ms) saat provisioning/
  menyambungkan WiFi, kedip sangat cepat (100ms) kalau gagal konek, kedip
  lambat (1 detik) saat sudah jalan normal.

  ANTENA: firmware ini set otomatis ke antena internal (ceramic bawaan
  board) lewat GPIO3/GPIO14 -- lihat configureInternalAntenna(). Ganti
  digitalWrite(PIN_ANT_SELECT, HIGH) kalau suatu saat mau pakai antena
  eksternal (u.FL) untuk jangkauan WiFi lebih jauh.

  LIBRARY YANG PERLU DI-INSTALL (Library Manager):
    - WebSockets     by Markus Sattler (Links2004/arduinoWebSockets)
    - NimBLE-Arduino by h2zero
      (dipakai gantikan BLE bawaan Bluedroid -- ~50% lebih hemat flash,
       penting karena flash XIAO ESP32-C6 cuma 4MB)
  LIBRARY BAWAAN (tidak perlu install manual):
    - WiFi, ESPmDNS, Preferences, ESP_I2S
*/

#include <WiFi.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <ESP_I2S.h>
#include <WebSocketsServer.h>

#include <NimBLEDevice.h>

// ---------------- PIN I2S (sama seperti wiring table sebelumnya) ----------------
static const int PIN_BCLK = 19; // D8
static const int PIN_WS   = 20; // D9
static const int PIN_DOUT = 18; // D10 -> MAX98357A DIN
static const int PIN_DIN  = 17; // D7  -> INMP441 SD

static const uint32_t SAMPLE_RATE = 16000;
static const int BUF_SAMPLES = 256;
int16_t audioBuffer[BUF_SAMPLES];

I2SClass I2S;

// ---------------- WEBSOCKET SERVER ----------------
WebSocketsServer webSocket(81);
static const uint8_t MAX_WS_CLIENTS = 8;
bool listenClients[MAX_WS_CLIENTS];

// ---------------- WIFI + NVS ----------------
Preferences prefs;
static const char* MDNS_HOST = "speakerai"; // -> http://speakerai.local

// Tombol BOOT bawaan XIAO ESP32-C6 = GPIO9. Tahan LOW saat boot
// untuk paksa masuk mode provisioning ulang.
static const int PIN_PROVISION = 9;

// ---------------- USER LED (persis di bawah tombol BOOT) ----------------
// GPIO15, aktif LOW (LOW = nyala, HIGH = mati). Berkedip cepat = mode
// provisioning/menyambungkan WiFi, berkedip lambat = sudah jalan normal.
static const int PIN_USER_LED = 15;
uint32_t ledIntervalMs = 300; // interval kedip saat ini (ms)
uint32_t lastLedToggle = 0;
bool ledOn = false;

void setLed(bool on) {
  digitalWrite(PIN_USER_LED, on ? LOW : HIGH); // aktif LOW
}

// Panggil ini tiap iterasi loop -- non-blocking, pakai millis() bukan delay()
// supaya tidak ganggu WebSocket/I2S yang harus jalan terus-menerus.
void updateLedBlink() {
  uint32_t now = millis();
  if (now - lastLedToggle >= ledIntervalMs) {
    lastLedToggle = now;
    ledOn = !ledOn;
    setLed(ledOn);
  }
}

// ---------------- ANTENA (RF switch bawaan XIAO ESP32-C6) ----------------
// Board ini punya 2 pilihan antena: ceramic (built-in) atau eksternal (u.FL).
// GPIO3 = enable RF switch, GPIO14 = pilih antena (LOW = internal, HIGH = eksternal).
static const int PIN_ANT_ENABLE = 3;  // WIFI_ENABLE
static const int PIN_ANT_SELECT = 14; // WIFI_ANT_CONFIG

void configureInternalAntenna() {
  pinMode(PIN_ANT_ENABLE, OUTPUT);
  digitalWrite(PIN_ANT_ENABLE, LOW); // aktifkan kontrol RF switch
  delay(50);
  pinMode(PIN_ANT_SELECT, OUTPUT);
  digitalWrite(PIN_ANT_SELECT, LOW); // pakai antena internal (ceramic, bawaan board)
  Serial.println("[RF] Antena internal aktif");
}

// ---------------- BLE PROVISIONING ----------------
#define SERVICE_UUID      "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define WIFI_CHAR_UUID    "6e400002-b5a3-f393-e0a9-e50e24dcca9e" // write: "SSID|PASSWORD"
#define STATUS_CHAR_UUID  "6e400003-b5a3-f393-e0a9-e50e24dcca9e" // notify status
#define SCAN_CHAR_UUID    "6e400004-b5a3-f393-e0a9-e50e24dcca9e" // notify: 1 baris "SSID\tRSSI" per notifikasi, diakhiri "__SCAN_DONE__"
#define CONTROL_CHAR_UUID "6e400005-b5a3-f393-e0a9-e50e24dcca9e" // write: "SCAN" untuk memicu scan WiFi

static const char* BLE_DEVICE_NAME = "SpeakerAI-Setup";

NimBLECharacteristic* statusChar = nullptr;
NimBLECharacteristic* scanChar = nullptr;
volatile bool bleCredsReceived = false;
String pendingSsid, pendingPass;

class WifiCredCallback : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo& connInfo) override {
    String data = c->getValue().c_str();
    int sep = data.indexOf('|');
    if (sep > 0) {
      pendingSsid = data.substring(0, sep);
      pendingPass = data.substring(sep + 1);
      bleCredsReceived = true;
    }
  }
};

void bleNotifyStatus(const String& msg) {
  Serial.println("[BLE STATUS] " + msg);
  if (statusChar) {
    statusChar->setValue(msg.c_str());
    statusChar->notify();
  }
}

// Scan WiFi sekitar, gabungkan SSID duplikat (ambil sinyal terkuat), urutkan
// dari sinyal terkuat, lalu kirim satu-satu lewat notifikasi BLE supaya tidak
// kena batas ukuran paket (MTU) kalau dikirim sekaligus jadi satu payload besar.
void doWifiScan() {
  bleNotifyStatus("SCANNING");
  Serial.println("[WiFi] Scanning jaringan sekitar...");

  WiFi.mode(WIFI_STA); // pastikan radio WiFi aktif sebelum scan
  int n = WiFi.scanNetworks();

  static const int MAX_APS = 30;
  struct WifiAp { String ssid; int32_t rssi; };
  WifiAp aps[MAX_APS];
  int apCount = 0;

  for (int i = 0; i < n && apCount < MAX_APS; i++) {
    String ssid = WiFi.SSID(i);
    if (ssid.length() == 0) continue; // lewati SSID kosong/hidden

    int32_t rssi = WiFi.RSSI(i);
    int existing = -1;
    for (int j = 0; j < apCount; j++) {
      if (aps[j].ssid == ssid) { existing = j; break; }
    }
    if (existing >= 0) {
      if (rssi > aps[existing].rssi) aps[existing].rssi = rssi;
    } else {
      aps[apCount].ssid = ssid;
      aps[apCount].rssi = rssi;
      apCount++;
    }
  }

  // urutkan menurun berdasar RSSI (list kecil, bubble sort cukup)
  for (int i = 0; i < apCount - 1; i++) {
    for (int j = 0; j < apCount - i - 1; j++) {
      if (aps[j].rssi < aps[j + 1].rssi) {
        WifiAp tmp = aps[j];
        aps[j] = aps[j + 1];
        aps[j + 1] = tmp;
      }
    }
  }

  Serial.printf("[WiFi] %d jaringan unik ditemukan\n", apCount);

  if (scanChar) {
    for (int i = 0; i < apCount; i++) {
      String row = aps[i].ssid + "\t" + String(aps[i].rssi);
      scanChar->setValue(row.c_str());
      scanChar->notify();
      delay(30); // beri jeda supaya antrean notifikasi BLE tidak banjir
    }
    scanChar->setValue("__SCAN_DONE__");
    scanChar->notify();
  }

  WiFi.scanDelete();
  bleNotifyStatus("WAITING_CREDENTIALS");
}

class ControlCallback : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo& connInfo) override {
    String cmd = c->getValue().c_str();
    if (cmd == "SCAN") {
      doWifiScan();
    }
  }
};

void startBleProvisioning() {
  NimBLEDevice::init(BLE_DEVICE_NAME);
  NimBLEServer* server = NimBLEDevice::createServer();
  NimBLEService* service = server->createService(SERVICE_UUID);

  NimBLECharacteristic* wifiChar = service->createCharacteristic(
    WIFI_CHAR_UUID,
    NIMBLE_PROPERTY::WRITE
  );
  wifiChar->setCallbacks(new WifiCredCallback());

  NimBLECharacteristic* controlChar = service->createCharacteristic(
    CONTROL_CHAR_UUID,
    NIMBLE_PROPERTY::WRITE
  );
  controlChar->setCallbacks(new ControlCallback());

  // NOTIFY otomatis membuat descriptor 2902 (CCCD) -- tidak perlu BLE2902 manual
  statusChar = service->createCharacteristic(
    STATUS_CHAR_UUID,
    NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
  );

  scanChar = service->createCharacteristic(
    SCAN_CHAR_UUID,
    NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
  );

  service->start();

  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->start();

  bleNotifyStatus("WAITING_CREDENTIALS");
  Serial.println("[BLE] Provisioning aktif sbg \"" + String(BLE_DEVICE_NAME) +
                  "\", menunggu perintah SCAN lalu SSID|PASSWORD...");
}

bool tryConnectWifi(const String& ssid, const String& pass, uint32_t timeoutMs = 15000) {
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid.c_str(), pass.c_str());
  uint32_t start = millis();
  Serial.print("[WiFi] Menyambungkan ke \"" + ssid + "\"");
  while (WiFi.status() != WL_CONNECTED && millis() - start < timeoutMs) {
    updateLedBlink();
    delay(50);
    if ((millis() - start) % 300 < 50) Serial.print(".");
  }
  Serial.println();
  return WiFi.status() == WL_CONNECTED;
}

// ---------------- WEBSOCKET EVENT HANDLER ----------------
void onWsEvent(uint8_t clientId, WStype_t type, uint8_t* payload, size_t length) {
  if (clientId >= MAX_WS_CLIENTS) return;

  switch (type) {
    case WStype_CONNECTED:
      listenClients[clientId] = false;
      Serial.printf("[WS] Client #%u terhubung\n", clientId);
      break;

    case WStype_DISCONNECTED:
      listenClients[clientId] = false;
      Serial.printf("[WS] Client #%u terputus\n", clientId);
      break;

    case WStype_TEXT: {
      String msg;
      msg.reserve(length);
      for (size_t i = 0; i < length; i++) msg += (char)payload[i];

      if (msg == "LISTEN_START") {
        listenClients[clientId] = true;
        Serial.printf("[WS] Client #%u: LISTEN_START\n", clientId);
      } else if (msg == "LISTEN_STOP") {
        listenClients[clientId] = false;
        Serial.printf("[WS] Client #%u: LISTEN_STOP\n", clientId);
      }
      break;
    }

    case WStype_BIN:
      // Audio dari client (perintah "bicara" / play) -> mainkan ke speaker
      I2S.write(payload, length);
      break;

    default:
      break;
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);

  configureInternalAntenna();

  pinMode(PIN_PROVISION, INPUT_PULLUP);

  pinMode(PIN_USER_LED, OUTPUT);
  setLed(false);
  ledIntervalMs = 300; // kedip cepat selama provisioning/menyambungkan

  I2S.setPins(PIN_BCLK, PIN_WS, PIN_DOUT, PIN_DIN);
  if (!I2S.begin(I2S_MODE_STD, SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT,
                 I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT)) {
    Serial.println("[ERROR] I2S.begin() gagal. Cek wiring.");
  }

  prefs.begin("wifi-creds", false);
  String savedSsid = prefs.getString("ssid", "");
  String savedPass = prefs.getString("pass", "");
  bool forceProvision = (digitalRead(PIN_PROVISION) == LOW);

  bool connected = false;
  if (savedSsid.length() > 0 && !forceProvision) {
    connected = tryConnectWifi(savedSsid, savedPass);
  }

  if (!connected) {
    Serial.println("[WiFi] Masuk mode BLE provisioning...");
    startBleProvisioning();

    while (!bleCredsReceived) {
      updateLedBlink();
      delay(50);
    }

    bleNotifyStatus("CONNECTING");
    connected = tryConnectWifi(pendingSsid, pendingPass);

    if (connected) {
      prefs.putString("ssid", pendingSsid);
      prefs.putString("pass", pendingPass);
      bleNotifyStatus("CONNECTED:" + WiFi.localIP().toString());
      delay(500); // beri waktu notifikasi BLE terkirim sebelum dimatikan
    } else {
      bleNotifyStatus("FAILED");
    }

    // BLE tidak dipakai lagi setelah provisioning -- matikan supaya tidak
    // berebut radio 2.4GHz dengan WiFi selama operasi normal.
    NimBLEDevice::deinit(true);
  }

  if (!connected) {
    Serial.println("[ERROR] Gagal konek WiFi. Restart device untuk coba lagi.");
    ledIntervalMs = 100; // kedip cepat = tanda error
    while (true) {
      updateLedBlink();
      delay(20);
    }
  }

  ledIntervalMs = 1000; // kedip lambat = sudah jalan normal
  Serial.println("[OK] WiFi tersambung, IP: " + WiFi.localIP().toString());

  if (MDNS.begin(MDNS_HOST)) {
    MDNS.addService("ws", "tcp", 81);
    Serial.printf("[mDNS] Akses via ws://%s.local:81\n", MDNS_HOST);
  }

  webSocket.begin();
  webSocket.onEvent(onWsEvent);
  Serial.println("[OK] WebSocket server aktif di port 81");
}

void loop() {
  webSocket.loop();
  updateLedBlink();

  // Baca mic terus-menerus, kirim ke client yang sedang LISTEN_START
  size_t bytesRead = I2S.readBytes((char*)audioBuffer, sizeof(audioBuffer));
  if (bytesRead > 0) {
    for (uint8_t i = 0; i < MAX_WS_CLIENTS; i++) {
      if (listenClients[i]) {
        webSocket.sendBIN(i, (uint8_t*)audioBuffer, bytesRead);
      }
    }
  }
}
