/*
  SONEH Sense v2.0 - TRANSMISSOR
  Placa: Seeed XIAO ESP32-C6 (pode ser qualquer uma das suas C6)

  O que faz:
    Conecta no mesmo Wi-Fi (para ficar no mesmo canal do receptor) e envia
    100 pacotes ESP-NOW por segundo. O receptor mede o CSI desses pacotes.
    Coloque esta placa do OUTRO LADO da cozinha, de frente para o receptor.

  Como compilar: igual ao receptor (Arduino IDE 2.x, esp32 by Espressif 3.x,
  placa XIAO_ESP32C6, USB CDC On Boot: Enabled). Não precisa de biblioteca extra.

  Atualização sem cabo (OTA): Tools > Port > "soneh-sense-tx".
*/

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include <ArduinoOTA.h>

// ================== CONFIGURAÇÃO ==================
const char* WIFI_SSID = "SEU_WIFI_2G";
const char* WIFI_PASS = "SUA_SENHA_AQUI";

const char* NOME_REDE = "soneh-sense-tx";
const char* OTA_SENHA = "soneh123";

#define USAR_ANTENA_EXTERNA 0        // 1 = antena U.FL, 0 = antena interna (sem antena externa: deixe 0)

const uint32_t TAXA_HZ = 100;        // pacotes por segundo
// ==================================================

const uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
uint32_t seq = 0, enviados = 0, falhas = 0;

struct __attribute__((packed)) Pacote {
  char magic[5];      // "SONEH"
  uint32_t seq;
};

void configurarTaxa() {
  // Envia em HT20 MCS0 (OFDM). Na taxa padrão do ESP-NOW (1 Mbps, 802.11b)
  // o receptor não consegue medir o CSI.
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0)
  esp_now_rate_config_t rc = {};
  rc.phymode = WIFI_PHY_MODE_HT20;
  rc.rate = WIFI_PHY_RATE_MCS0_LGI;
  rc.ersu = false;
  rc.dcm = false;
  esp_err_t e = esp_now_set_peer_rate_config(BROADCAST, &rc);
#else
  esp_err_t e = esp_wifi_config_espnow_rate(WIFI_IF_STA, WIFI_PHY_RATE_MCS0_LGI);
#endif
  Serial.printf("[TX] taxa HT20 MCS0: %s\n", esp_err_to_name(e));
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== SONEH Sense v2.0 TRANSMISSOR ===");

#if USAR_ANTENA_EXTERNA
  pinMode(3, OUTPUT);  digitalWrite(3, LOW);
  delay(100);
  pinMode(14, OUTPUT); digitalWrite(14, HIGH);
#endif

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("[WiFi] conectando");
  while (WiFi.status() != WL_CONNECTED) { delay(300); Serial.print("."); }
  Serial.printf("\n[WiFi] IP %s canal %d RSSI %d\n",
                WiFi.localIP().toString().c_str(), WiFi.channel(), WiFi.RSSI());

  if (esp_now_init() != ESP_OK) {
    Serial.println("[TX] ERRO ao iniciar ESP-NOW");
    return;
  }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST, 6);
  peer.channel = 0;                 // canal atual (o mesmo do roteador)
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  Serial.printf("[TX] peer broadcast: %s\n", esp_err_to_name(esp_now_add_peer(&peer)));
  configurarTaxa();

  ArduinoOTA.setHostname(NOME_REDE);
  ArduinoOTA.setPassword(OTA_SENHA);
  ArduinoOTA.begin();

  Serial.printf("[TX] enviando %lu pacotes/s no canal %d. MAC deste transmissor: %s\n",
                (unsigned long)TAXA_HZ, WiFi.channel(), WiFi.macAddress().c_str());
}

void loop() {
  ArduinoOTA.handle();

  if (WiFi.status() != WL_CONNECTED) {
    static uint32_t t = 0;
    if (millis() - t > 5000) { t = millis(); WiFi.reconnect(); }
    delay(50);
    return;
  }

  static uint32_t proximo = 0;
  uint32_t agora = millis();
  if ((int32_t)(agora - proximo) >= 0) {
    proximo = agora + 1000 / TAXA_HZ;
    Pacote p;
    memcpy(p.magic, "SONEH", 5);
    p.seq = seq++;
    if (esp_now_send(BROADCAST, (uint8_t*)&p, sizeof(p)) == ESP_OK) enviados++;
    else falhas++;
  }

  static uint32_t ultimoLog = 0;
  if (agora - ultimoLog >= 5000) {
    ultimoLog = agora;
    Serial.printf("[TX] enviados=%lu falhas=%lu (últimos 5 s) canal=%d rssi=%d\n",
                  (unsigned long)enviados, (unsigned long)falhas, WiFi.channel(), WiFi.RSSI());
    enviados = falhas = 0;
  }
}
