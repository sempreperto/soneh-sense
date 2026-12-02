/*
  SONEH Sense v1 - sensor de presença por Wi-Fi (CSI), firmware próprio
  Placa: Seeed XIAO ESP32-C6 (funciona também em ESP32/S3 com pequenos ajustes)

  Como compilar (Arduino IDE 2.x):
    - Placas: "esp32 by Espressif" versão 3.x
    - Placa: "XIAO_ESP32C6"
    - Tools > USB CDC On Boot: Enabled (para ver o Serial)
    - Biblioteca: PubSubClient (Nick O'Leary)

  Como funciona:
    1. Conecta no Wi-Fi e faz ping no roteador a cada 20 ms (gera tráfego).
    2. Cada resposta do roteador traz o CSI (amplitude de ~52 subportadoras).
    3. Por pacote calcula a "turbulência" = desvio padrão / média das amplitudes.
    4. Calcula a variância móvel da turbulência numa janela de ~1 s.
    5. Nos primeiros 15 s (cozinha VAZIA) aprende o ruído e define o limiar.
    6. Variância > limiar => "motion". Publica no MQTT em JSON:
         {"state":"motion","score":1.85}   (score > 1 = acima do limiar)

  Tópicos MQTT:
    soneh/cozinha/csi/motion   -> eventos de estado (JSON), a cada 500 ms
    soneh/cozinha/csi/status   -> online/offline (retido, com Last Will)
    soneh/cozinha/csi/cmd      -> envie "calibrar" para recalibrar
                                  ou "fator:3.5" para mudar a sensibilidade
*/

#include <WiFi.h>
#include <PubSubClient.h>
#include "esp_wifi.h"
#include "ping/ping_sock.h"
#include "lwip/ip_addr.h"

// ================== CONFIGURAÇÃO ==================
const char* WIFI_SSID = "SEU_WIFI_2G";
const char* WIFI_PASS = "SUA_SENHA_AQUI";

const char* MQTT_HOST = "IP_DO_BROKER_MQTT";
const uint16_t MQTT_PORT = 1883;
const char* MQTT_USER = "";          // deixe "" se o Mosquitto não pede login
const char* MQTT_PASS = "";
const char* MQTT_ID   = "soneh-csi-cozinha";

const char* TOPICO_MOTION = "soneh/cozinha/csi/motion";
const char* TOPICO_STATUS = "soneh/cozinha/csi/status";
const char* TOPICO_CMD    = "soneh/cozinha/csi/cmd";

// Para prender a placa num roteador específico da malha (ex.: o de casa, não o da casa da mãe),
// copie aqui o BSSID que aparece na lista [SCAN] do Serial Monitor. Deixe "" para automático.
const char* BSSID_FIXO = "";         // exemplo: "AA:BB:CC:DD:EE:FF"

#define USAR_ANTENA_EXTERNA 1        // 1 = antena U.FL da XIAO, 0 = antena interna

const uint32_t PING_INTERVALO_MS = 20;   // ~50 pacotes CSI por segundo
const int      JANELA            = 50;   // amostras na variância móvel (~1 s)
const uint32_t CALIBRACAO_MS     = 15000;// tempo de calibração (cozinha vazia!)
float          FATOR_LIMIAR      = 3.0;  // limiar = média + FATOR * desvio (maior = menos sensível)
const float    LIMIAR_MINIMO     = 1e-6; // evita limiar zero
const uint32_t SEGURA_MS         = 2000; // mantém "motion" por no mínimo 2 s
const uint32_t PUBLICA_MS        = 500;  // intervalo de publicação
// ==================================================

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
QueueHandle_t filaCsi;

static uint8_t apMac[6];
static volatile int lenAlvo = 0;
static volatile uint32_t csiTotal = 0;   // diagnóstico: todos os CSI recebidos
static volatile uint32_t csiDoAp = 0;    // diagnóstico: CSI vindos do roteador
static volatile uint32_t csiAceitos = 0; // diagnóstico: CSI usados no cálculo

// buffer circular da turbulência
float buf[JANELA];
int bufIdx = 0, bufCont = 0;

// calibração
bool calibrando = true;
uint32_t inicioCalib = 0;
double calSoma = 0, calSoma2 = 0;
uint32_t calN = 0;
float limiar = 0;

// estado
bool movimento = false;
uint32_t ultimoMovimento = 0;
uint32_t ultimaPublicacao = 0;
float ultimaVariancia = 0;
uint32_t pacotes = 0;

// ---------- callback do CSI (roda na task do Wi-Fi: manter leve) ----------
void csiCallback(void* ctx, wifi_csi_info_t* info) {
  if (!info || !info->buf) return;
  csiTotal++;
  if (memcmp(info->mac, apMac, 6) != 0) return;      // só pacotes do roteador
  csiDoAp++;
  if (info->len < 20) return;

  if (lenAlvo == 0) lenAlvo = info->len;              // usa sempre o mesmo tipo de pacote
  if (info->len != lenAlvo) return;
  csiAceitos++;

  const int8_t* b = info->buf;
  int n = info->len / 2;
  float soma = 0, soma2 = 0;
  int cont = 0;
  for (int i = 0; i < n; i++) {
    float im = b[2 * i];
    float re = b[2 * i + 1];
    float a = sqrtf(re * re + im * im);
    if (a < 1.0f) continue;                           // subportadoras nulas/guarda
    soma += a; soma2 += a * a; cont++;
  }
  if (cont < 10) return;
  float media = soma / cont;
  float var = soma2 / cont - media * media;
  if (var < 0) var = 0;
  float turb = sqrtf(var) / media;                    // normalizado: ignora ganho do AGC
  xQueueSend(filaCsi, &turb, 0);
}

// ---------- configuração do CSI ----------
bool iniciarCsi() {
  wifi_ap_record_t ap;
  if (esp_wifi_sta_get_ap_info(&ap) != ESP_OK) return false;
  memcpy(apMac, ap.bssid, 6);
  lenAlvo = 0;

  wifi_csi_config_t c;
  memset(&c, 0, sizeof(c));
#if CONFIG_IDF_TARGET_ESP32C6 || CONFIG_IDF_TARGET_ESP32C5
  c.enable = 1;
  c.acquire_csi_legacy = 0;
  c.acquire_csi_ht20 = 1;
#else
  c.lltf_en = true;
  c.htltf_en = true;
  c.stbc_htltf2_en = true;
  c.ltf_merge_en = true;
  c.channel_filter_en = false;
  c.manu_scale = false;
#endif

  esp_err_t e1 = esp_wifi_set_csi_config(&c);
  esp_err_t e2 = esp_wifi_set_csi_rx_cb(csiCallback, NULL);
  esp_err_t e3 = esp_wifi_set_csi(true);
  Serial.printf("[CSI] config=%s cb=%s enable=%s\n",
                esp_err_to_name(e1), esp_err_to_name(e2), esp_err_to_name(e3));
  return e1 == ESP_OK && e2 == ESP_OK && e3 == ESP_OK;
}

// ---------- ping contínuo no roteador (gera tráfego para o CSI) ----------
esp_ping_handle_t pingHandle = NULL;
void iniciarPing() {
  esp_ping_config_t cfg = ESP_PING_DEFAULT_CONFIG();
  ipaddr_aton(WiFi.gatewayIP().toString().c_str(), &cfg.target_addr);
  cfg.count = ESP_PING_COUNT_INFINITE;
  cfg.interval_ms = PING_INTERVALO_MS;
  cfg.timeout_ms = 1000;
  cfg.task_stack_size = 4096;
  esp_ping_callbacks_t cbs = {};
  if (esp_ping_new_session(&cfg, &cbs, &pingHandle) == ESP_OK) {
    esp_ping_start(pingHandle);
    Serial.printf("[PING] gateway %s a cada %lu ms\n",
                  WiFi.gatewayIP().toString().c_str(), PING_INTERVALO_MS);
  } else {
    Serial.println("[PING] falhou ao criar sessão");
  }
}

void comecarCalibracao() {
  calibrando = true;
  inicioCalib = millis();
  calSoma = calSoma2 = 0;
  calN = 0;
  movimento = false;
  Serial.println("[CAL] calibrando... deixe a cozinha VAZIA e parada");
}

// ---------- MQTT ----------
void aoReceberMqtt(char* topic, byte* payload, unsigned int len) {
  String msg;
  for (unsigned int i = 0; i < len; i++) msg += (char)payload[i];
  msg.trim();
  if (msg == "calibrar") {
    comecarCalibracao();
  } else if (msg.startsWith("fator:")) {
    float f = msg.substring(6).toFloat();
    if (f > 0.5 && f < 50) {
      // recalcula limiar mantendo a calibração
      double media = calN ? calSoma / calN : 0;
      double desvio = calN ? sqrt(fmax(0.0, calSoma2 / calN - media * media)) : 0;
      FATOR_LIMIAR = f;
      limiar = fmax(LIMIAR_MINIMO, media + FATOR_LIMIAR * desvio);
      Serial.printf("[CMD] fator=%.2f limiar=%.8f\n", FATOR_LIMIAR, limiar);
    }
  }
}

void garantirMqtt() {
  static uint32_t ultimaTentativa = 0;
  if (mqtt.connected() || millis() - ultimaTentativa < 3000) return;
  ultimaTentativa = millis();
  bool ok = strlen(MQTT_USER)
    ? mqtt.connect(MQTT_ID, MQTT_USER, MQTT_PASS, TOPICO_STATUS, 1, true, "offline")
    : mqtt.connect(MQTT_ID, TOPICO_STATUS, 1, true, "offline");
  if (ok) {
    mqtt.publish(TOPICO_STATUS, "online", true);
    mqtt.subscribe(TOPICO_CMD);
    Serial.println("[MQTT] conectado");
  } else {
    Serial.printf("[MQTT] falhou rc=%d\n", mqtt.state());
  }
}

void publicar(float score) {
  if (!mqtt.connected()) return;
  char json[96];
  snprintf(json, sizeof(json), "{\"state\":\"%s\",\"score\":%.3f}",
           movimento ? "motion" : "idle", score);
  mqtt.publish(TOPICO_MOTION, json);
}

// ---------- setup / loop ----------
void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== SONEH Sense v1.1 ===");

#if USAR_ANTENA_EXTERNA
  // XIAO ESP32-C6: GPIO3 LOW liga a chave de RF, GPIO14 HIGH seleciona a antena externa
  pinMode(3, OUTPUT);  digitalWrite(3, LOW);
  delay(100);
  pinMode(14, OUTPUT); digitalWrite(14, HIGH);
#endif

  filaCsi = xQueueCreate(256, sizeof(float));

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);              // sem economia de energia: CSI constante
  // Força Wi-Fi 4 (802.11 b/g/n): com Wi-Fi 6 o roteador responde em formato HE
  // e o CSI HT20 configurado abaixo não é capturado.
  esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
  // Procura em todos os canais e conecta no ponto de acesso com sinal MAIS FORTE
  // (o padrão conecta no primeiro que encontrar, mesmo que seja o mais longe).
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);

  // Lista todos os roteadores com o nosso SSID (útil em rede mesh)
  int n = WiFi.scanNetworks();
  Serial.printf("[SCAN] %d redes encontradas. Pontos de acesso de \"%s\":\n", n, WIFI_SSID);
  for (int i = 0; i < n; i++) {
    if (WiFi.SSID(i) == WIFI_SSID) {
      Serial.printf("[SCAN]   BSSID %s  canal %2ld  RSSI %4ld dBm\n",
                    WiFi.BSSIDstr(i).c_str(), (long)WiFi.channel(i), (long)WiFi.RSSI(i));
    }
  }
  WiFi.scanDelete();

  uint8_t bssid[6];
  unsigned int b[6];
  if (strlen(BSSID_FIXO) == 17 &&
      sscanf(BSSID_FIXO, "%x:%x:%x:%x:%x:%x", &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) == 6) {
    for (int i = 0; i < 6; i++) bssid[i] = (uint8_t)b[i];
    Serial.printf("[WiFi] preso no BSSID %s\n", BSSID_FIXO);
    WiFi.begin(WIFI_SSID, WIFI_PASS, 0, bssid);
  } else {
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  }
  Serial.print("[WiFi] conectando");
  while (WiFi.status() != WL_CONNECTED) { delay(300); Serial.print("."); }
  Serial.printf("\n[WiFi] IP %s canal %d RSSI %d BSSID %s\n",
                WiFi.localIP().toString().c_str(), WiFi.channel(), WiFi.RSSI(),
                WiFi.BSSIDstr().c_str());

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(aoReceberMqtt);

  if (!iniciarCsi()) Serial.println("[CSI] ERRO: CSI não habilitado neste core");
  iniciarPing();
  comecarCalibracao();
}

void loop() {
  // reconexão de Wi-Fi
  if (WiFi.status() != WL_CONNECTED) {
    static uint32_t t = 0;
    if (millis() - t > 5000) { t = millis(); WiFi.reconnect(); }
    delay(50);
    return;
  }

  garantirMqtt();
  mqtt.loop();

  // diagnóstico a cada 2 s: mostra se o CSI está chegando
  static uint32_t ultimoDiag = 0;
  if (millis() - ultimoDiag >= 2000) {
    ultimoDiag = millis();
    Serial.printf("[DIAG] csi_total=%lu csi_do_ap=%lu aceitos=%lu len=%d rssi=%d canal=%d %s\n",
                  (unsigned long)csiTotal, (unsigned long)csiDoAp, (unsigned long)csiAceitos,
                  lenAlvo, WiFi.RSSI(), WiFi.channel(),
                  calibrando ? "(calibrando)" : "");
    csiTotal = csiDoAp = csiAceitos = 0;
  }

  // consome as amostras do CSI
  float turb;
  while (xQueueReceive(filaCsi, &turb, 0) == pdTRUE) {
    pacotes++;
    buf[bufIdx] = turb;
    bufIdx = (bufIdx + 1) % JANELA;
    if (bufCont < JANELA) bufCont++;
    if (bufCont < JANELA) continue;

    float m = 0, m2 = 0;
    for (int i = 0; i < JANELA; i++) { m += buf[i]; m2 += buf[i] * buf[i]; }
    m /= JANELA;
    float v = m2 / JANELA - m * m;
    if (v < 0) v = 0;
    ultimaVariancia = v;

    if (calibrando) {
      calSoma += v; calSoma2 += (double)v * v; calN++;
      if (millis() - inicioCalib >= CALIBRACAO_MS && calN > 50) {
        double media = calSoma / calN;
        double desvio = sqrt(fmax(0.0, calSoma2 / calN - media * media));
        limiar = fmax(LIMIAR_MINIMO, media + FATOR_LIMIAR * desvio);
        calibrando = false;
        Serial.printf("[CAL] pronto: media=%.8f desvio=%.8f limiar=%.8f (%lu amostras)\n",
                      media, desvio, limiar, calN);
      }
      continue;
    }

    if (v > limiar) ultimoMovimento = millis();
  }

  if (calibrando) return;

  bool novo = (millis() - ultimoMovimento) < SEGURA_MS;
  float score = limiar > 0 ? ultimaVariancia / limiar : 0;

  if (novo != movimento) {
    movimento = novo;
    Serial.printf("[ESTADO] %s (score %.2f)\n", movimento ? "MOVIMENTO" : "parado", score);
    publicar(score);
    ultimaPublicacao = millis();
  } else if (millis() - ultimaPublicacao >= PUBLICA_MS) {
    publicar(score);
    ultimaPublicacao = millis();
    // formato compatível com o Serial Plotter da Arduino IDE
    Serial.printf("score:%.3f limiar:1.0 pacotes_s:%lu\n", score, pacotes * 1000 / PUBLICA_MS);
    pacotes = 0;
  }
}
