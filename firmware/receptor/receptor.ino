/*
  SONEH Sense v2.0 - RECEPTOR - sensor de presença por Wi-Fi (CSI), firmware próprio

  Novidade da v2.0: MODO PARCEIRO
    Em vez de medir o sinal do roteador (que fica longe, no andar de cima, e por isso
    "enxerga" movimento no caminho todo até ele), o receptor mede o sinal de uma segunda
    placa, o TRANSMISSOR (sketch soneh_sense_tx), colocada do outro lado da cozinha.
    A área sensível passa a ser só a linha entre as duas placas.
    O receptor descobre o transmissor sozinho; não precisa configurar MAC.
    MODO_PARCEIRO 0 volta ao modo antigo (roteador).
  Placa: Seeed XIAO ESP32-C6

  Novidade da v1.2: PAINEL NO CELULAR
    Abra no navegador do celular (mesma rede Wi-Fi):
      http://<IP da placa>/        (o IP aparece no Serial e no tópico MQTT .../ip)
      http://soneh-sense.local/    (funciona no iPhone e no PC; no Android, use o IP)
    O painel mostra o score ao vivo, o estado, o sinal e tem os botões
    "Calibrar" (com contagem regressiva para você sair da cozinha) e o ajuste de sensibilidade.
    A sensibilidade escolhida fica salva na placa.

  Atualização sem cabo (OTA): com a placa ligada na cozinha, no Arduino IDE
    Tools > Port > "soneh-sense" (porta de rede). Senha: OTA_SENHA abaixo.

  Como compilar (Arduino IDE 2.x):
    - Placas: "esp32 by Espressif Systems" 3.x  |  Placa: XIAO_ESP32C6
    - Tools > USB CDC On Boot: Enabled
    - Biblioteca: PubSubClient (Nick O'Leary)

  Tópicos MQTT:
    soneh/cozinha/csi/motion   -> {"state":"motion|idle","score":1.85} a cada 500 ms
    soneh/cozinha/csi/status   -> online/offline (retido)
    soneh/cozinha/csi/ip       -> IP da placa (retido)
    soneh/cozinha/csi/cmd      -> "calibrar" ou "fator:3.5"
*/

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <PubSubClient.h>
#include "esp_wifi.h"
#include "ping/ping_sock.h"
#include "lwip/ip_addr.h"
#include <esp_now.h>

// ================== CONFIGURAÇÃO ==================
const char* WIFI_SSID = "SEU_WIFI_2G";
const char* WIFI_PASS = "SUA_SENHA_AQUI";

// Para prender a placa num roteador específico da malha, copie aqui o BSSID
// que aparece na lista [SCAN] do Serial Monitor. Deixe "" para automático.
const char* BSSID_FIXO = "";         // exemplo: "AA:BB:CC:DD:EE:FF"

const char* MQTT_HOST = "IP_DO_BROKER_MQTT";
const uint16_t MQTT_PORT = 1883;
const char* MQTT_USER = "";          // deixe "" se o Mosquitto não pede login
const char* MQTT_PASS = "";
const char* MQTT_ID   = "soneh-csi-cozinha";

const char* TOPICO_MOTION = "soneh/cozinha/csi/motion";
const char* TOPICO_STATUS = "soneh/cozinha/csi/status";
const char* TOPICO_IP     = "soneh/cozinha/csi/ip";
const char* TOPICO_CMD    = "soneh/cozinha/csi/cmd";

const char* NOME_REDE = "soneh-sense";   // soneh-sense.local e nome do OTA
const char* OTA_SENHA = "soneh123";      // troque se quiser

#define USAR_ANTENA_EXTERNA 1        // 1 = antena U.FL da XIAO, 0 = antena interna

#define MODO_PARCEIRO 1              // 1 = mede o sinal da placa transmissora | 0 = mede o roteador
#define USAR_PROMISCUO 0             // mude para 1 só se o [DIAG] mostrar csi_do_alvo=0 com o TX ligado

const uint32_t PING_INTERVALO_MS = 20;   // ~50 pacotes CSI por segundo
const int      JANELA            = 50;   // amostras na variância móvel (~1 s)
const uint32_t CALIBRACAO_MS     = 15000;// tempo de calibração (cozinha vazia!)
const float    FATOR_PADRAO      = 3.0;  // limiar = média + FATOR * desvio (maior = menos sensível)
const float    LIMIAR_MINIMO     = 1e-6; // evita limiar zero
const uint32_t SEGURA_MS         = 2000; // mantém "motion" por no mínimo 2 s
const uint32_t PUBLICA_MS        = 500;  // intervalo de publicação
// ==================================================

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
WebServer web(80);
Preferences prefs;
QueueHandle_t filaCsi;

float FATOR_LIMIAR = FATOR_PADRAO;

static uint8_t apMac[6];
static uint8_t txMac[6];
static volatile bool txConhecido = false;
static volatile uint32_t ultimoTxMs = 0;
static volatile int lenAlvo = 0;
static volatile uint32_t csiTotal = 0;
static volatile uint32_t csiDoAp = 0;   // CSI vindos do alvo (roteador ou transmissor)
static volatile uint32_t csiAceitos = 0;
uint32_t pacotesPorSeg = 0;

// buffer circular da turbulência
float buf[JANELA];
int bufIdx = 0, bufCont = 0;

// calibração
bool calibrando = true;
uint32_t inicioCalib = 0;
double calSoma = 0, calSoma2 = 0;
uint32_t calN = 0;
double calMedia = 0, calDesvio = 0;
float limiar = 0;
uint32_t calibAgendadaPara = 0;     // 0 = nenhuma contagem regressiva

// estado
bool movimento = false;
uint32_t ultimoMovimento = 0;
uint32_t ultimaPublicacao = 0;
float ultimaVariancia = 0;
float ultimoScore = 0;
uint32_t pacotes = 0;
uint32_t eventosMovimento = 0;

// ---------- callback do CSI (roda na task do Wi-Fi: manter leve) ----------
void csiCallback(void* ctx, wifi_csi_info_t* info) {
  if (!info || !info->buf) return;
  csiTotal++;
#if MODO_PARCEIRO
  if (!txConhecido || memcmp(info->mac, txMac, 6) != 0) return;   // só pacotes do transmissor
#else
  if (memcmp(info->mac, apMac, 6) != 0) return;      // só pacotes do roteador
#endif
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

// ---------- ESP-NOW: descobre o transmissor ----------
void aoReceberEspNow(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (len >= 5 && memcmp(data, "SONEH", 5) == 0) {
    if (!txConhecido) {
      memcpy(txMac, info->src_addr, 6);
      txConhecido = true;
      Serial.printf("[TX] transmissor encontrado: %02X:%02X:%02X:%02X:%02X:%02X\n",
                    txMac[0], txMac[1], txMac[2], txMac[3], txMac[4], txMac[5]);
    }
    if (memcmp(info->src_addr, txMac, 6) == 0) ultimoTxMs = millis();
  }
}

void iniciarEspNow() {
  esp_err_t e = esp_now_init();
  if (e == ESP_OK) e = esp_now_register_recv_cb(aoReceberEspNow);
  Serial.printf("[TX] ESP-NOW %s, aguardando o transmissor no canal %d...\n",
                esp_err_to_name(e), WiFi.channel());
#if USAR_PROMISCUO
  esp_wifi_set_promiscuous(true);
#endif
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

// ---------- ping contínuo no gateway (gera tráfego para o CSI) ----------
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
                  WiFi.gatewayIP().toString().c_str(), (unsigned long)PING_INTERVALO_MS);
  } else {
    Serial.println("[PING] falhou ao criar sessão");
  }
}

// ---------- calibração ----------
void comecarCalibracao() {
  calibrando = true;
  calibAgendadaPara = 0;
  inicioCalib = millis();
  calSoma = calSoma2 = 0;
  calN = 0;
  movimento = false;
  Serial.println("[CAL] calibrando... deixe a cozinha VAZIA e parada");
}

void recalcularLimiar() {
  limiar = fmax(LIMIAR_MINIMO, calMedia + FATOR_LIMIAR * calDesvio);
}

void definirFator(float f) {
  if (f < 0.5 || f > 50) return;
  FATOR_LIMIAR = f;
  prefs.putFloat("fator", f);
  if (calN) recalcularLimiar();
  Serial.printf("[CFG] fator=%.2f limiar=%.8f\n", FATOR_LIMIAR, limiar);
}

// ---------- MQTT ----------
void aoReceberMqtt(char* topic, byte* payload, unsigned int len) {
  String msg;
  for (unsigned int i = 0; i < len; i++) msg += (char)payload[i];
  msg.trim();
  if (msg == "calibrar") comecarCalibracao();
  else if (msg.startsWith("fator:")) definirFator(msg.substring(6).toFloat());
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
    mqtt.publish(TOPICO_IP, WiFi.localIP().toString().c_str(), true);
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

// ---------- painel web (celular) ----------
const char PAGINA[] PROGMEM = R"HTML(<!doctype html>
<html lang="pt-BR"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>SONEH Sense</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#0B1220;color:#E6EDF7;font-family:system-ui,sans-serif}
main{max-width:520px;margin:0 auto;padding:16px;display:flex;flex-direction:column;gap:14px}
h1{margin:4px 0;font-size:22px}h1 span{color:#3DDC97}
.card{background:#121B2E;border:1px solid #22314C;border-radius:16px;padding:16px}
#estado{font-size:34px;font-weight:700;text-align:center;padding:22px;border-radius:16px;background:#1A2438;transition:.2s}
#estado.mov{background:#3DDC97;color:#0B1220}
#estado.cal{background:#5AA9FF;color:#0B1220;font-size:24px}
.lin{display:flex;justify-content:space-between;color:#B6C4D9;font-size:15px;margin:4px 0}
.lin b{color:#E6EDF7}
canvas{width:100%;height:160px;display:block}
button{width:100%;min-height:52px;border:0;border-radius:12px;font-size:17px;font-weight:600;background:#3DDC97;color:#0B1220}
button.s{background:#22314C;color:#E6EDF7}
input[type=range]{width:100%;height:36px}
#log{font-size:14px;color:#B6C4D9;max-height:180px;overflow:auto}
small{color:#9FB0C8}
</style></head><body><main>
<h1>SONEH <span>Sense</span></h1>
<div id="estado">…</div>
<div class="card"><canvas id="g" width="480" height="160"></canvas>
<small>Linha tracejada = limiar. Acima dela é movimento.</small></div>
<div class="card">
<div class="lin">Score<b id="score">-</b></div>
<div class="lin">Sinal (RSSI)<b id="rssi">-</b></div>
<div class="lin">Pacotes CSI/s<b id="pps">-</b></div>
<div class="lin">Canal<b id="canal">-</b></div>
<div class="lin">Transmissor<b id="tx">-</b></div>
<div class="lin">Movimentos detectados<b id="ev">-</b></div>
</div>
<div class="card" style="display:flex;flex-direction:column;gap:10px">
<button id="bcal">Calibrar (10 s para sair)</button>
<button id="bagora" class="s">Calibrar agora</button>
<small>Na calibração a cozinha precisa estar vazia e parada por 15 s.</small>
</div>
<div class="card">
<div class="lin">Sensibilidade<b id="fv">-</b></div>
<input type="range" id="fator" min="1" max="10" step="0.5">
<small>Para a esquerda = mais sensível. Para a direita = menos disparos falsos.</small>
</div>
<div class="card"><div class="lin">Eventos</div><div id="log"></div></div>
</main><script>
const $=id=>document.getElementById(id);const hist=[];let ultimo=null,arrastando=false;
function log(t){const d=new Date().toLocaleTimeString();$('log').insertAdjacentHTML('afterbegin','<div>'+d+' — '+t+'</div>')}
function desenha(){const c=$('g'),x=c.getContext('2d'),W=c.width,H=c.height,M=3;
x.clearRect(0,0,W,H);const y=v=>H-Math.min(v,M)/M*(H-8)-4;
x.setLineDash([6,6]);x.strokeStyle='#9FB0C8';x.beginPath();x.moveTo(0,y(1));x.lineTo(W,y(1));x.stroke();x.setLineDash([]);
x.strokeStyle='#3DDC97';x.lineWidth=2;x.beginPath();hist.forEach((v,i)=>{const px=i*W/119;i?x.lineTo(px,y(v)):x.moveTo(px,y(v))});x.stroke()}
async function atualiza(){try{const r=await fetch('/status');const s=await r.json();
const e=$('estado');
if(s.contagem>0){e.className='cal';e.textContent='Saia da cozinha: '+s.contagem+' s'}
else if(s.calibrando){e.className='cal';e.textContent='Calibrando… '+s.cal_restante+' s'}
else{e.className=s.movimento?'mov':'';e.textContent=s.movimento?'MOVIMENTO':'Parado'}
const est=s.contagem>0?'contagem':s.calibrando?'cal':s.movimento?'mov':'parado';
if(est!==ultimo){if(est==='mov')log('movimento detectado');else if(est==='parado'&&ultimo==='mov')log('parado');else if(est==='parado'&&ultimo==='cal')log('calibração concluída');else if(est==='cal')log('calibrando');ultimo=est}
$('score').textContent=s.score.toFixed(3);$('rssi').textContent=s.rssi+' dBm';$('pps').textContent=s.pps;
$('canal').textContent=s.canal;$('tx').textContent=s.modo==='parceiro'?(s.tx?'conectado':'aguardando…'):'roteador';$('ev').textContent=s.eventos;
if(!arrastando){$('fator').value=s.fator;$('fv').textContent=s.fator.toFixed(1)}
if(!s.calibrando&&!(s.contagem>0)){hist.push(s.score);if(hist.length>120)hist.shift();desenha()}
}catch(e){$('estado').textContent='Sem conexão com a placa'}}
$('bcal').onclick=()=>{fetch('/calibrar?atraso=10');log('calibração agendada')};
$('bagora').onclick=()=>{fetch('/calibrar?atraso=0')};
$('fator').oninput=e=>{arrastando=true;$('fv').textContent=(+e.target.value).toFixed(1)};
$('fator').onchange=e=>{fetch('/fator?v='+e.target.value).then(()=>{arrastando=false});log('sensibilidade '+e.target.value)};
setInterval(atualiza,500);atualiza();
</script></body></html>)HTML";

void rotaStatus() {
  uint32_t agora = millis();
  int contagem = 0;
  if (calibAgendadaPara && (int32_t)(calibAgendadaPara - agora) > 0)
    contagem = (calibAgendadaPara - agora + 999) / 1000;
  int calRestante = 0;
  if (calibrando) {
    int32_t r = (int32_t)(inicioCalib + CALIBRACAO_MS - agora);
    calRestante = r > 0 ? (r + 999) / 1000 : 0;
  }
  char json[400];
  snprintf(json, sizeof(json),
    "{\"movimento\":%s,\"calibrando\":%s,\"contagem\":%d,\"cal_restante\":%d,"
    "\"score\":%.4f,\"fator\":%.2f,\"rssi\":%d,\"canal\":%d,\"pps\":%lu,"
    "\"eventos\":%lu,\"uptime_s\":%lu,\"modo\":\"%s\",\"tx\":%s}",
    movimento ? "true" : "false", calibrando ? "true" : "false", contagem, calRestante,
    ultimoScore, FATOR_LIMIAR, WiFi.RSSI(), WiFi.channel(), (unsigned long)pacotesPorSeg,
    (unsigned long)eventosMovimento, (unsigned long)(agora / 1000),
    MODO_PARCEIRO ? "parceiro" : "roteador",
    (txConhecido && agora - ultimoTxMs < 3000) ? "true" : "false");
  web.send(200, "application/json", json);
}

void rotaCalibrar() {
  int atraso = web.hasArg("atraso") ? web.arg("atraso").toInt() : 10;
  if (atraso < 0) atraso = 0;
  if (atraso > 120) atraso = 120;
  if (atraso == 0) comecarCalibracao();
  else {
    calibAgendadaPara = millis() + atraso * 1000UL;
    if (calibAgendadaPara == 0) calibAgendadaPara = 1;
    Serial.printf("[CAL] agendada para daqui a %d s\n", atraso);
  }
  web.send(200, "text/plain", "ok");
}

void rotaFator() {
  if (web.hasArg("v")) definirFator(web.arg("v").toFloat());
  web.send(200, "text/plain", "ok");
}

void iniciarWeb() {
  web.on("/", []() { web.send_P(200, "text/html; charset=utf-8", PAGINA); });
  web.on("/status", rotaStatus);
  web.on("/calibrar", rotaCalibrar);
  web.on("/fator", rotaFator);
  web.begin();
  if (MDNS.begin(NOME_REDE)) MDNS.addService("http", "tcp", 80);
  Serial.printf("[WEB] painel em http://%s/  ou  http://%s.local/\n",
                WiFi.localIP().toString().c_str(), NOME_REDE);
}

void iniciarOta() {
  ArduinoOTA.setHostname(NOME_REDE);
  ArduinoOTA.setPassword(OTA_SENHA);
  ArduinoOTA.onStart([]() { if (pingHandle) esp_ping_stop(pingHandle); esp_wifi_set_csi(false); });
  ArduinoOTA.begin();
}

// ---------- setup / loop ----------
void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== SONEH Sense v2.0 RECEPTOR ===");

#if USAR_ANTENA_EXTERNA
  // XIAO ESP32-C6: GPIO3 LOW liga a chave de RF, GPIO14 HIGH seleciona a antena externa
  pinMode(3, OUTPUT);  digitalWrite(3, LOW);
  delay(100);
  pinMode(14, OUTPUT); digitalWrite(14, HIGH);
#endif

  prefs.begin("sense", false);
  FATOR_LIMIAR = prefs.getFloat("fator", FATOR_PADRAO);

  filaCsi = xQueueCreate(256, sizeof(float));

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  // Força Wi-Fi 4 (b/g/n): com Wi-Fi 6 o CSI HT20 não é capturado
  esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
  // Conecta no ponto de acesso com sinal MAIS FORTE (importante em rede mesh)
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);

  int n = WiFi.scanNetworks();
  int32_t canalFixo = 0;
  Serial.printf("[SCAN] %d redes encontradas. Pontos de acesso de \"%s\":\n", n, WIFI_SSID);
  for (int i = 0; i < n; i++) {
    if (WiFi.SSID(i) == WIFI_SSID) {
      Serial.printf("[SCAN]   BSSID %s  canal %2ld  RSSI %4ld dBm\n",
                    WiFi.BSSIDstr(i).c_str(), (long)WiFi.channel(i), (long)WiFi.RSSI(i));
      if (WiFi.BSSIDstr(i).equalsIgnoreCase(BSSID_FIXO)) canalFixo = WiFi.channel(i);
    }
  }
  WiFi.scanDelete();

  uint8_t bssid[6];
  unsigned int b[6];
  bool fixo = strlen(BSSID_FIXO) == 17 && canalFixo > 0 &&
      sscanf(BSSID_FIXO, "%x:%x:%x:%x:%x:%x", &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) == 6;
  if (fixo) {
    for (int i = 0; i < 6; i++) bssid[i] = (uint8_t)b[i];
    Serial.printf("[WiFi] preso no BSSID %s (canal %ld)\n", BSSID_FIXO, (long)canalFixo);
    WiFi.begin(WIFI_SSID, WIFI_PASS, canalFixo, bssid);
  } else {
    if (strlen(BSSID_FIXO)) Serial.println("[WiFi] BSSID fixo não encontrado no scan, usando automático");
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  }
  Serial.print("[WiFi] conectando");
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED) {
    delay(300); Serial.print(".");
    if (fixo && millis() - t0 > 20000) {          // não conectou no fixo: cai para automático
      Serial.println("\n[WiFi] BSSID fixo não aceitou a conexão, tentando automático");
      fixo = false;
      WiFi.disconnect();
      delay(200);
      WiFi.begin(WIFI_SSID, WIFI_PASS);
      t0 = millis();
    }
  }
  Serial.printf("\n[WiFi] IP %s canal %d RSSI %d BSSID %s\n",
                WiFi.localIP().toString().c_str(), WiFi.channel(), WiFi.RSSI(),
                WiFi.BSSIDstr().c_str());

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(aoReceberMqtt);

  iniciarWeb();
  iniciarOta();
  if (!iniciarCsi()) Serial.println("[CSI] ERRO: CSI não habilitado neste core");
#if MODO_PARCEIRO
  iniciarEspNow();
#else
  iniciarPing();
#endif
  comecarCalibracao();
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    static uint32_t t = 0;
    if (millis() - t > 5000) { t = millis(); WiFi.reconnect(); }
    delay(50);
    return;
  }

  web.handleClient();
  ArduinoOTA.handle();
  garantirMqtt();
  mqtt.loop();

  // contagem regressiva da calibração pedida pelo celular
  if (calibAgendadaPara && (int32_t)(millis() - calibAgendadaPara) >= 0) comecarCalibracao();

  // diagnóstico a cada 2 s
  static uint32_t ultimoDiag = 0;
  if (millis() - ultimoDiag >= 2000) {
    ultimoDiag = millis();
    pacotesPorSeg = csiAceitos / 2;
    Serial.printf("[DIAG] csi_total=%lu csi_do_alvo=%lu aceitos=%lu len=%d rssi=%d canal=%d %s\n",
                  (unsigned long)csiTotal, (unsigned long)csiDoAp, (unsigned long)csiAceitos,
                  lenAlvo, WiFi.RSSI(), WiFi.channel(), calibrando ? "(calibrando)" : "");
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
        calMedia = calSoma / calN;
        calDesvio = sqrt(fmax(0.0, calSoma2 / calN - calMedia * calMedia));
        recalcularLimiar();
        calibrando = false;
        Serial.printf("[CAL] pronto: media=%.8f desvio=%.8f limiar=%.8f fator=%.1f (%lu amostras)\n",
                      calMedia, calDesvio, limiar, FATOR_LIMIAR, (unsigned long)calN);
      }
      continue;
    }

    if (v > limiar) ultimoMovimento = millis();
  }

  if (calibrando) return;

  bool novo = (millis() - ultimoMovimento) < SEGURA_MS;
  ultimoScore = limiar > 0 ? ultimaVariancia / limiar : 0;

  if (novo != movimento) {
    movimento = novo;
    if (movimento) eventosMovimento++;
    Serial.printf("[ESTADO] %s (score %.2f)\n", movimento ? "MOVIMENTO" : "parado", ultimoScore);
    publicar(ultimoScore);
    ultimaPublicacao = millis();
  } else if (millis() - ultimaPublicacao >= PUBLICA_MS) {
    publicar(ultimoScore);
    ultimaPublicacao = millis();
    Serial.printf("score:%.3f limiar:1.0 pacotes_s:%lu\n", ultimoScore,
                  (unsigned long)(pacotes * 1000 / PUBLICA_MS));
    pacotes = 0;
  }
}
