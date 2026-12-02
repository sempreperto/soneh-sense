# SONEH Sense

**Presença sem câmera. Só com Wi-Fi.**

Sensor de presença brasileiro que detecta movimento pela variação do sinal Wi-Fi (CSI — Channel State Information), usando plaquinhas ESP32 e processamento local, sem nuvem.

🌐 Site e diário de construção: https://sense.soneh.com.br

> Projeto em desenvolvimento. Cada capacidade aparece com o estado real dela — nada aqui é promessa de produto pronto.

## Estado atual

| Capacidade | Estado |
|---|---|
| Movimento | Em teste |
| Zona do cômodo (malha de 3 sensores) | Próxima fase |
| Pessoa parada (respiração) | Pesquisa |
| Contagem e postura | Pesquisa |

## Hardware

- 3× Seeed XIAO ESP32-C6 — sensores da malha
- 2× Seeed XIAO ESP32-S3 Sense com câmera — rotulagem de dados na fase de treino

## Estrutura

```
firmware/receptor/              firmware do sensor (mede o CSI, painel web, MQTT)
firmware/transmissor/           firmware da placa parceira (envia pacotes ESP-NOW)
integracoes/node-red/           fluxo de exemplo: acender a luz com o sensor
docs/                           site (GitHub Pages) + diario.json
```

## Firmware — como usar

A partir da v2.0 o sensor usa **duas placas**: o receptor mede o sinal enviado pelo transmissor,
do outro lado do cômodo. Assim a área sensível é só o espaço entre elas, e não o caminho
inteiro até o roteador (que pode estar em outro andar). `MODO_PARCEIRO 0` volta ao modo de uma placa.

O receptor tem um painel web: abra `http://<IP da placa>/` no celular para ver o score ao vivo,
calibrar com contagem regressiva e ajustar a sensibilidade.


1. Arduino IDE 2.x, placas **esp32 by Espressif 3.x**, placa **XIAO_ESP32C6**, *USB CDC On Boot: Enabled*.
2. Biblioteca **PubSubClient**.
3. Ajuste Wi-Fi e broker MQTT no topo do `.ino` e grave.
4. Ligue com o cômodo **vazio** e espere `[CAL] pronto` no Serial Monitor.

Publica em `soneh/cozinha/csi/motion`: `{"state":"motion","score":1.85}` (score > 1 = acima do limiar).
Comandos em `soneh/cozinha/csi/cmd`: `calibrar` ou `fator:3.5`.

## Referências

A ideia de sensoriamento por Wi-Fi vem de anos de pesquisa acadêmica. O projeto aberto [ESPectre](https://github.com/francescopace/espectre) serviu de referência e inspiração; o código deste repositório é escrito do zero.

## Limites

Detecta mudanças no ambiente de rádio. Não é um sistema de segurança certificado e não garante que um cômodo está vazio.

---
Um projeto [SONEH](https://soneh.com.br) · Feito no Paraná.
