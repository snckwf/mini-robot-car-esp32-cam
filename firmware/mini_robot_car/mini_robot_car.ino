/*
  mini_robot_car - firmware ESP32 DevKit (cervello del robot)
  Data: 10/11/2026, revisione 14-18/11/2026, proposte 1-5 applicate il 18/11/2026
  Scheda: ESP32 DevKit 30 pin (FQBN esp32:esp32:esp32), core esp32 3.3.x (compilato anche con 4.0.0-alpha1)
  Librerie: WebSockets (Links2004). Servo e PWM motori con LEDC del core (nessuna libreria servo).

  Cosa fa
  - Crea la rete WiFi "mini_robot_car" (solo access point, 192.168.4.1).
  - Pagina di comando su http://192.168.4.1 (joystick, modo, testa, tarature), comandi via WebSocket porta 81.
  - MANUALE: guida differenziale con rampa, anti-collisione (blocca l'avanti sotto 20 cm con testa al centro).
  - AUTONOMO: avanti; ostacolo sotto 25 cm -> stop, retro, guarda SX e DX, gira verso il lato piu' libero.
  - Failsafe: motori fermi se non arrivano comandi per 500 ms (2 s in autonomo -> FERMO).
  - Un solo pilota: i J valgono solo dal telefono che ha il comando (lo prende il primo J diverso da 0 quando e' libero,
    si libera dopo 1 s senza J diversi da 0 o quando quel telefono si scollega). M, S, H valgono da tutti.
  - Batteria: lettura su GPIO34, blocco sotto 6,4 V a riposo o 6,2 V sotto carico per 3 s
    (sotto 3 V = batteria assente, prova da banco).

  Collegamenti
    GPIO25 -> L298N ENA (PWM motore SX, jumper ENA tolto)     GPIO26 -> IN1    GPIO27 -> IN2
    GPIO33 -> L298N ENB (PWM motore DX, jumper ENB tolto)     GPIO14 -> IN3    GPIO13 -> IN4
    Resistenze 10 kohm ENA -> GND ed ENB -> GND sul connettore dell'L298N: con i jumper tolti ENA/ENB sarebbero
    flottanti durante reset e avvio dell'ESP32 (pin in alta impedenza); le pull-down tengono i motori fermi finche'
    il firmware non prende il controllo dei pin.
    GPIO5  -> HC-SR04 TRIG        GPIO18 <- HC-SR04 ECHO tramite partitore 1k/2k (5V -> 3,3V)
    GPIO19 -> segnale servo MG90S (alimentazione servo dal 5V dell'LM2596)
    GPIO34 <- batteria tramite partitore 100k (verso +batt) / 33k (verso GND)
    GPIO23 -> LED di stato (con resistenza 330 ohm)
    VIN <- 5,0 V dell'LM2596, GND in comune con tutto

  Comandi (WebSocket oppure monitor seriale a 115200, una riga per comando)
    J x y        joystick, x e y da -100 a 100 (x > 0 = destra, y > 0 = avanti)
    M n          modo: 0 FERMO, 1 MANUALE, 2 AUTONOMO
    S            stop (FERMO)
    H n          testa: 1 sinistra, 0 centro, -1 destra
    C nome val   taratura (vedi tabella "voci"), W = salva le tarature
    T sx dx ms   prova motori da banco (-255..255) per ms millisecondi, solo in FERMO
    ?            stampa stato e tarature sul seriale
*/
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <Preferences.h>
#include "soc/gpio_reg.h"
#include "secrets.h"
#include "pagina.h"

// ---------------- Pin ----------------
const uint8_t PIN_ENA = 25, PIN_IN1 = 26, PIN_IN2 = 27;   // motore sinistro
const uint8_t PIN_ENB = 33, PIN_IN3 = 14, PIN_IN4 = 13;   // motore destro
const uint8_t PIN_TRIG = 5, PIN_ECHO = 18;
const uint8_t PIN_SERVO = 19;
const uint8_t PIN_BATT = 34;
const uint8_t PIN_LED = 23;

// ---------------- Costanti ----------------
const uint32_t PWM_FREQ = 20000;          // Hz, fuori dall'udibile
const uint8_t  PWM_BIT = 8;
const uint32_t FAILSAFE_MANUALE_MS = 500;
const uint32_t FAILSAFE_AUTO_MS = 2000;
const int      DIST_MAX = 400;            // cm, valore per "nessun ostacolo"
const int      DIST_BLOCCO_MANUALE = 20;  // cm
const int      DIST_OSTACOLO_AUTO = 25;   // cm
const float    BATT_PARTITORE = (100.0 + 33.0) / 33.0;
const float    BATT_MIN_V = 6.4;          // soglia di blocco a riposo
const float    BATT_MIN_CARICO_V = 6.2;   // soglia di blocco sotto carico (la tensione cala quando i motori tirano)
const int      CARICO_VEL = 60;           // "sotto carico": un motore con |velocita'| > 60 (su 255) o rampa in corso
const float    BATT_ASSENTE_V = 3.0;      // sotto: batteria non collegata (alimentato da USB)
const uint32_t BATT_TEMPO_MS = 3000;
const uint32_t PILOTA_RILASCIO_MS = 1000; // comando libero dopo 1 s senza J diversi da 0 dal pilota
const int      RAMPA_PASSO = 12;          // variazione massima di velocita' ogni 10 ms
const float    TESTA_PASSO = 2.0;         // gradi ogni 15 ms
const uint32_t TESTA_ASSESTA_MS = 400;    // attesa a testa ferma prima di fidarsi del sonar

// ---------------- Tarature (salvate in Preferences) ----------------
struct Config {
  int corrSx, corrDx;      // % di potenza per lato, per andare dritto (50..100)
  int pwmMin;              // PWM minimo di spunto (0..200)
  int vMax;                // velocita' massima in manuale (80..255)
  int vAuto;               // velocita' in autonomo (80..255)
  int tGira;               // ms di rotazione per evitare un ostacolo
  int hC, hSx, hDx;        // angoli servo: centro, sinistra, destra (0..180)
  int invSx, invDx;        // 1 = inverte il verso del motore
  int kBatt;               // correzione lettura batteria in millesimi (1000 = nessuna)
} cfg;

struct Voce { const char* nome; int* p; int def, minv, maxv; };
Voce voci[] = {
  {"corr_sx", &cfg.corrSx, 100, 50, 100}, {"corr_dx", &cfg.corrDx, 100, 50, 100},
  {"pwm_min", &cfg.pwmMin, 90, 0, 200},   {"v_max", &cfg.vMax, 255, 80, 255},
  {"v_auto", &cfg.vAuto, 170, 80, 255},   {"t_gira", &cfg.tGira, 450, 100, 2000},
  {"h_c", &cfg.hC, 90, 0, 180},           {"h_sx", &cfg.hSx, 150, 0, 180},
  {"h_dx", &cfg.hDx, 30, 0, 180},         {"inv_sx", &cfg.invSx, 0, 0, 1},
  {"inv_dx", &cfg.invDx, 0, 0, 1},        {"k_batt", &cfg.kBatt, 1000, 800, 1200},
};
const int N_VOCI = sizeof(voci) / sizeof(voci[0]);

// ---------------- Stato ----------------
enum { FERMO = 0, MANUALE = 1, AUTONOMO = 2, BATTERIA_SCARICA = 3 };
enum { A_AVANTI = 0, A_PAUSA, A_RETRO, A_GUARDA_SX, A_GUARDA_DX, A_GUARDA_CENTRO, A_GIRA };
const char* NOMI_STATO[] = {"FERMO", "MANUALE", "AUTONOMO", "BATTERIA SCARICA"};

int stato = FERMO;
int sotto = A_AVANTI;
uint32_t tSotto = 0;
int distSx = DIST_MAX, distDx = DIST_MAX;
uint32_t durataGiro = 0;
int versoGiro = 1;                         // 1 = sinistra, -1 = destra

int joyX = 0, joyY = 0;
uint32_t tUltimoCmd = 0;
int pilota = -1;                           // numero del client WebSocket che ha il comando, -1 = nessuno
uint32_t tPilota = 0;                      // ultimo J diverso da 0 del pilota
bool bloccoOstacolo = false;

int obSx = 0, obDx = 0;                    // velocita' richieste (-255..255)
int vSx = 0, vDx = 0;                      // velocita' attuali dopo la rampa
uint32_t tRampa = 0;
uint32_t tTestInizio = 0, tTestDurata = 0;   // prova motori T: inizio e durata (niente somme che vanno in overflow)

volatile uint32_t echoInizio = 0, echoDurata = 0;
volatile bool echoNuovo = false;
uint32_t tTrig = 0;
bool attesaEco = false;
int bufDist[3] = {DIST_MAX, DIST_MAX, DIST_MAX};
uint8_t iDist = 0;
int distanza = DIST_MAX;

int posTesta = 0;                          // 1 sinistra, 0 centro, -1 destra
float testaAttuale = 90, testaObiettivo = 90;
bool testaFerma = true;
uint32_t tTesta = 0, tTestaFerma = 0;

float vBatt = 0;
uint32_t tBatt = 0, tBattBassa = 0;
bool battBassa = false;                    // tensione sotto la soglia valida in questo momento (conteggio dei 3 s in corso)

uint32_t tStato = 0, tLed = 0;
bool ledAcceso = false;

Preferences prefs;
WebServer server(80);
WebSocketsServer ws(81);
char riga[64];
uint8_t nRiga = 0;

// ---------------- Tarature ----------------
void caricaConfig() {
  prefs.begin("robot", true);
  for (int i = 0; i < N_VOCI; i++)
    *voci[i].p = constrain(prefs.getInt(voci[i].nome, voci[i].def), voci[i].minv, voci[i].maxv);
  prefs.end();
}

void salvaConfig() {
  prefs.begin("robot", false);
  for (int i = 0; i < N_VOCI; i++) prefs.putInt(voci[i].nome, *voci[i].p);
  prefs.end();
}

String jsonConfig() {
  String s = "{\"cfg\":{";
  for (int i = 0; i < N_VOCI; i++) {
    if (i) s += ',';
    s += '"'; s += voci[i].nome; s += "\":"; s += *voci[i].p;
  }
  s += "}}";
  return s;
}

// ---------------- Motori ----------------
void scriviMotore(uint8_t pinEn, uint8_t pinA, uint8_t pinB, int v, bool inverti) {
  if (inverti) v = -v;
  if (v == 0) {
    digitalWrite(pinA, LOW); digitalWrite(pinB, LOW); ledcWrite(pinEn, 0);
    return;
  }
  digitalWrite(pinA, v > 0 ? HIGH : LOW);
  digitalWrite(pinB, v < 0 ? HIGH : LOW);
  ledcWrite(pinEn, map(abs(v), 1, 255, cfg.pwmMin, 255));
}

void applicaMotori() {
  scriviMotore(PIN_ENA, PIN_IN1, PIN_IN2, vSx * cfg.corrSx / 100, cfg.invSx);
  scriviMotore(PIN_ENB, PIN_IN3, PIN_IN4, vDx * cfg.corrDx / 100, cfg.invDx);
}

void fermaSubito() {
  obSx = obDx = vSx = vDx = 0;
  applicaMotori();
}

int avvicina(int attuale, int obiettivo) {
  // cambio di verso: si ferma esattamente a 0 per un passo (con pwm_min la mappa salterebbe da +spunto a -spunto)
  if ((attuale > 0 && obiettivo < 0) || (attuale < 0 && obiettivo > 0))
    return abs(attuale) <= RAMPA_PASSO ? 0 : (attuale > 0 ? attuale - RAMPA_PASSO : attuale + RAMPA_PASSO);
  if (attuale < obiettivo) return min(attuale + RAMPA_PASSO, obiettivo);
  if (attuale > obiettivo) return max(attuale - RAMPA_PASSO, obiettivo);
  return attuale;
}

void aggiornaMotori(uint32_t ora) {
  if (ora - tRampa < 10) return;
  tRampa = ora;
  vSx = avvicina(vSx, obSx);            // la rampa passa sempre per lo zero: niente inversioni di colpo
  vDx = avvicina(vDx, obDx);
  applicaMotori();
}

// ---------------- Sonar HC-SR04 (non bloccante, eco su interrupt) ----------------
void IRAM_ATTR isrEcho() {
  // lettura diretta del registro: digitalRead nel core 3.x/4.x passa dal periman e non sta in IRAM
  if (REG_READ(GPIO_IN_REG) & (1UL << PIN_ECHO)) echoInizio = micros();
  else { echoDurata = micros() - echoInizio; echoNuovo = true; }
}

void nuovaMisura(int cm) {
  bufDist[iDist] = cm;
  iDist = (iDist + 1) % 3;
  int a = bufDist[0], b = bufDist[1], c = bufDist[2];
  distanza = max(min(a, b), min(max(a, b), c));            // mediana di 3
}

void aggiornaSonar(uint32_t ora) {
  if (echoNuovo) {
    noInterrupts();
    uint32_t d = echoDurata;
    echoNuovo = false;
    interrupts();
    attesaEco = false;
    nuovaMisura(d < 23000 ? (int)(d / 58) : DIST_MAX);
  }
  if (ora - tTrig >= 60) {
    if (attesaEco) nuovaMisura(DIST_MAX);                   // nessuna eco: via libera
    tTrig = ora;
    attesaEco = true;
    digitalWrite(PIN_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_TRIG, LOW);
  }
}

// ---------------- Testa (servo con LEDC a 50 Hz) ----------------
void scriviServo(float gradi) {
  uint32_t us = 500 + (uint32_t)(gradi * 1900.0 / 180.0);  // MG90S: 500..2400 us
  ledcWrite(PIN_SERVO, (uint32_t)((uint64_t)us * 65535 / 20000));
}

void testaVai(int pos) {
  posTesta = pos;
  testaObiettivo = pos > 0 ? cfg.hSx : (pos < 0 ? cfg.hDx : cfg.hC);
  if (testaObiettivo != testaAttuale) testaFerma = false;
}

void aggiornaTesta(uint32_t ora) {
  if (testaFerma || ora - tTesta < 15) return;
  tTesta = ora;
  float diff = testaObiettivo - testaAttuale;
  if (fabs(diff) <= TESTA_PASSO) {
    testaAttuale = testaObiettivo;
    testaFerma = true;
    tTestaFerma = ora;
  } else {
    testaAttuale += diff > 0 ? TESTA_PASSO : -TESTA_PASSO;
  }
  scriviServo(testaAttuale);
}

bool testaAssestata(uint32_t ora) {
  return testaFerma && ora - tTestaFerma >= TESTA_ASSESTA_MS;
}

// ---------------- Batteria ----------------
void aggiornaBatteria(uint32_t ora) {
  if (ora - tBatt < 50) return;
  tBatt = ora;
  float v = analogReadMilliVolts(PIN_BATT) / 1000.0 * BATT_PARTITORE * cfg.kBatt / 1000.0;
  vBatt = vBatt == 0 ? v : vBatt * 0.9 + v * 0.1;
  // sotto carico la soglia scende a 6,2 V; se la tensione risale sopra la soglia valida il conteggio riparte da zero
  bool carico = abs(vSx) > CARICO_VEL || abs(vDx) > CARICO_VEL || vSx != obSx || vDx != obDx;
  float soglia = carico ? BATT_MIN_CARICO_V : BATT_MIN_V;
  bool bassa = vBatt > BATT_ASSENTE_V && vBatt < soglia;
  if (!bassa) { battBassa = false; return; }
  if (!battBassa) { battBassa = true; tBattBassa = ora; }
  if (ora - tBattBassa >= BATT_TEMPO_MS && stato != BATTERIA_SCARICA) {
    stato = BATTERIA_SCARICA;                               // si esce solo spegnendo e ricaricando
    fermaSubito();
    testaVai(0);
    Serial.println("BATTERIA SCARICA: robot bloccato");
  }
}

// ---------------- Modo autonomo ----------------
void entraSotto(int s, uint32_t ora) { sotto = s; tSotto = ora; }

void autonomo(uint32_t ora) {
  switch (sotto) {
    case A_AVANTI:
      if (posTesta != 0) { testaVai(0); obSx = obDx = 0; break; }
      if (!testaAssestata(ora)) { obSx = obDx = 0; break; }
      if (distanza < DIST_OSTACOLO_AUTO) { fermaSubito(); entraSotto(A_PAUSA, ora); break; }
      obSx = obDx = cfg.vAuto;
      break;
    case A_PAUSA:
      if (ora - tSotto >= 300) { obSx = obDx = -cfg.vAuto; entraSotto(A_RETRO, ora); }
      break;
    case A_RETRO:
      if (ora - tSotto >= 400) { fermaSubito(); testaVai(1); entraSotto(A_GUARDA_SX, ora); }
      break;
    case A_GUARDA_SX:
      if (testaAssestata(ora)) { distSx = distanza; testaVai(-1); entraSotto(A_GUARDA_DX, ora); }
      break;
    case A_GUARDA_DX:
      if (testaAssestata(ora)) { distDx = distanza; testaVai(0); entraSotto(A_GUARDA_CENTRO, ora); }
      break;
    case A_GUARDA_CENTRO:
      if (!testaAssestata(ora)) break;
      versoGiro = distSx >= distDx ? 1 : -1;
      durataGiro = cfg.tGira;
      if (max(distSx, distDx) < DIST_OSTACOLO_AUTO) durataGiro = cfg.tGira * 2;   // chiuso ai lati: mezzo giro
      obSx = -versoGiro * cfg.vAuto;
      obDx = versoGiro * cfg.vAuto;
      entraSotto(A_GIRA, ora);
      break;
    case A_GIRA:
      if (ora - tSotto >= durataGiro) { fermaSubito(); entraSotto(A_AVANTI, ora); }
      break;
  }
}

// ---------------- Logica principale ----------------
void cambiaStato(int nuovo) {
  if (stato == BATTERIA_SCARICA) return;
  fermaSubito();
  stato = nuovo;
  sotto = A_AVANTI;
  joyX = joyY = 0;
  tUltimoCmd = millis();
  testaVai(0);
}

void logica(uint32_t ora) {
  bloccoOstacolo = false;
  switch (stato) {
    case FERMO:
      if (ora - tTestInizio >= tTestDurata) obSx = obDx = 0;   // confronto sicuro anche al giro di millis()
      break;
    case MANUALE: {
      if (ora - tUltimoCmd > FAILSAFE_MANUALE_MS) { fermaSubito(); break; }
      int x = joyX * 7 / 10, y = joyY;                       // sterzo un po' meno sensibile
      if (y > 0 && posTesta == 0 && testaAssestata(ora) && distanza < DIST_BLOCCO_MANUALE) {
        y = 0;
        bloccoOstacolo = true;
      }
      obSx = constrain(y + x, -100, 100) * cfg.vMax / 100;
      obDx = constrain(y - x, -100, 100) * cfg.vMax / 100;
      break;
    }
    case AUTONOMO:
      if (ora - tUltimoCmd > FAILSAFE_AUTO_MS) { cambiaStato(FERMO); break; }
      autonomo(ora);
      break;
    case BATTERIA_SCARICA:
      obSx = obDx = 0;
      break;
  }
}

// ---------------- Comandi ----------------
void stampaStato() {
  Serial.printf("Stato %s  distanza %d cm  batteria %.2f V  testa %d  motori %d/%d\n",
                NOMI_STATO[stato], distanza, vBatt, posTesta, vSx, vDx);
  Serial.println(jsonConfig());
}

// Joystick con un solo pilota. client = numero WebSocket, -1 = monitor seriale (prove da banco: sempre accettato).
void comandoJ(int x, int y, int client) {
  x = constrain(x, -100, 100);
  y = constrain(y, -100, 100);
  bool mosso = x != 0 || y != 0;
  if (client >= 0) {
    if (pilota < 0 && mosso) { pilota = client; tPilota = millis(); }   // comando libero: lo prende chi muove
    if (pilota >= 0 && client != pilota) return;                         // c'e' un altro pilota: ignorato
    if (pilota < 0) { tUltimoCmd = millis(); return; }                   // nessun pilota, J a 0: solo "ci sono"
  }
  joyX = x;
  joyY = y;
  tUltimoCmd = millis();
  if (mosso && client >= 0) tPilota = millis();
}

void liberaPilota() {
  pilota = -1;
  joyX = joyY = 0;
}

void aggiornaPilota(uint32_t ora) {
  if (pilota >= 0 && ora - tPilota > PILOTA_RILASCIO_MS) liberaPilota();
}

void comando(const char* s, int client) {
  int a = 0, b = 0, c = 0;
  char nome[16];
  switch (s[0]) {
    case 'J':
      if (sscanf(s + 1, "%d %d", &a, &b) == 2) comandoJ(a, b, client);
      break;
    case 'M':
      if (sscanf(s + 1, "%d", &a) == 1 && a >= FERMO && a <= AUTONOMO) cambiaStato(a);
      break;
    case 'S':
      cambiaStato(FERMO);
      break;
    case 'H':
      if (sscanf(s + 1, "%d", &a) == 1 && stato != AUTONOMO) testaVai(constrain(a, -1, 1));
      break;
    case 'C':
      if (sscanf(s + 1, "%15s %d", nome, &a) == 2) {
        for (int i = 0; i < N_VOCI; i++)
          if (!strcmp(nome, voci[i].nome)) *voci[i].p = constrain(a, voci[i].minv, voci[i].maxv);
        if (stato != AUTONOMO) testaVai(posTesta);          // applica subito i nuovi angoli
        String j = jsonConfig();                            // la pagina mostra il valore davvero applicato (limitato)
        ws.broadcastTXT(j);
      }
      break;
    case 'W': {
      salvaConfig();
      String j = jsonConfig();
      ws.broadcastTXT(j);
      Serial.println("Tarature salvate");
      break;
    }
    case 'T':
      if (stato == FERMO && sscanf(s + 1, "%d %d %d", &a, &b, &c) == 3) {
        obSx = constrain(a, -255, 255);
        obDx = constrain(b, -255, 255);
        tTestInizio = millis();
        tTestDurata = constrain(c, 0, 5000);
      }
      break;
    case '?':
      stampaStato();
      break;
  }
}

void leggiSeriale() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (nRiga) { riga[nRiga] = 0; comando(riga, -1); nRiga = 0; }
    } else if (nRiga < sizeof(riga) - 1) {
      riga[nRiga++] = ch;
    }
  }
}

void eventoWs(uint8_t num, WStype_t tipo, uint8_t* dati, size_t lung) {
  if (tipo == WStype_CONNECTED) {
    String j = jsonConfig();
    ws.sendTXT(num, j);
  } else if (tipo == WStype_TEXT && lung > 0 && lung < 60) {
    char buf[64];                                   // copia terminata: non si conta sul terminatore della libreria
    memcpy(buf, dati, lung);
    buf[lung] = 0;
    comando(buf, num);
  } else if (tipo == WStype_DISCONNECTED) {
    if (num == pilota) {                            // il pilota se ne va: comando libero e motori fermi
      liberaPilota();
      if (stato == MANUALE) fermaSubito();
    }
    if (ws.connectedClients() == 0) {
      joyX = joyY = 0;
      if (stato == MANUALE) fermaSubito();
    }
  }
}

// Stato 5 volte al secondo, a ogni client il suo: "p" 1 = sei tu il pilota, 2 = guida un altro, 0 = nessuno.
// "b" 1 = tensione sotto la soglia valida in questo momento (conteggio dei 3 s in corso).
void inviaStato(uint32_t ora) {
  if (ora - tStato < 200) return;
  tStato = ora;
  for (uint8_t n = 0; n < WEBSOCKETS_SERVER_CLIENT_MAX; n++) {
    if (!ws.clientIsConnected(n)) continue;
    int p = pilota < 0 ? 0 : (n == pilota ? 1 : 2);
    char buf[128];
    snprintf(buf, sizeof(buf), "{\"s\":%d,\"a\":%d,\"d\":%d,\"v\":%.2f,\"h\":%d,\"o\":%d,\"p\":%d,\"b\":%d}",
             stato, sotto, distanza, vBatt, posTesta, bloccoOstacolo ? 1 : 0, p, battBassa ? 1 : 0);
    ws.sendTXT(n, buf);
  }
}

void aggiornaLed(uint32_t ora) {
  if (stato == MANUALE) { digitalWrite(PIN_LED, HIGH); return; }
  uint32_t periodo = stato == FERMO ? 1000 : (stato == AUTONOMO ? 200 : 80);
  if (ora - tLed >= periodo) {
    tLed = ora;
    ledAcceso = !ledAcceso;
    digitalWrite(PIN_LED, ledAcceso);
  }
}

// ---------------- Setup e loop ----------------
void setup() {
  // per primi i pin del ponte H: ENA/ENB e IN a LOW prima di qualsiasi altra cosa (motori fermi al reset)
  const uint8_t pinPonte[] = {PIN_ENA, PIN_ENB, PIN_IN1, PIN_IN2, PIN_IN3, PIN_IN4};
  for (uint8_t p : pinPonte) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  Serial.begin(115200);
  pinMode(PIN_TRIG, OUTPUT); pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_TRIG, LOW);
  ledcAttach(PIN_ENA, PWM_FREQ, PWM_BIT);
  ledcAttach(PIN_ENB, PWM_FREQ, PWM_BIT);
  ledcAttach(PIN_SERVO, 50, 16);

  caricaConfig();
  fermaSubito();
  testaAttuale = testaObiettivo = cfg.hC;
  scriviServo(testaAttuale);
  tTestaFerma = millis();

  analogSetPinAttenuation(PIN_BATT, ADC_11db);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO), isrEcho, CHANGE);

  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(AP_SSID, AP_PASS, 6, 0, 4))
    Serial.println("ERRORE: access point non avviato (la password in secrets.h deve avere almeno 8 caratteri)");
  WiFi.setSleep(false);
  server.on("/", []() { server.send_P(200, "text/html", PAGINA); });
  server.onNotFound([]() { server.send(404, "text/plain", "Non trovato"); });
  server.begin();
  ws.begin();
  ws.onEvent(eventoWs);
  ws.enableHeartbeat(2000, 1000, 2);                // libera i posti dei telefoni spariti senza chiudere

  Serial.printf("\nmini_robot_car pronto: rete \"%s\", pagina http://%s\n", AP_SSID,
                WiFi.softAPIP().toString().c_str());
}

void loop() {
  server.handleClient();
  ws.loop();
  leggiSeriale();
  // "ora" va letto DOPO la rete e il seriale: i comandi scrivono tUltimoCmd = millis(); se ora fosse piu' vecchio,
  // ora - tUltimoCmd diventerebbe enorme (unsigned) e scatterebbe il failsafe a vuoto (strappi in manuale,
  // AUTONOMO che torna subito in FERMO).
  uint32_t ora = millis();
  aggiornaPilota(ora);
  aggiornaSonar(ora);
  aggiornaTesta(ora);
  aggiornaBatteria(ora);
  logica(ora);
  aggiornaMotori(ora);
  aggiornaLed(ora);
  inviaStato(ora);
}
