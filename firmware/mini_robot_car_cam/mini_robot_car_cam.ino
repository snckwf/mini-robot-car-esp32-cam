/*
  mini_robot_car_cam - firmware ESP32-CAM (solo video)
  Data: 10/11/2026, revisione 18/11/2026
  Scheda: AI-Thinker ESP32-CAM con OV2640 (FQBN esp32:esp32:esp32cam), core esp32 3.3.x (compilato anche con 4.0.0-alpha1)
  Programmazione: con la basetta ESP32-CAM-MB (micro USB). Sul robot la basetta non serve.

  Cosa fa
  - Si collega come client alla rete "mini_robot_car" creata dalla DevKit, con IP fisso 192.168.4.2.
  - Stream MJPEG su http://192.168.4.2:81/stream (un solo spettatore alla volta: l'ultimo arrivato sostituisce il precedente).
  - LED flash (GPIO4): http://192.168.4.2/flash?on=1 oppure on=0 (si spegne da solo se si perde la rete).
  - Stato: http://192.168.4.2/stato -> {"f":frame inviati,"s":spettatore,"l":luce} (la pagina lo usa per il video fermo).
  - Potenza WiFi ridotta a 11 dBm (costante POTENZA_WIFI) contro i picchi di corrente.
  - Se perde la rete riprova da solo.

  Revisione 18/11/2026
  - Invio dei frame NON bloccante (send con MSG_DONTWAIT a pezzi): prima write() poteva fermare il loop fino a ~10 s
    quando il telefono spariva; ora uno spettatore fermo da 3 s viene chiuso e /flash risponde sempre.
  - Lettura della richiesta HTTP con pause (niente giro a vuoto per 300 ms).
  - Controllo di esp_camera_sensor_get(); luce spenta quando cade la rete; ricollegamento ogni 10 s (lascia lavorare
    prima l'auto-reconnect del core).

  Collegamenti sul robot: solo 5V (dall'LM2596, con 470 uF vicino alla scheda) e GND.
  Antenna esterna: funziona solo dopo aver spostato il resistore da 0 ohm verso il connettore IPEX.
*/
#include <WiFi.h>
#include <WebServer.h>
#include <lwip/sockets.h>
#include <errno.h>
#include "esp_camera.h"
#include "secrets.h"

// ---------------- Pin della AI-Thinker ESP32-CAM ----------------
#define PWDN_GPIO_NUM  32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM   0
#define SIOD_GPIO_NUM  26
#define SIOC_GPIO_NUM  27
#define Y9_GPIO_NUM    35
#define Y8_GPIO_NUM    34
#define Y7_GPIO_NUM    39
#define Y6_GPIO_NUM    36
#define Y5_GPIO_NUM    21
#define Y4_GPIO_NUM    19
#define Y3_GPIO_NUM    18
#define Y2_GPIO_NUM     5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM  23
#define PCLK_GPIO_NUM  22
const uint8_t PIN_FLASH = 4;
const uint8_t PIN_LED = 33;               // LED rosso sulla scheda, acceso a livello basso

// ---------------- Impostazioni ----------------
const IPAddress IP_CAM(192, 168, 4, 2), IP_GW(192, 168, 4, 1), MASCHERA(255, 255, 255, 0);
const framesize_t RISOLUZIONE = FRAMESIZE_VGA;   // 640x480; FRAMESIZE_QVGA se il video va a scatti
const int QUALITA_JPEG = 12;                     // 10 = migliore, 20 = piu' leggero
const bool CAPOVOLGI = false;                    // true se l'immagine e' sottosopra
const bool SPECCHIA = false;                     // true se l'immagine e' specchiata
const uint32_t INTERVALLO_FRAME_MS = 66;         // circa 15 immagini al secondo al massimo
const uint32_t RICOLLEGA_MS = 10000;
// Potenza di trasmissione WiFi: 11 dBm = meno picchi di corrente in trasmissione (meno rischio di brownout della CAM),
// portata minore (il telefono sta vicino al robot). Per piu' portata: WIFI_POWER_15dBm o WIFI_POWER_19_5dBm.
const wifi_power_t POTENZA_WIFI = WIFI_POWER_11dBm;
const uint32_t SPETTATORE_FERMO_MS = 3000;       // nessun byte accettato per 3 s = spettatore sparito
const size_t   PEZZO = 4096;                     // byte per ogni send non bloccante

WebServer server(80);
WiFiServer streamServer(81);
WiFiClient spettatore;
uint32_t tFrame = 0, tRete = 0;
uint32_t nFrame = 0;                             // frame inviati per intero (letti dalla pagina su /stato)
bool luce = false;                               // stato del flash (digitalRead su un'uscita non e' affidabile)

void scriviLuce(bool on) {
  luce = on;
  digitalWrite(PIN_FLASH, on ? HIGH : LOW);
}

// Frame in corso di invio: intestazione della parte, JPEG, chiusura "\r\n"
camera_fb_t* fbInvio = nullptr;
char intest[96];
size_t lungIntest = 0;
uint8_t fase = 0;                                // 0 intestazione, 1 JPEG, 2 chiusura
size_t inviati = 0;
uint32_t tProgresso = 0;

bool avviaCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM; c.pin_d1 = Y3_GPIO_NUM; c.pin_d2 = Y4_GPIO_NUM; c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM; c.pin_d5 = Y7_GPIO_NUM; c.pin_d6 = Y8_GPIO_NUM; c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM; c.pin_pclk = PCLK_GPIO_NUM;
  c.pin_vsync = VSYNC_GPIO_NUM; c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM; c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM; c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  if (psramFound()) {
    c.frame_size = RISOLUZIONE;
    c.jpeg_quality = QUALITA_JPEG;
    c.fb_count = 2;
    c.fb_location = CAMERA_FB_IN_PSRAM;
    c.grab_mode = CAMERA_GRAB_LATEST;
  } else {
    Serial.println("ATTENZIONE: PSRAM non trovata, video ridotto a QVGA");
    c.frame_size = FRAMESIZE_QVGA;
    c.jpeg_quality = 15;
    c.fb_count = 1;
    c.fb_location = CAMERA_FB_IN_DRAM;
    c.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  }
  if (esp_camera_init(&c) != ESP_OK) return false;
  sensor_t* s = esp_camera_sensor_get();
  if (!s) return false;
  s->set_vflip(s, CAPOVOLGI ? 1 : 0);
  s->set_hmirror(s, SPECCHIA ? 1 : 0);
  return true;
}

void impostaPotenza() {
  if (!WiFi.setTxPower(POTENZA_WIFI)) Serial.println("ATTENZIONE: potenza WiFi non impostata");
}

void collegaRete() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.config(IP_CAM, IP_GW, MASCHERA);
  WiFi.begin(AP_SSID, AP_PASS);
  impostaPotenza();
}

// Restituisce il frame in invio (se c'e') alla camera.
void liberaFrame() {
  if (fbInvio) { esp_camera_fb_return(fbInvio); fbInvio = nullptr; }
}

void chiudiSpettatore() {
  liberaFrame();
  if (spettatore) spettatore.stop();
}

// Accetta un nuovo spettatore (l'ultimo arrivato sostituisce il precedente) e gli manda l'intestazione MJPEG.
void accettaSpettatore() {
  if (!streamServer.hasClient()) return;
  WiFiClient nuovo = streamServer.accept();
  if (!nuovo) return;
  chiudiSpettatore();
  spettatore = nuovo;
  spettatore.setNoDelay(true);
  uint32_t t0 = millis();
  char ultimi[4] = {0, 0, 0, 0};
  bool fineRichiesta = false;
  while (!fineRichiesta && millis() - t0 < 300) {                     // scarta la richiesta HTTP
    while (spettatore.available()) {
      ultimi[0] = ultimi[1]; ultimi[1] = ultimi[2]; ultimi[2] = ultimi[3];
      ultimi[3] = (char)spettatore.read();
      if (ultimi[0] == '\r' && ultimi[1] == '\n' && ultimi[2] == '\r' && ultimi[3] == '\n') { fineRichiesta = true; break; }
    }
    if (!fineRichiesta) delay(1);
  }
  spettatore.print("HTTP/1.1 200 OK\r\n"
                   "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
                   "Cache-Control: no-store\r\nAccess-Control-Allow-Origin: *\r\nConnection: close\r\n\r\n");
  tProgresso = millis();
}

// Manda un pezzo senza bloccare. false = spettatore da chiudere (errore di rete).
bool mandaPezzo(const uint8_t* dati, size_t lung) {
  if (inviati >= lung) return true;
  size_t n = lung - inviati;
  if (n > PEZZO) n = PEZZO;
  ssize_t r = send(spettatore.fd(), dati + inviati, n, MSG_DONTWAIT);
  if (r > 0) { inviati += r; tProgresso = millis(); return true; }
  if (r < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return true;   // buffer TCP pieno: riprova al prossimo giro
  return false;
}

void gestisciStream(uint32_t ora) {
  if (!spettatore) { liberaFrame(); return; }
  if (!spettatore.connected() || spettatore.fd() < 0) { chiudiSpettatore(); return; }

  if (!fbInvio) {                                                    // nessun frame in corso: ne prende uno nuovo
    if (ora - tFrame < INTERVALLO_FRAME_MS) return;
    tFrame = ora;
    fbInvio = esp_camera_fb_get();
    if (!fbInvio) return;
    lungIntest = snprintf(intest, sizeof(intest),
                          "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)fbInvio->len);
    fase = 0;
    inviati = 0;
    tProgresso = ora;                                                // il tempo di stallo conta da qui
  }

  bool ok = true;
  for (int giri = 0; giri < 4 && ok && fbInvio; giri++) {            // qualche pezzo per giro, poi torna al loop
    size_t prima = inviati;
    if (fase == 0) {
      ok = mandaPezzo((const uint8_t*)intest, lungIntest);
      if (ok && inviati >= lungIntest) { fase = 1; inviati = 0; }
    } else if (fase == 1) {
      ok = mandaPezzo(fbInvio->buf, fbInvio->len);
      if (ok && inviati >= fbInvio->len) { fase = 2; inviati = 0; }
    } else {
      ok = mandaPezzo((const uint8_t*)"\r\n", 2);
      if (ok && inviati >= 2) { liberaFrame(); nFrame++; }          // frame finito
    }
    if (ok && fbInvio && inviati == prima && fase != 0) break;       // buffer TCP pieno: non insistere
  }
  if (!ok || (fbInvio && millis() - tProgresso > SPETTATORE_FERMO_MS)) {
    Serial.println("Spettatore sparito: chiuso");
    chiudiSpettatore();
  }
}

void setup() {
  pinMode(PIN_FLASH, OUTPUT);
  digitalWrite(PIN_FLASH, LOW);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);
  Serial.begin(115200);

  if (!avviaCamera()) {
    Serial.println("ERRORE: camera non avviata (controlla il flat e l'alimentazione). Riavvio tra 5 s");
    delay(5000);
    ESP.restart();
  }
  collegaRete();

  server.on("/", []() {
    server.send(200, "text/plain", "mini_robot_car_cam: stream su :81/stream, luce su /flash?on=1");
  });
  server.on("/flash", []() {
    scriviLuce(server.arg("on") == "1");
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.send(200, "text/plain", "ok");
  });
  // Stato leggero per la pagina: frame inviati (f), spettatore collegato (s), luce (l). CORS per il fetch dalla DevKit.
  server.on("/stato", []() {
    char buf[64];
    snprintf(buf, sizeof(buf), "{\"f\":%lu,\"s\":%d,\"l\":%d}", (unsigned long)nFrame,
             spettatore.connected() ? 1 : 0, luce ? 1 : 0);
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", buf);
  });
  server.begin();
  streamServer.begin();
  Serial.println("mini_robot_car_cam pronta, in attesa della rete del robot");
}

void loop() {
  uint32_t ora = millis();
  bool inRete = WiFi.status() == WL_CONNECTED;
  digitalWrite(PIN_LED, inRete ? LOW : HIGH);                            // LED rosso acceso = collegata
  if (!inRete) {
    chiudiSpettatore();
    scriviLuce(false);                                                   // niente luce accesa senza comando
    if (ora - tRete >= RICOLLEGA_MS) {
      tRete = ora;
      WiFi.disconnect();
      WiFi.config(IP_CAM, IP_GW, MASCHERA);
      WiFi.begin(AP_SSID, AP_PASS);
      impostaPotenza();
      Serial.println("Cerco la rete del robot...");
    }
    delay(10);                                                           // fuori rete non serve girare a vuoto
    return;
  }
  tRete = ora;
  server.handleClient();
  accettaSpettatore();
  gestisciStream(ora);
}
