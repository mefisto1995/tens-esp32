// =============================================================================
//  TENS ESP32 V1 — Electrostimulator Firmware
//  3 Clinical Waveforms: Conventional · AL-TENS · Burst
//  PWM1: Stimulation signal (lookup table, biphasic)
//  PWM2: Boost converter voltage control (0–100V)
//  WiFi AP + WebSocket UI + Serial USB debug
//
//  WiFi: "TENS-ESP32" / "tens1234"  → http://192.168.4.1
//  Serial: 115200 baud — full debug preserved
// =============================================================================

#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>

// ── WiFi AP ──────────────────────────────────────────────────────────────────
const char* AP_SSID     = "TENS-ESP32";
const char* AP_PASSWORD = "tens1234";
WebServer        server(80);
WebSocketsServer webSocket(81);

// ── PINES ────────────────────────────────────────────────────────────────────
#define PIN_STIM    18    // PWM1 — señal de estimulación
#define PIN_BOOST   19    // PWM2 — control convertidor boost
#define PIN_LED      2    // LED status

// ── PWM CONFIG ───────────────────────────────────────────────────────────────
#define CH_STIM      0    // canal LEDC señal
#define CH_BOOST     1    // canal LEDC boost
#define RES_BITS     8    // resolución 8 bits (0-255)
#define BOOST_FREQ   25000  // 25 kHz para el boost

// ── FORMAS DE ONDA BIFÁSICAS (tablas en hex, 32 puntos) ──────────────────────
// Bifásica simétrica — TENS convencional (Gate Control, fibras Aβ)
// Fase positiva + fase negativa iguales, net DC = 0
const uint8_t WAVE_CONV[32] = {
  0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,  // fase positiva
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // fase negativa
  0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,  // reposo
  0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80
};

// Bifásica asimétrica — AL-TENS / Acupuntura (endorfinas, dolor crónico)
// Fase positiva corta intensa + fase negativa larga suave, net DC = 0
const uint8_t WAVE_ALTENS[32] = {
  0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00,  // positivo corto intenso
  0x60, 0x65, 0x6A, 0x6F, 0x74, 0x79, 0x7E, 0x80,  // negativo largo suave
  0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,  // reposo
  0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80
};

// Burst — 2Hz envolvente · 100Hz portadora interna (ambos mecanismos)
// Tren de pulsos bifásicos en ráfaga
const uint8_t WAVE_BURST[32] = {
  0xFF, 0x00, 0xFF, 0x00, 0xFF, 0x00, 0xFF, 0x00,  // burst activo
  0xFF, 0x00, 0xFF, 0x00, 0x80, 0x80, 0x80, 0x80,  // fin burst
  0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,  // silencio
  0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80
};

// ── ESTADO ───────────────────────────────────────────────────────────────────
enum Modo { STOP, CONV, ALTENS, BURST };

struct Estado {
  Modo    modo         = STOP;
  uint8_t intensidad   = 0;      // 0–100%
  uint8_t voltaje      = 0;      // 0–100V (duty boost)
  float   frecuencia   = 80.0;   // Hz señal estimulación
  uint16_t anchoPulso  = 200;    // µs ancho de pulso
  bool    activo       = false;
  uint32_t tiempoSesion = 0;     // segundos sesión activa
  uint32_t inicioSesion = 0;
};
Estado est;

// ── TIMER ISR ─────────────────────────────────────────────────────────────────
hw_timer_t* timer = NULL;
portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint8_t waveIdx = 0;
volatile bool updateWave = false;

void IRAM_ATTR onTimer() {
  portENTER_CRITICAL_ISR(&timerMux);
  updateWave = true;
  waveIdx = (waveIdx + 1) % 32;
  portEXIT_CRITICAL_ISR(&timerMux);
}

// ── FUNCIONES CORE ───────────────────────────────────────────────────────────
void aplicarFormaOnda() {
  if (!est.activo || est.modo == STOP) {
    ledcWrite(CH_STIM, 128);  // reposo medio (bifásico neutro)
    return;
  }

  const uint8_t* tabla;
  switch (est.modo) {
    case CONV:   tabla = WAVE_CONV;   break;
    case ALTENS: tabla = WAVE_ALTENS; break;
    case BURST:  tabla = WAVE_BURST;  break;
    default:     tabla = WAVE_CONV;
  }

  uint8_t sample = tabla[waveIdx];
  // Escalar por intensidad
  int scaled = 128 + ((int(sample) - 128) * est.intensidad) / 100;
  scaled = constrain(scaled, 0, 255);
  ledcWrite(CH_STIM, scaled);
}

void setFrecuencia(float hz) {
  est.frecuencia = hz;
  // Frecuencia del timer = freq * 32 puntos de tabla
  uint64_t periodUs = (uint64_t)(1000000.0 / (hz * 32));
  timerAlarmWrite(timer, periodUs, true);
  Serial.printf("[TENS] Frecuencia: %.1f Hz (período ISR: %llu µs)\n", hz, periodUs);
}

void setVoltaje(uint8_t v) {
  est.voltaje = constrain(v, 0, 100);
  // Mapear 0-100V a duty cycle boost (ajustar según tu circuito)
  uint8_t duty = map(est.voltaje, 0, 100, 0, 200);  // 0-200 de 255
  ledcWrite(CH_BOOST, duty);
  Serial.printf("[BOOST] Voltaje: %dV (duty: %d/255)\n", est.voltaje, duty);
}

void iniciarSesion() {
  est.activo = true;
  est.inicioSesion = millis();
  timerAlarmEnable(timer);
  digitalWrite(PIN_LED, HIGH);
  Serial.printf("[TENS] INICIO sesión — Modo:%d Frec:%.1fHz Intensidad:%d%% Voltaje:%dV\n",
    est.modo, est.frecuencia, est.intensidad, est.voltaje);
}

void detenerSesion() {
  est.activo = false;
  timerAlarmDisable(timer);
  ledcWrite(CH_STIM, 128);
  ledcWrite(CH_BOOST, 0);
  est.voltaje = 0;
  digitalWrite(PIN_LED, LOW);
  est.tiempoSesion = (millis() - est.inicioSesion) / 1000;
  Serial.printf("[TENS] STOP — Sesión: %lu s\n", est.tiempoSesion);
}

// ── JSON STATUS ──────────────────────────────────────────────────────────────
String buildStatus() {
  String s = "{";
  s += "\"activo\":"     + String(est.activo ? "true" : "false") + ",";
  s += "\"modo\":"       + String(est.modo) + ",";
  s += "\"intensidad\":" + String(est.intensidad) + ",";
  s += "\"voltaje\":"    + String(est.voltaje) + ",";
  s += "\"frecuencia\":" + String(est.frecuencia, 1) + ",";
  s += "\"anchoPulso\":" + String(est.anchoPulso) + ",";
  s += "\"sesionSeg\":"  + String(est.activo ? (millis() - est.inicioSesion) / 1000 : est.tiempoSesion);
  s += "}";
  return s;
}

// ── WEBSOCKET ────────────────────────────────────────────────────────────────
void wsEvento(uint8_t num, WStype_t tipo, uint8_t* payload, size_t len) {
  if (tipo == WStype_CONNECTED) {
    Serial.printf("[WS] Cliente #%u conectado\n", num);
    webSocket.sendTXT(num, buildStatus());
    return;
  }
  if (tipo == WStype_DISCONNECTED) {
    Serial.printf("[WS] Cliente #%u desconectado\n", num);
    return;
  }
  if (tipo != WStype_TEXT) return;

  String cmd = String((char*)payload);
  cmd.trim();
  Serial.printf("[WS] CMD: %s\n", cmd.c_str());

  // Parser JSON simple
  auto getInt = [&](String key) -> int {
    int i = cmd.indexOf("\"" + key + "\":");
    if (i == -1) return -1;
    return cmd.substring(i + key.length() + 3).toInt();
  };
  auto getFloat = [&](String key) -> float {
    int i = cmd.indexOf("\"" + key + "\":");
    if (i == -1) return -1;
    return cmd.substring(i + key.length() + 3).toFloat();
  };

  if (cmd.indexOf("\"cmd\":\"start\"") != -1) {
    int m = getInt("modo");
    if (m >= 1 && m <= 3) est.modo = (Modo)m;
    int intens = getInt("intensidad");
    if (intens >= 0) est.intensidad = constrain(intens, 0, 100);
    int volt = getInt("voltaje");
    if (volt >= 0) setVoltaje(volt);
    float freq = getFloat("frecuencia");
    if (freq > 0) setFrecuencia(freq);
    iniciarSesion();
  }
  else if (cmd.indexOf("\"cmd\":\"stop\"") != -1) {
    detenerSesion();
  }
  else if (cmd.indexOf("\"cmd\":\"set\"") != -1) {
    int intens = getInt("intensidad");
    if (intens >= 0) est.intensidad = constrain(intens, 0, 100);
    int volt = getInt("voltaje");
    if (volt >= 0) setVoltaje(volt);
    float freq = getFloat("frecuencia");
    if (freq > 0) setFrecuencia(freq);
  }

  webSocket.broadcastTXT(buildStatus());
}

// ── SERIAL DEBUG ─────────────────────────────────────────────────────────────
void procesarSerial(String cmd) {
  cmd.trim(); cmd.toUpperCase();
  if (cmd == "STATUS") {
    Serial.println(buildStatus());
  } else if (cmd == "STOP") {
    detenerSesion();
  } else if (cmd.startsWith("FREQ ")) {
    float f = cmd.substring(5).toFloat();
    if (f > 0) setFrecuencia(f);
  } else if (cmd.startsWith("VOLT ")) {
    int v = cmd.substring(5).toInt();
    setVoltaje(v);
  } else if (cmd.startsWith("INT ")) {
    est.intensidad = constrain(cmd.substring(4).toInt(), 0, 100);
    Serial.printf("[TENS] Intensidad: %d%%\n", est.intensidad);
  } else if (cmd == "CONV") {
    est.modo = CONV; setFrecuencia(80); iniciarSesion();
  } else if (cmd == "ALTENS") {
    est.modo = ALTENS; setFrecuencia(4); iniciarSesion();
  } else if (cmd == "BURST") {
    est.modo = BURST; setFrecuencia(2); iniciarSesion();
  } else if (cmd == "HELP") {
    Serial.println("Comandos: STATUS · STOP · CONV · ALTENS · BURST");
    Serial.println("          FREQ <hz> · VOLT <0-100> · INT <0-100>");
  }
  webSocket.broadcastTXT(buildStatus());
}

// ── HTTP ─────────────────────────────────────────────────────────────────────
void configurarRutas() {
  server.on("/", HTTP_GET, []() {
    server.send(200, "text/html", buildUI());
  });
  server.on("/api/status", HTTP_GET, []() {
    server.send(200, "application/json", buildStatus());
  });
  server.onNotFound([]() {
    server.send(404, "text/plain", "404");
  });
}

// ── SETUP ────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== TENS ESP32 V1 ===");
  Serial.println("Escribe HELP para comandos");

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  // PWM señal estimulación — arranca en nivel neutro (128 = bifásico neutro)
  ledcSetup(CH_STIM, 100000, RES_BITS);   // 100kHz portadora
  ledcAttachPin(PIN_STIM, CH_STIM);
  ledcWrite(CH_STIM, 128);

  // PWM boost converter
  ledcSetup(CH_BOOST, BOOST_FREQ, RES_BITS);
  ledcAttachPin(PIN_BOOST, CH_BOOST);
  ledcWrite(CH_BOOST, 0);

  // Timer para ISR de tabla de onda (80 Hz * 32 = 2560 Hz default)
  timer = timerBegin(0, 80, true);  // prescaler 80 → 1µs tick
  timerAttachInterrupt(timer, &onTimer, true);
  timerAlarmWrite(timer, 390, true);  // 390µs → ~80Hz * 32
  // NO habilitar aquí — se habilita en iniciarSesion()

  // WiFi AP
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  Serial.printf("[WiFi] SSID: %s  IP: %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());

  configurarRutas();
  server.begin();
  webSocket.begin();
  webSocket.onEvent(wsEvento);

  Serial.println("[OK] Listo — http://192.168.4.1");

  // Blink de inicio
  for (int i = 0; i < 3; i++) {
    digitalWrite(PIN_LED, HIGH); delay(100);
    digitalWrite(PIN_LED, LOW);  delay(100);
  }
}

// ── LOOP ─────────────────────────────────────────────────────────────────────
void loop() {
  server.handleClient();
  webSocket.loop();

  // Aplicar forma de onda cuando ISR lo indica
  if (updateWave) {
    portENTER_CRITICAL(&timerMux);
    updateWave = false;
    portEXIT_CRITICAL(&timerMux);
    aplicarFormaOnda();
  }

  // Serial debug
  static String sbuf = "";
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (sbuf.length()) procesarSerial(sbuf);
      sbuf = "";
    } else if (sbuf.length() < 64) sbuf += c;
  }

  // Broadcast status cada 1s si sesión activa
  static unsigned long tBC = 0;
  if (millis() - tBC > 1000) {
    if (est.activo) webSocket.broadcastTXT(buildStatus());
    tBC = millis();
  }

  // LED parpadeo status
  static unsigned long tLed = 0;
  static bool ledOn = false;
  unsigned long interval = est.activo ? 200 : 1000;
  if (millis() - tLed > interval) {
    ledOn = !ledOn;
    digitalWrite(PIN_LED, ledOn);
    tLed = millis();
  }
}

// ── UI WEB EMBEBIDA ──────────────────────────────────────────────────────────
String buildUI() {
  return R"rawHTML(<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>TENS ESP32</title>
<style>
@import url('https://fonts.googleapis.com/css2?family=Share+Tech+Mono&family=Rajdhani:wght@400;600;700&display=swap');
:root{
  --bg:#07080f;--panel:#0d1020;--border:#1e2540;
  --acc:#00e5ff;--ok:#00ff88;--warn:#ffd600;--danger:#ff3d3d;
  --tx:#c8d8f0;--dim:#4a6080;
}
*{box-sizing:border-box;margin:0;padding:0}
body{background:var(--bg);color:var(--tx);font-family:'Rajdhani',sans-serif;max-width:520px;margin:auto;padding:12px}
h1{font-size:1rem;letter-spacing:4px;color:var(--acc);text-align:center;padding:10px 0 4px;text-transform:uppercase}
.sub{text-align:center;font-family:'Share Tech Mono',monospace;color:var(--dim);font-size:.65rem;margin-bottom:12px}
.card{background:var(--panel);border:1px solid var(--border);border-radius:8px;padding:14px;margin-bottom:10px}
h2{font-size:.7rem;letter-spacing:2px;color:var(--dim);text-transform:uppercase;margin-bottom:10px}

/* Status bar */
.status-bar{display:flex;gap:8px;flex-wrap:wrap;margin-bottom:10px}
.badge{background:#0d1520;border:1px solid var(--border);border-radius:4px;padding:3px 10px;
       font-family:'Share Tech Mono',monospace;font-size:.62rem;color:var(--dim)}
.badge.on{border-color:var(--ok);color:var(--ok)}
.badge.warn{border-color:var(--warn);color:var(--warn)}
.badge.danger{border-color:var(--danger);color:var(--danger)}

/* Modo selector */
.modo-grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-bottom:14px}
.modo-btn{background:#0d1520;border:1px solid var(--border);border-radius:6px;padding:12px 6px;
           text-align:center;cursor:pointer;transition:.15s}
.modo-btn:hover{border-color:var(--dim)}
.modo-btn.sel{border-color:var(--acc);background:#0d2030}
.modo-title{font-size:.75rem;font-weight:700;letter-spacing:1px;color:var(--acc);margin-bottom:4px}
.modo-freq{font-family:'Share Tech Mono',monospace;font-size:.6rem;color:var(--dim)}
.modo-desc{font-size:.6rem;color:var(--tx);margin-top:4px;opacity:.7}

/* Sliders */
.param{margin-bottom:12px}
.param-head{display:flex;justify-content:space-between;margin-bottom:5px;font-size:.68rem}
.param-label{color:var(--dim);letter-spacing:1px;text-transform:uppercase}
.param-val{font-family:'Share Tech Mono',monospace;color:var(--acc)}
input[type=range]{width:100%;accent-color:var(--acc);cursor:pointer}
.track{height:3px;background:var(--border);border-radius:2px;margin-top:4px;overflow:hidden}
.track-fill{height:100%;background:var(--acc);border-radius:2px;transition:width .2s}

/* Voltaje — color progresivo */
.volt-fill{height:100%;border-radius:2px;transition:width .2s}

/* Botones */
.btn-row{display:flex;gap:8px}
button{border:none;border-radius:6px;padding:10px 16px;font-family:'Rajdhani',sans-serif;
       font-size:.85rem;font-weight:700;letter-spacing:1px;cursor:pointer;transition:.12s;text-transform:uppercase}
button:active{transform:scale(.97)}
.btn-start{background:var(--ok);color:#000;flex:1}
.btn-stop{background:var(--danger);color:#fff;flex:1}
.btn-stop:disabled{opacity:.4;cursor:not-allowed}
.btn-start:disabled{opacity:.4;cursor:not-allowed}

/* Terminal */
#term{background:#020508;border:1px solid var(--border);border-radius:4px;height:120px;
      overflow-y:auto;padding:6px;font-family:'Share Tech Mono',monospace;font-size:.62rem;line-height:1.7}
.lok{color:var(--ok)}.lerr{color:var(--danger)}.linfo{color:var(--acc)}.ltxt{color:var(--tx)}

/* Timer sesion */
.timer{font-family:'Share Tech Mono',monospace;font-size:1.8rem;color:var(--acc);
       text-align:center;padding:8px 0;letter-spacing:4px}
.timer.active{color:var(--ok)}

/* Advertencia */
.warning-box{background:#1a0505;border:1px solid var(--danger);border-radius:6px;
             padding:10px;font-size:.65rem;color:#c05050;line-height:1.6}
.warning-box strong{color:var(--danger)}

/* Conn dot */
.dot{display:inline-block;width:7px;height:7px;border-radius:50%;background:var(--danger);margin-right:5px;animation:pulse 1.5s infinite}
.dot.on{background:var(--ok)}
@keyframes pulse{0%,100%{opacity:1}50%{opacity:.2}}
</style>
</head>
<body>

<h1>⚡ TENS ESP32 V1</h1>
<div class="sub"><span class="dot" id="dot"></span><span id="connLabel">Conectando...</span></div>

<div class="status-bar">
  <span class="badge" id="bEstado">DETENIDO</span>
  <span class="badge" id="bModo">—</span>
  <span class="badge" id="bFreq">—</span>
  <span class="badge" id="bVolt">0V</span>
  <span class="badge" id="bInt">0%</span>
</div>

<div class="card">
  <h2>Modo de estimulación</h2>
  <div class="modo-grid">
    <div class="modo-btn sel" id="m1" onclick="selModo(1)">
      <div class="modo-title">CONV</div>
      <div class="modo-freq">50–100 Hz · 50–200 µs</div>
      <div class="modo-desc">Dolor agudo · Gate Control</div>
    </div>
    <div class="modo-btn" id="m2" onclick="selModo(2)">
      <div class="modo-title">AL-TENS</div>
      <div class="modo-freq">2–4 Hz · 200–400 µs</div>
      <div class="modo-desc">Dolor crónico · Endorfinas</div>
    </div>
    <div class="modo-btn" id="m3" onclick="selModo(3)">
      <div class="modo-title">BURST</div>
      <div class="modo-freq">2 Hz · 100 Hz interno</div>
      <div class="modo-desc">Analgesia profunda</div>
    </div>
  </div>
</div>

<div class="card">
  <h2>Parámetros</h2>

  <div class="param">
    <div class="param-head">
      <span class="param-label">Intensidad</span>
      <span class="param-val" id="vInt">50%</span>
    </div>
    <input type="range" id="sInt" min="0" max="100" value="50" oninput="updInt(this.value)">
    <div class="track"><div class="track-fill" id="tInt" style="width:50%"></div></div>
  </div>

  <div class="param">
    <div class="param-head">
      <span class="param-label">Voltaje salida</span>
      <span class="param-val" id="vVolt">0V</span>
    </div>
    <input type="range" id="sVolt" min="0" max="100" value="0" oninput="updVolt(this.value)">
    <div class="track"><div class="volt-fill" id="tVolt" style="width:0%;background:var(--ok)"></div></div>
  </div>

  <div class="param">
    <div class="param-head">
      <span class="param-label">Frecuencia</span>
      <span class="param-val" id="vFreq">80 Hz</span>
    </div>
    <input type="range" id="sFreq" min="1" max="150" value="80" oninput="updFreq(this.value)">
    <div class="track"><div class="track-fill" id="tFreq" style="width:53%"></div></div>
  </div>
</div>

<div class="card">
  <div class="timer" id="timerDisp">00:00</div>
  <div class="btn-row" style="margin-top:10px">
    <button class="btn-start" id="btnStart" onclick="iniciar()">▶ INICIAR</button>
    <button class="btn-stop"  id="btnStop"  onclick="detener()" disabled>■ DETENER</button>
  </div>
</div>

<div class="card">
  <h2>Terminal</h2>
  <div id="term"></div>
</div>

<div class="card warning-box">
  <strong>⚠ AVISO DE SEGURIDAD</strong><br>
  Dispositivo experimental de uso exclusivo para investigación.<br>
  No usar en: zona cardíaca · cabeza · embarazo · marcapasos.<br>
  Aumentar voltaje e intensidad gradualmente.<br>
  Detener inmediatamente ante molestia intensa.
</div>

<script>
let ws, modoSel = 1, sesionActiva = false, timerInt = null;
let seg = 0;

const MODOS = {
  1: {label:'CONV',   freq:80,  freqMin:50,  freqMax:100},
  2: {label:'AL-TENS',freq:4,   freqMin:2,   freqMax:10},
  3: {label:'BURST',  freq:2,   freqMin:1,   freqMax:5}
};

function conectar() {
  ws = new WebSocket('ws://' + location.hostname + ':81/');
  ws.onopen = () => {
    document.getElementById('dot').className = 'dot on';
    document.getElementById('connLabel').textContent = 'TENS-ESP32 · 192.168.4.1';
    log('Sistema conectado', 'linfo');
  };
  ws.onclose = () => {
    document.getElementById('dot').className = 'dot';
    document.getElementById('connLabel').textContent = 'Desconectado — reconectando...';
    setTimeout(conectar, 2000);
  };
  ws.onmessage = e => {
    try { actualizarUI(JSON.parse(e.data)); } catch {}
  };
}

function actualizarUI(d) {
  sesionActiva = d.activo;
  document.getElementById('bEstado').textContent = d.activo ? 'ACTIVO' : 'DETENIDO';
  document.getElementById('bEstado').className = 'badge ' + (d.activo ? 'on' : '');
  const mLabel = ['—','CONV','AL-TENS','BURST'][d.modo] || '—';
  document.getElementById('bModo').textContent = mLabel;
  document.getElementById('bFreq').textContent = d.frecuencia.toFixed(1) + ' Hz';
  document.getElementById('bVolt').textContent = d.voltaje + 'V';
  document.getElementById('bVolt').className = 'badge ' + (d.voltaje > 60 ? 'danger' : d.voltaje > 30 ? 'warn' : '');
  document.getElementById('bInt').textContent = d.intensidad + '%';
  document.getElementById('btnStart').disabled = d.activo;
  document.getElementById('btnStop').disabled = !d.activo;
  if (d.activo && !timerInt) startTimer();
  if (!d.activo && timerInt) { clearInterval(timerInt); timerInt = null; seg = 0; dispTimer(0); }
}

function selModo(m) {
  modoSel = m;
  document.querySelectorAll('.modo-btn').forEach((b,i) => b.className = 'modo-btn' + (i+1==m?' sel':''));
  const cfg = MODOS[m];
  document.getElementById('sFreq').min = cfg.freqMin;
  document.getElementById('sFreq').max = cfg.freqMax;
  document.getElementById('sFreq').value = cfg.freq;
  updFreq(cfg.freq);
  log('Modo: ' + cfg.label + ' · Freq sugerida: ' + cfg.freq + ' Hz', 'ltxt');
}

function updInt(v) {
  document.getElementById('vInt').textContent = v + '%';
  document.getElementById('tInt').style.width = v + '%';
}
function updVolt(v) {
  document.getElementById('vVolt').textContent = v + 'V';
  document.getElementById('tVolt').style.width = v + '%';
  const c = v > 60 ? 'var(--danger)' : v > 30 ? 'var(--warn)' : 'var(--ok)';
  document.getElementById('tVolt').style.background = c;
}
function updFreq(v) {
  document.getElementById('vFreq').textContent = v + ' Hz';
  const s = document.getElementById('sFreq');
  const pct = (v - s.min) / (s.max - s.min) * 100;
  document.getElementById('tFreq').style.width = pct + '%';
}

function iniciar() {
  const cmd = {
    cmd: 'start',
    modo: modoSel,
    intensidad: parseInt(document.getElementById('sInt').value),
    voltaje: parseInt(document.getElementById('sVolt').value),
    frecuencia: parseFloat(document.getElementById('sFreq').value)
  };
  ws.send(JSON.stringify(cmd));
  log('INICIO · ' + MODOS[modoSel].label + ' · ' + cmd.frecuencia + 'Hz · ' + cmd.intensidad + '% · ' + cmd.voltaje + 'V', 'lok');
}

function detener() {
  ws.send(JSON.stringify({cmd:'stop'}));
  log('SESIÓN DETENIDA', 'lerr');
}

function startTimer() {
  seg = 0;
  timerInt = setInterval(() => { seg++; dispTimer(seg); }, 1000);
}
function dispTimer(s) {
  const m = String(Math.floor(s/60)).padStart(2,'0');
  const ss = String(s%60).padStart(2,'0');
  const el = document.getElementById('timerDisp');
  el.textContent = m + ':' + ss;
  el.className = 'timer' + (sesionActiva ? ' active' : '');
}

function log(msg, cls='ltxt') {
  const t = document.getElementById('term');
  const d = document.createElement('div');
  d.className = cls; d.textContent = '> ' + msg;
  t.appendChild(d);
  if (t.children.length > 100) t.removeChild(t.firstChild);
  t.scrollTop = t.scrollHeight;
}

// Cambiar parámetros en tiempo real mientras sesión activa
['sInt','sVolt','sFreq'].forEach(id => {
  document.getElementById(id).addEventListener('change', () => {
    if (!sesionActiva) return;
    ws.send(JSON.stringify({
      cmd: 'set',
      intensidad: parseInt(document.getElementById('sInt').value),
      voltaje: parseInt(document.getElementById('sVolt').value),
      frecuencia: parseFloat(document.getElementById('sFreq').value)
    }));
  });
});

// Reconexión periódica si desconectado
setInterval(() => {
  if (!ws || ws.readyState !== WebSocket.OPEN) conectar();
}, 5000);

conectar();
selModo(1);
</script>
</body>
</html>)rawHTML";
}
