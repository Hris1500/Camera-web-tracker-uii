/*
 * Pan-tilt: eje X (pan) con motor paso a paso 28BYJ-48 + ULN2003, eje Y (tilt) con servo SG90.
 * Controlado por el PC (seguidor.py / calibrar.py). Placa: Arduino UNO / Nano (ATmega328P).
 *
 * Todos los ángulos que viajan por el puerto serie son RELATIVOS AL CENTRO (0 = mirando al frente):
 *   - Pan: el Arduino cuenta los pasos. El 0 es donde estaba al arrancar o al pulsar "z" en calibrar.py.
 *   - Tilt: el servo tiene posición absoluta; su centro (ángulo físico) se guarda en EEPROM con "t".
 *
 * Protocolo serie, 115200 baudios, una orden por línea ('\n'):
 *   PC -> Arduino
 *     P,<pan>,<tilt>   ángulo objetivo en DÉCIMAS de grado, dentro de los límites
 *     R,<pan>,<tilt>   igual pero ignorando los límites (pan ±360°, servo 0-180° físicos): para calibrar
 *     L,<panMin>,<panMax>,<tiltMin>,<tiltMax>   guarda los límites (grados) en EEPROM
 *     Z                la posición actual del PAN pasa a ser el 0
 *     T                la posición actual del SERVO pasa a ser el centro del tilt (se guarda en EEPROM)
 *     C                volver al centro (0, 0)
 *     S                parar donde esté
 *     M0 | M1 | M2     modo: 0 libre, 1 fijado, 2 perdido (LEDs)
 *     ?                vuelve a enviar READY
 *   Arduino -> PC
 *     READY,PASO,<panMin>,<panMax>,<tiltMin>,<tiltMax>   al arrancar y al cambiar límites/centro
 *     A,<pan>,<tilt>   ángulo real actual, décimas de grado, cada 50 ms
 *     IR,<0|1>         cambio en el sensor PIR
 *     ERR,L | ERR,T    orden rechazada (límites imposibles)
 */
#include <Servo.h>
#include <EEPROM.h>

// ---------- Pines ----------
const uint8_t PAN_PINES[4] = {8, 9, 10, 11};  // ULN2003: IN1, IN2, IN3, IN4
const uint8_t PIN_SERVO = 5;                  // señal (cable naranja) del SG90
const uint8_t LED_FREE = A1;   // verde: modo libre
const uint8_t LED_LOCK = A2;   // rojo: objetivo fijado
const uint8_t LED_LOST = A3;   // amarillo: objetivo perdido (parpadea)
const uint8_t PIN_PIR  = 2;    // PIR opcional (HC-SR501)

// ---------- Paso a paso (pan) ----------
// Medio paso: 4096 pasos por vuelta (el real es ~4076; la diferencia la corrige la cámara).
const float PASOS_GRADO = 4096.0 / 360.0;
const float PAN_VEL = 800.0;     // pasos/s (~70°/s): más rápido el 28BYJ-48 pierde pasos
const float PAN_VMIN = 60.0;     // pasos/s para arrancar sin esperar
const float PAN_ACC = 1500.0;    // pasos/s²
const unsigned long REPOSO_MS = 1000;  // parado este tiempo -> bobinas apagadas (no se calienta)
const uint8_t SECUENCIA[8] = {0b0001, 0b0011, 0b0010, 0b0110, 0b0100, 0b1100, 0b1000, 0b1001};

// ---------- Servo (tilt) ----------
const int US_0 = 544, US_180 = 2400;       // pulso a 0° y 180° físicos
const float TILT_VEL = 120.0, TILT_ACC = 400.0;  // °/s y °/s²

const unsigned long TIMEOUT_PC = 3000;  // sin datos del PC -> modo libre (se queda quieto)

struct Config {
  uint8_t magia;
  int16_t panMin, panMax, tiltMin, tiltMax;  // relativos al centro
  int16_t tiltCentro;                        // ángulo físico del servo que es "el frente"
};
const uint8_t MAGIA = 0xD7;
Config cfg = {MAGIA, -90, 90, -40, 40, 90};

bool validos(const Config &c) {
  return c.panMin >= -360 && c.panMax <= 360 && c.panMin <= 0 && c.panMax >= 0 && c.panMax - c.panMin >= 10 &&
         c.tiltCentro >= 0 && c.tiltCentro <= 180 && c.tiltMin <= 0 && c.tiltMax >= 0 &&
         c.tiltCentro + c.tiltMin >= 0 && c.tiltCentro + c.tiltMax <= 180 && c.tiltMax - c.tiltMin >= 10;
}

// ---------------------- Pan: paso a paso ----------------------
struct Pan {
  long pos, obj, lo, hi;   // pasos
  float vel;               // pasos/s con signo
  unsigned long tPaso, tQuieto;
  bool energizado;

  void init() {
    pos = obj = 0; vel = 0; tPaso = micros(); tQuieto = millis();
    for (uint8_t i = 0; i < 4; i++) pinMode(PAN_PINES[i], OUTPUT);
    apaga();
  }
  void limites(int minGr, int maxGr) {
    lo = lround(minGr * PASOS_GRADO); hi = lround(maxGr * PASOS_GRADO);
    obj = constrain(obj, lo, hi);
  }
  void objetivo(float gr) { obj = constrain(lround(gr * PASOS_GRADO), lo, hi); }
  void objetivoLibre(float gr) { obj = lround(constrain(gr, -360, 360) * PASOS_GRADO); }
  float grados() { return pos / PASOS_GRADO; }
  void para() { obj = pos; vel = 0; }

  void bobinas() {
    uint8_t s = SECUENCIA[pos & 7];  // & 7 vale también con pos negativo (complemento a 2)
    for (uint8_t i = 0; i < 4; i++) digitalWrite(PAN_PINES[i], (s >> i) & 1);
    energizado = true;
  }
  void apaga() {
    for (uint8_t i = 0; i < 4; i++) digitalWrite(PAN_PINES[i], LOW);
    energizado = false;
  }

  // Rampa trapezoidal: nunca más rápido de lo que permite frenar justo en el objetivo.
  void control(float dt) {
    long err = obj - pos;
    float vDes = 0;
    if (err != 0) {
      vDes = max(min(PAN_VEL, (float)sqrt(2.0 * PAN_ACC * labs(err))), PAN_VMIN);
      if (err < 0) vDes = -vDes;
    }
    vel += constrain(vDes - vel, -PAN_ACC * dt, PAN_ACC * dt);
    if (err == 0 && fabs(vel) <= PAN_ACC * dt + PAN_VMIN) vel = 0;
    if (vel != 0 && fabs(vel) < PAN_VMIN) vel = vel > 0 ? PAN_VMIN : -PAN_VMIN;
  }

  void paso(unsigned long ahoraUs, unsigned long ahoraMs) {
    if (vel == 0) {
      tPaso = ahoraUs;
      if (energizado && ahoraMs - tQuieto > REPOSO_MS) apaga();
      return;
    }
    tQuieto = ahoraMs;
    if (ahoraUs - tPaso >= (unsigned long)(1e6 / fabs(vel))) {
      tPaso = ahoraUs;
      pos += vel > 0 ? 1 : -1;
      bobinas();
    } else if (!energizado) {
      bobinas();  // recupera el par antes del primer paso
    }
  }
};

// ---------------------- Tilt: servo ----------------------
struct Tilt {
  Servo servo;
  float pos, vel, tgt;   // grados FÍSICOS del servo (0-180)
  int lo, hi;            // límites físicos

  void init(int centro) {
    pos = tgt = centro; vel = 0;
    servo.attach(PIN_SERVO, US_0, US_180);
    escribe();
  }
  void limites(int loFis, int hiFis) { lo = loFis; hi = hiFis; tgt = constrain(tgt, lo, hi); }
  void objetivo(float fis) { tgt = constrain(fis, lo, hi); }
  void objetivoLibre(float fis) { tgt = constrain(fis, 0, 180); }
  void para() { tgt = pos; vel = 0; }

  void paso(float dt) {
    float err = tgt - pos;
    if (fabs(err) < 0.05 && fabs(vel) < 1.0) { pos = tgt; vel = 0; escribe(); return; }
    float vDes = min(TILT_VEL, (float)sqrt(2.0 * TILT_ACC * fabs(err)));
    if (err < 0) vDes = -vDes;
    vel += constrain(vDes - vel, -TILT_ACC * dt, TILT_ACC * dt);
    pos += vel * dt;
    if ((tgt - pos) * err < 0) { pos = tgt; vel = 0; }  // se pasó: fija en el objetivo
    escribe();
  }
  // writeMicroseconds da ~0.1° de resolución frente a 1° de write().
  void escribe() { servo.writeMicroseconds(US_0 + (long)(pos * 10 + 0.5) * (US_180 - US_0) / 1800); }
};

Pan pan;
Tilt tilt;
uint8_t modo = 0;
unsigned long tCtrl = 0, tCmd = 0, tPir = 0, tRep = 0;
int8_t pirPrev = -1;

char buf[32];
uint8_t n = 0;
bool desborde = false;

void aplicaConfig() {
  pan.limites(cfg.panMin, cfg.panMax);
  tilt.limites(cfg.tiltCentro + cfg.tiltMin, cfg.tiltCentro + cfg.tiltMax);
}

void setModo(uint8_t m) {
  modo = m;
  digitalWrite(LED_FREE, m == 0);
  digitalWrite(LED_LOCK, m == 1);
  if (m != 2) digitalWrite(LED_LOST, LOW);
}

void enviaReady() {
  Serial.print(F("READY,PASO,"));
  Serial.print(cfg.panMin);  Serial.print(',');
  Serial.print(cfg.panMax);  Serial.print(',');
  Serial.print(cfg.tiltMin); Serial.print(',');
  Serial.println(cfg.tiltMax);
}

void procesaLinea() {
  tCmd = millis();
  int a, b, c, d;
  if (buf[0] == 'P' && sscanf(buf, "P,%d,%d", &a, &b) == 2) {
    pan.objetivo(a / 10.0);
    tilt.objetivo(cfg.tiltCentro + b / 10.0);
  } else if (buf[0] == 'R' && sscanf(buf, "R,%d,%d", &a, &b) == 2) {
    pan.objetivoLibre(a / 10.0);
    tilt.objetivoLibre(cfg.tiltCentro + b / 10.0);
  } else if (buf[0] == 'L' && sscanf(buf, "L,%d,%d,%d,%d", &a, &b, &c, &d) == 4) {
    Config nuevo = cfg;
    nuevo.panMin = a; nuevo.panMax = b; nuevo.tiltMin = c; nuevo.tiltMax = d;
    if (validos(nuevo)) {
      cfg = nuevo;
      EEPROM.put(0, cfg);  // put solo reescribe los bytes que cambian
      aplicaConfig();
      enviaReady();
    } else {
      Serial.println(F("ERR,L"));
    }
  } else if (buf[0] == 'Z') {
    pan.pos = pan.obj = 0; pan.vel = 0;
  } else if (buf[0] == 'T') {
    // El servo pasa a tener su centro aquí; los límites se recortan para no salirse de 0-180.
    Config nuevo = cfg;
    nuevo.tiltCentro = lround(tilt.pos);
    nuevo.tiltMin = max(cfg.tiltMin, -nuevo.tiltCentro);
    nuevo.tiltMax = min(cfg.tiltMax, 180 - nuevo.tiltCentro);
    if (validos(nuevo)) {
      cfg = nuevo;
      EEPROM.put(0, cfg);
      tilt.pos = tilt.tgt = cfg.tiltCentro; tilt.vel = 0;
      aplicaConfig();
      enviaReady();
    } else {
      Serial.println(F("ERR,T"));
    }
  } else if (buf[0] == 'C') {
    pan.objetivo(0);
    tilt.objetivo(cfg.tiltCentro);
  } else if (buf[0] == 'S') {
    pan.para();
    tilt.para();
  } else if (buf[0] == 'M' && buf[1] >= '0' && buf[1] <= '2') {
    setModo(buf[1] - '0');
  } else if (buf[0] == '?') {
    enviaReady();
  }
}

void leeSerie() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      buf[n] = 0;
      if (n > 0 && !desborde) procesaLinea();  // línea demasiado larga = corrupta, se descarta
      n = 0; desborde = false;
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = ch;
    } else {
      desborde = true;
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_FREE, OUTPUT);
  pinMode(LED_LOCK, OUTPUT);
  pinMode(LED_LOST, OUTPUT);
  pinMode(PIN_PIR, INPUT);

  Config e;
  EEPROM.get(0, e);
  if (e.magia == MAGIA && validos(e)) cfg = e;

  pan.init();
  tilt.init(cfg.tiltCentro);
  aplicaConfig();
  setModo(0);
  enviaReady();
  tCmd = tCtrl = millis();
}

void loop() {
  leeSerie();
  unsigned long ahoraUs = micros();
  unsigned long ahora = millis();

  pan.paso(ahoraUs, ahora);

  if (ahora - tCtrl >= 2) {
    float dt = (ahora - tCtrl) / 1000.0;
    tCtrl = ahora;
    pan.control(dt);
    tilt.paso(dt);
    if (modo == 2) digitalWrite(LED_LOST, (ahora / 125) % 2);
  }

  if (ahora - tRep >= 50) {
    tRep = ahora;
    Serial.print(F("A,"));
    Serial.print(lround(pan.grados() * 10));
    Serial.print(',');
    Serial.println(lround((tilt.pos - cfg.tiltCentro) * 10));
  }

  if (modo != 0 && ahora - tCmd > TIMEOUT_PC) setModo(0);  // PC caído: se queda donde está

  if (ahora - tPir >= 50) {
    tPir = ahora;
    int8_t p = digitalRead(PIN_PIR);
    if (p != pirPrev) {
      pirPrev = p;
      Serial.print(F("IR,"));
      Serial.println(p);
    }
  }
}
