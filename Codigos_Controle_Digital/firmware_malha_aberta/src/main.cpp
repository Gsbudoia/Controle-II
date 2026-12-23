// Ensaio ao degrau em malha aberta - ESP32
#include <Arduino.h> + PICDEM Mechatronics
const int PIN_P1 = 25;     // J1-P1
const int PIN_N2 = 26;     // J1-N2
const int PIN_SENSOR = 27; // J7, via divisor ou buffer (nunca 5 V direto)

const uint32_t TS_US = 20000;          // Ts = 20 ms
const float PULSOS_POR_VOLTA = 1.0;    // AJUSTE: conte as fendas/pas do disco
const uint32_t PWM_HZ = 500;
const int PWM_BITS = 10;

volatile uint32_t ticks = 0, nPulsos = 0, tPulso = 0;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
hw_timer_t *timer = NULL;

void IRAM_ATTR isrTimer() { ticks++; }

// leitura analogica com histerese (o nivel alto do sensor chega com ~1,9 V)
void lerSensor() {
  static bool alto = false;
  static int cont = 0;
  int mv = analogReadMilliVolts(PIN_SENSOR);
  bool mudou = alto ? (mv < 700) : (mv > 1400);
  if (!mudou) { cont = 0; return; }
  if (++cont < 3) return;              // 3 leituras seguidas
  cont = 0;
  alto = !alto;
  uint32_t t = micros();
  if (alto && t - tPulso > 1000) { nPulsos++; tPulso = t; }
}

bool rodando = false;
uint32_t k = 0, nAnt = 0, tAnt = 0;
float y = 0;

// velocidade em rev/s pelo tempo entre pulsos
float lerVelocidade() {
  portENTER_CRITICAL(&mux);
  uint32_t n = nPulsos, t = tPulso;
  portEXIT_CRITICAL(&mux);
  uint32_t agora = micros();
  if (n != nAnt) {
    if (tAnt != 0) y = (n - nAnt) * 1e6f / ((t - tAnt) * PULSOS_POR_VOLTA);
    nAnt = n; tAnt = t;
  } else if (tAnt == 0 || agora - tAnt > 200000) {
    y = 0; tAnt = 0;
  } else {
    float maximo = 1e6f / ((agora - tAnt) * PULSOS_POR_VOLTA);
    if (y > maximo) y = maximo;
  }
  return y;
}

// degraus de duty (0 a 1): 1 s parado, depois 3 s em cada nivel
float perfil(uint32_t k) {
  float s = k * (TS_US / 1e6f);
  if (s < 1)  return 0.0;
  if (s < 4)  return 0.7;
  if (s < 7)  return 0.9;
  if (s < 10) return 0.8;
  return -1;  // fim
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
const int PWM_ALVO = PIN_N2;
#else
const int PWM_ALVO = 0;  // canal LEDC
#endif
void aplicar(float u) { ledcWrite(PWM_ALVO, (uint32_t)(u * ((1 << PWM_BITS) - 1))); }

void parar() {
  aplicar(0);
  digitalWrite(PIN_P1, LOW);
  rodando = false;
  Serial.println("FIM");
}

void setup() {
  pinMode(PIN_P1, OUTPUT);
  digitalWrite(PIN_P1, LOW);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_N2, PWM_HZ, PWM_BITS);
#else
  ledcSetup(PWM_ALVO, PWM_HZ, PWM_BITS);
  ledcAttachPin(PIN_N2, PWM_ALVO);
#endif
  aplicar(0);
  pinMode(PIN_SENSOR, INPUT);
  Serial.begin(115200);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  timer = timerBegin(1000000);
  timerAttachInterrupt(timer, &isrTimer);
  timerAlarm(timer, TS_US, true, 0);
#else
  timer = timerBegin(0, 80, true);  // 1 MHz
  timerAttachInterrupt(timer, &isrTimer, true);
  timerAlarmWrite(timer, TS_US, true);
  timerAlarmEnable(timer);
#endif
}

void loop() {
  lerSensor();
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'g') { k = 0; y = 0; tAnt = 0; nAnt = nPulsos; ticks = 0; rodando = true; digitalWrite(PIN_P1, HIGH); }
    if (c == 's') parar();
  }
  if (ticks == 0) return;          // (1) espera o timer
  ticks = 0;
  if (!rodando) return;
  float yk = lerVelocidade();      // (2) le o sensor
  float u = perfil(k);             // (3) calcula u[k]
  if (u < 0) { parar(); return; }
  aplicar(u);                      // (4) atua
  Serial.printf("%lu,0,%.3f,%.3f\n", (unsigned long)k, yk, u);  // (5) telemetria k,r,y,u
  k++;
}
