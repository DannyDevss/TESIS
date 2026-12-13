// Firmware de alimentación del robot (ESP32-S3).
//
// Hace la precarga automática del bus de los motores y mide la batería:
//   - Mide V_BAT (antes de K1) y V_BUS (después de K1) con divisores 180k/10k.
//   - Botón SW1: pulsación CORTA estando desarmado = armar (precarga + K1).
//                MANTENER 3 s estando armado = pedir apagado a la Pi.
//                MANTENER 3 s estando bloqueado = desbloquear.
//   - Secuencia: cierra K2 (precarga por R_pre) -> espera V_BUS >= 0,9·V_BAT
//     -> cierra K1 -> 100 ms -> abre K2.  Aborta por cortocircuito o tiempo.
//   - Buzzer con sonidos propios: encendido, puesta en marcha (armado),
//     apagado (K1 abierto), error y aviso. Fuera de esos sonidos, el buzzer
//     obedece a ROS (/cmd_buzzer), igual que la luz (/cmd_light).
//   - LED "Pi lista": espera el latido de la Raspberry. Sin él no se puede
//     armar (REQUIERE_PI): un toque antes de tiempo da un aviso, no una falla.
//
// Protocolo serie (JSON, una línea por mensaje, 115200 baudios), compatible con
// src/ugv_bridge/ugv_bridge/esp32_bridge_node.py:
//   ESP32 -> Pi, 10 Hz:
//     {"v_adc":2.871,"v_bat":54.55,"v_bus":54.40,"estado":"ARMADO","k1":1,"k2":0,
//      "pide_apagado":0,"fallas":0,"falla":""}
//     v_adc = voltaje en el pin de V_BAT (el nodo actual lo multiplica por 19).
//   Pi -> ESP32:
//     {"light":1}  {"buzzer":0}      luz / buzzer
//     {"cmd":"desarmar"}             abrir K1 (la Pi ya dejó los motores en IDLE)
//     {"pi":1}                       latido cada 1 s: la Raspberry está lista
//
// Placa: ESP32-S3 (FQBN esp32:esp32:esp32s3, core 3.3.x).
//   Puerto "COM"/UART (aparece como /dev/ttyUSB0 en la Pi): opciones por defecto.
//   Puerto "USB" nativo (/dev/ttyACM0): compilar con "USB CDC On Boot: Enabled"
//   (FQBN esp32:esp32:esp32s3:CDCOnBoot=cdc) y cambiar el puerto en el nodo.
//
// Pines, polaridad del relé, factores y tiempos: config.h.

#include <Arduino.h>
#include <driver/gpio.h>
#include <string.h>
#include <stdlib.h>
#include "config.h"
#include "tipos.h"

// ============================================================================
// Estado
// ============================================================================
static const char *nombreEstado(Estado e) {
  switch (e) {
    case Estado::DESARMADO:    return "DESARMADO";
    case Estado::PRECARGANDO:  return "PRECARGANDO";
    case Estado::CERRANDO_K1:  return "CERRANDO_K1";
    case Estado::ARMADO:       return "ARMADO";
    case Estado::APAGANDO:     return "APAGANDO";
    case Estado::ESPERA_FALLA: return "ESPERA_FALLA";
    case Estado::BLOQUEADO:    return "BLOQUEADO";
  }
  return "?";
}

static Estado estado = Estado::DESARMADO;
static uint32_t t_estado = 0;          // millis() al entrar al estado actual
static const char *ultima_falla = "";  // motivo de la última falla o aviso
static uint32_t t_aviso = 0;           // aviso sin contar intento (LED rápido 3 s)
static bool hay_aviso = false;
static uint8_t fallas_seguidas = 0;

static bool k1_on = false, k2_on = false;
static float v_pin_bat = 0, v_bat = 0, v_bus = 0;
static uint32_t t_pi = 0;          // millis() del último latido de la Pi
static bool pi_vista = false;      // se recibió al menos un latido desde el arranque
static uint32_t t_bus_bajo = 0;        // desde cuándo V_BUS está bajo estando ARMADO
static bool bus_bajo = false;

// ============================================================================
// Salidas
// ============================================================================
static int nivelK2(bool on) { return (on == K2_ACTIVO_EN_ALTO) ? HIGH : LOW; }

static void escribirK2(bool on) { k2_on = on; digitalWrite(PIN_K2, nivelK2(on)); }
static void escribirK1(bool on) { k1_on = on; digitalWrite(PIN_K1, on ? HIGH : LOW); }

// Deja el nivel de reposo en el registro ANTES de habilitar la salida, para que
// no haya ni un pulso que cierre K1 o K2 al arrancar.
static void salidaSegura(int pin, int nivel_reposo) {
  gpio_set_level((gpio_num_t)pin, nivel_reposo);
  pinMode(pin, OUTPUT);
  digitalWrite(pin, nivel_reposo);
}

static void abrirTodo() { escribirK1(false); escribirK2(false); }

static void cambiar(Estado nuevo) {
  estado = nuevo;
  t_estado = millis();
  bus_bajo = false;
}

// ============================================================================
// Buzzer: secuenciador NO bloqueante (nunca usa delay; la precarga sigue
// corriendo mientras suena).
// ============================================================================
//                                     on   off  frec
static const Paso SON_ENCENDIDO[] = {{ 80,   0, 2000}};                 // 1 bip corto
static const Paso SON_MARCHA[]    = {{ 80,  60, 2000}, { 80,  60, 2600},
                                     {200,   0, 3200}};                 // 3 bips ascendentes
static const Paso SON_APAGADO[]   = {{150,  60, 2600}, {300,   0, 1600}}; // 2 tonos descendentes
static const Paso SON_ERROR[]     = {{300, 150, 1200}, {300, 150, 1200},
                                     {300,   0, 1200}};                 // 3 bips largos graves
static const Paso SON_AVISO[]     = {{500,   0, 1000}};                 // 1 bip largo grave

static const Paso *son_actual = nullptr;
static uint8_t son_n = 0, son_i = 0;
static bool son_en_on = false;
static uint32_t t_son = 0;
static bool buzzer_pi = false;     // último /cmd_buzzer recibido
static uint32_t t_recordatorio = 0;

static void buzzerSonar(uint16_t frec) {
  if (BUZZER_PASIVO) ledcWriteTone(PIN_BUZZER, frec);
  else digitalWrite(PIN_BUZZER, HIGH);
}
static void buzzerCallar() {
  if (BUZZER_PASIVO) ledcWriteTone(PIN_BUZZER, 0);
  else digitalWrite(PIN_BUZZER, LOW);
}

static void reproducir(const Paso *seq, uint8_t n) {
  son_actual = seq; son_n = n; son_i = 0;
  son_en_on = true; t_son = millis();
  buzzerSonar(seq[0].frec_hz);
}
#define REPRODUCIR(s) reproducir((s), sizeof(s) / sizeof((s)[0]))

static void actualizarBuzzer() {
  if (son_actual == nullptr) {                 // sin sonido propio: manda ROS
    static bool ultimo = false;
    if (buzzer_pi != ultimo) {
      ultimo = buzzer_pi;
      if (buzzer_pi) buzzerSonar(BUZZER_FREC_HZ); else buzzerCallar();
    }
    return;
  }
  const Paso &p = son_actual[son_i];
  const uint32_t dt = millis() - t_son;
  if (son_en_on && dt >= p.on_ms) {
    buzzerCallar(); son_en_on = false; t_son = millis();
  } else if (!son_en_on && dt >= p.off_ms) {
    if (++son_i >= son_n) {                    // terminó: vuelve al estado de ROS
      son_actual = nullptr;
      if (buzzer_pi) buzzerSonar(BUZZER_FREC_HZ);
      return;
    }
    son_en_on = true; t_son = millis();
    buzzerSonar(son_actual[son_i].frec_hz);
  }
}

// Falla durante un intento: cuenta para el bloqueo.
static void abortar(const char *motivo) {
  abrirTodo();
  ultima_falla = motivo;
  hay_aviso = false;
  if (fallas_seguidas < 255) fallas_seguidas++;
  cambiar(fallas_seguidas >= MAX_FALLAS_SEGUIDAS ? Estado::BLOQUEADO
                                                 : Estado::ESPERA_FALLA);
  REPRODUCIR(SON_ERROR);
  t_recordatorio = millis();
}

// Aviso sin intento (no se cerró nada): no cuenta para el bloqueo.
static void avisar(const char *motivo) {
  ultima_falla = motivo;
  hay_aviso = true;
  t_aviso = millis();
  REPRODUCIR(SON_AVISO);
}

static bool piLista() {
  return pi_vista && (millis() - t_pi < T_PI_TIMEOUT_MS);
}

static void desarmar() {
  if (k1_on) REPRODUCIR(SON_APAGADO);  // solo si de verdad se corta la potencia
  abrirTodo();
  cambiar(Estado::DESARMADO);
}

// ============================================================================
// Medición
// ============================================================================
static float leerPin(int pin) {
  uint32_t acc = 0;
  for (int i = 0; i < N_MUESTRAS; i++) acc += analogReadMilliVolts(pin);
  return acc / (float)N_MUESTRAS / 1000.0f;  // voltios en el pin
}

static void medir() {
  v_pin_bat = leerPin(PIN_V_BAT);
  v_bat = v_pin_bat * FACTOR_V_BAT;
  v_bus = leerPin(PIN_V_BUS) * FACTOR_V_BUS;
}

// ============================================================================
// Botón: devuelve un evento por vez
// ============================================================================

static Evento leerBoton() {
  static bool estable = false;     // true = apretado (estado sin rebote)
  static bool ultima = false;
  static uint32_t t_cambio = 0, t_presion = 0;
  static bool larga_disparada = false;

  const uint32_t ahora = millis();
  const bool lectura = (digitalRead(PIN_BOTON) == LOW);  // pull-up: apretado = LOW
  if (lectura != ultima) { ultima = lectura; t_cambio = ahora; }
  if (ahora - t_cambio < T_ANTIRREBOTE_MS) return Evento::NADA;

  if (lectura != estable) {
    estable = lectura;
    if (estable) {                     // se apretó
      t_presion = ahora;
      larga_disparada = false;
    } else if (!larga_disparada && ahora - t_presion < T_CORTA_MAX_MS) {
      return Evento::CORTA;            // se soltó rápido
    }
  }
  // La larga se dispara a los 3 s, sin esperar a que se suelte.
  if (estable && !larga_disparada && ahora - t_presion >= T_LARGA_MS) {
    larga_disparada = true;
    return Evento::LARGA;
  }
  return Evento::NADA;
}

// ============================================================================
// Máquina de estados
// ============================================================================
static void iniciarArmado() {
  if (REQUIERE_PI && !piLista()) { avisar("pi_no_lista"); return; }
  if (v_bat < V_BAT_MIN) { avisar("sin_bateria"); return; }
  hay_aviso = false;
  ultima_falla = "";
  if (v_bus >= UMBRAL_PRECARGA * v_bat) {
    // El bus ya está cargado (p. ej. se apagó hace poco): no hace falta precargar.
    escribirK1(true);
    cambiar(Estado::CERRANDO_K1);
    return;
  }
  escribirK2(true);
  cambiar(Estado::PRECARGANDO);
}

static void actualizar(Evento ev) {
  const uint32_t dt = millis() - t_estado;

  switch (estado) {
    case Estado::DESARMADO:
      if (ev == Evento::CORTA) iniciarArmado();
      break;

    case Estado::PRECARGANDO:
      if (ev == Evento::LARGA) { desarmar(); avisar("cancelado"); break; }
      if (v_bat < V_BAT_MIN)                      { abortar("sin_bateria"); break; }
      if (v_bus >= UMBRAL_PRECARGA * v_bat) {
        escribirK1(true);
        cambiar(Estado::CERRANDO_K1);
        break;
      }
      if (dt >= T_CORTO_MS && v_bus < UMBRAL_CORTO * v_bat) { abortar("cortocircuito"); break; }
      if (dt >= T_PRECARGA_MAX_MS)                { abortar("precarga_lenta"); break; }
      break;

    case Estado::CERRANDO_K1:
      if (dt >= T_SOLAPE_MS) {
        escribirK2(false);
        fallas_seguidas = 0;
        cambiar(Estado::ARMADO);
        REPRODUCIR(SON_MARCHA);
      }
      break;

    case Estado::ARMADO:
    case Estado::APAGANDO: {
      // Vigilancia del bus: con K1 cerrado, V_BUS ≈ V_BAT.
      if (v_bat < V_BAT_MIN) { abortar("sin_bateria"); break; }
      const bool bajo = v_bus < UMBRAL_BUS_CAIDO * v_bat;
      if (bajo && !bus_bajo) { bus_bajo = true; t_bus_bajo = millis(); }
      if (!bajo) bus_bajo = false;
      if (bus_bajo && millis() - t_bus_bajo >= T_BUS_CAIDO_MS) { abortar("bus_caido"); break; }

      if (estado == Estado::ARMADO) {
        if (ev == Evento::LARGA) cambiar(Estado::APAGANDO);  // pide_apagado = 1
      } else {
        if (ev == Evento::CORTA) cambiar(Estado::ARMADO);    // cancelar el apagado
        else if (dt >= T_APAGADO_MAX_MS) { desarmar(); avisar("apagado_sin_pi"); }
      }
      break;
    }

    case Estado::ESPERA_FALLA:
      if (dt >= T_ENFRIAMIENTO_MS) cambiar(Estado::DESARMADO);
      break;

    case Estado::BLOQUEADO:
      // Recuerda el bloqueo cada 10 s hasta que alguien lo atienda.
      if (millis() - t_recordatorio >= T_RECORDATORIO_BLOQUEO_MS) {
        REPRODUCIR(SON_ERROR);
        t_recordatorio = millis();
      }
      if (ev == Evento::LARGA) {
        fallas_seguidas = 0;
        ultima_falla = "";
        cambiar(Estado::DESARMADO);
      }
      break;
  }
}

// ============================================================================
// LED del botón
// ============================================================================
static void actualizarLed() {
  const uint32_t t = millis();
  bool on = false;
  switch (estado) {
    case Estado::DESARMADO:
      on = hay_aviso && (t - t_aviso < 3000) && ((t / 100) % 2);  // aviso: rápido 3 s
      break;
    case Estado::PRECARGANDO:
    case Estado::CERRANDO_K1:  on = (t / 500) % 2; break;   // lento
    case Estado::ARMADO:       on = true;          break;   // fijo
    case Estado::APAGANDO:     on = (t / 250) % 2; break;   // medio
    case Estado::ESPERA_FALLA:
    case Estado::BLOQUEADO:    on = (t / 100) % 2; break;   // rápido
  }
  digitalWrite(PIN_LED, on ? HIGH : LOW);

  // LED "Pi lista": lento = esperando que arranque, fijo = lista,
  // rápido = se perdió el latido después de haberla visto.
  bool pi_on;
  if (piLista())     pi_on = true;
  else if (pi_vista) pi_on = (t / 100) % 2;
  else               pi_on = (t / 500) % 2;
  digitalWrite(PIN_LED_PI, pi_on ? HIGH : LOW);
}

// ============================================================================
// Serie
// ============================================================================
// Busca "clave": <entero> en una línea JSON simple. Sin librerías externas.
static bool jsonEntero(const char *s, const char *clave, int &valor) {
  char patron[24];
  snprintf(patron, sizeof(patron), "\"%s\"", clave);
  const char *p = strstr(s, patron);
  if (!p) return false;
  p = strchr(p + strlen(patron), ':');
  if (!p) return false;
  valor = atoi(p + 1);
  return true;
}

static bool jsonTexto(const char *s, const char *clave, const char *esperado) {
  char patron[24];
  snprintf(patron, sizeof(patron), "\"%s\"", clave);
  const char *p = strstr(s, patron);
  if (!p) return false;
  p = strchr(p + strlen(patron), ':');
  if (!p) return false;
  p = strchr(p, '"');
  if (!p) return false;
  return strncmp(p + 1, esperado, strlen(esperado)) == 0 &&
         p[1 + strlen(esperado)] == '"';
}

static void procesarLinea(const char *linea) {
  int v;
  if (jsonEntero(linea, "pi", v) && v) { t_pi = millis(); pi_vista = true; }
  if (jsonEntero(linea, "light", v))  digitalWrite(PIN_LUZ, v ? HIGH : LOW);
  if (jsonEntero(linea, "buzzer", v)) buzzer_pi = (v != 0);  // lo aplica actualizarBuzzer()
  if (jsonTexto(linea, "cmd", "desarmar")) {
    // La Pi confirma que los motores quedaron en IDLE: se puede abrir K1.
    if (estado == Estado::ARMADO || estado == Estado::APAGANDO ||
        estado == Estado::PRECARGANDO || estado == Estado::CERRANDO_K1) {
      desarmar();
    }
  }
}

static void leerSerie() {
  static char buf[128];
  static size_t n = 0;
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (n > 0) { buf[n] = '\0'; procesarLinea(buf); n = 0; }
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = c;
    } else {
      n = 0;  // línea demasiado larga: se descarta
    }
  }
}

static void enviarTelemetria() {
  char linea[200];
  snprintf(linea, sizeof(linea),
           "{\"v_adc\":%.3f,\"v_bat\":%.2f,\"v_bus\":%.2f,\"estado\":\"%s\","
           "\"k1\":%d,\"k2\":%d,\"pide_apagado\":%d,\"fallas\":%u,\"falla\":\"%s\","
           "\"pi\":%d}",
           v_pin_bat, v_bat, v_bus, nombreEstado(estado), k1_on ? 1 : 0, k2_on ? 1 : 0,
           estado == Estado::APAGANDO ? 1 : 0, (unsigned)fallas_seguidas, ultima_falla,
           piLista() ? 1 : 0);
  Serial.println(linea);
}

// ============================================================================
void setup() {
  // Lo PRIMERO: K1 y K2 abiertos, antes de cualquier otra cosa.
  salidaSegura(PIN_K1, LOW);
  salidaSegura(PIN_K2, nivelK2(false));
  k1_on = k2_on = false;

  salidaSegura(PIN_LED, LOW);
  salidaSegura(PIN_LED_PI, LOW);
  salidaSegura(PIN_LUZ, LOW);
  salidaSegura(PIN_BUZZER, LOW);
  pinMode(PIN_BOTON, INPUT_PULLUP);
  if (BUZZER_PASIVO) ledcAttach(PIN_BUZZER, BUZZER_FREC_HZ, 10);  // PWM para el tono

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_V_BAT, ADC_11db);  // rango ≈ 0–3,1 V (54,6 V / 19 = 2,87 V)
  analogSetPinAttenuation(PIN_V_BUS, ADC_11db);

  Serial.begin(BAUDIOS);
  medir();
  cambiar(Estado::DESARMADO);
  REPRODUCIR(SON_ENCENDIDO);
}

void loop() {
  static uint32_t t_adc = 0, t_tele = 0;
  const uint32_t ahora = millis();

  if (ahora - t_adc >= PERIODO_ADC_MS) { t_adc = ahora; medir(); }
  leerSerie();
  actualizar(leerBoton());
  actualizarLed();
  actualizarBuzzer();
  if (ahora - t_tele >= PERIODO_TELEMETRIA_MS) { t_tele = ahora; enviarTelemetria(); }
}
