// Configuración del firmware de alimentación (ESP32-S3).
// Todo lo que depende del hardware real está aquí: pines, polaridades,
// factores de los divisores y tiempos de la secuencia de precarga.
#pragma once
#include <stdint.h>

// ----------------------------------------------------------------------------
// Pines (ESP32-S3). Se evitaron: strapping (0, 3, 45, 46), USB nativo (19, 20),
// flash/PSRAM (26-37), UART0 del puente USB (43, 44) y 47/48 (LED RGB o 1,8 V
// en algunos módulos).
// ----------------------------------------------------------------------------
constexpr int PIN_V_BAT  = 4;   // ADC1_CH3 <- divisor 180k/10k ANTES de K1
constexpr int PIN_V_BUS  = 5;   // ADC1_CH4 <- divisor 180k/10k DESPUÉS de K1
constexpr int PIN_K2     = 15;  // IN del módulo de relé (precarga)
constexpr int PIN_K1     = 16;  // puerta de Q1 (bobina del contactor). 10k a GND.
constexpr int PIN_BOTON  = 17;  // SW1: pulsador NA a GND (pull-up interno)
constexpr int PIN_LED    = 18;  // LED del botón (330 Ω a GND)
constexpr int PIN_LUZ    = 21;  // /cmd_light
constexpr int PIN_BUZZER = 14;  // buzzer (vía transistor): sonidos locales + /cmd_buzzer
constexpr int PIN_LED_PI = 13;  // LED "Raspberry lista" (330 Ω a GND)

// Muchos módulos de relé de 5 V se activan con LOW. Revisar el módulo real:
// true  = el relé se cierra con HIGH en IN
// false = el relé se cierra con LOW en IN
constexpr bool K2_ACTIVO_EN_ALTO = true;

// ----------------------------------------------------------------------------
// Medición. V_real = V_pin * factor. Nominal 19 (= (180k + 10k) / 10k);
// calibrar cada canal con un multímetro: factor = V_multímetro / V_pin.
// ----------------------------------------------------------------------------
constexpr float FACTOR_V_BAT = 19.0f;
constexpr float FACTOR_V_BUS = 19.0f;
constexpr int   N_MUESTRAS   = 16;      // promedio por lectura
constexpr uint32_t PERIODO_ADC_MS = 5;  // una lectura de ambos canales cada 5 ms

// ----------------------------------------------------------------------------
// Secuencia de precarga (ver diagrama circuito_alimentacion_esp32.png)
// ----------------------------------------------------------------------------
constexpr float V_BAT_MIN          = 36.0f;  // bajo esto: batería ausente o agotada (13S × 2,8 V)
constexpr float UMBRAL_PRECARGA    = 0.90f;  // cierra K1 cuando V_BUS >= 0,9 · V_BAT
constexpr float UMBRAL_CORTO       = 0.20f;  // a T_CORTO_MS, V_BUS < 0,2 · V_BAT = cortocircuito
constexpr uint32_t T_CORTO_MS      = 300;
constexpr uint32_t T_PRECARGA_MAX_MS = 1000; // si no llega al umbral en 1 s: aborta
constexpr uint32_t T_SOLAPE_MS     = 100;    // K1 y K2 cerrados a la vez antes de abrir K2

// Con K1 cerrado, V_BUS debe seguir a V_BAT. Si cae bajo 0,85 · V_BAT más de
// 500 ms, el contactor no está conduciendo o el bus tiene una falla.
constexpr float UMBRAL_BUS_CAIDO   = 0.85f;
constexpr uint32_t T_BUS_CAIDO_MS  = 500;

// La R de precarga (10 W) disipa ≈ 5 J por intento.
constexpr uint8_t  MAX_FALLAS_SEGUIDAS = 3;      // después: BLOQUEADO
constexpr uint32_t T_ENFRIAMIENTO_MS   = 30000;  // espera entre intentos fallidos

// Apagado: la ESP32 pide a la Pi que deje los motores en IDLE; la Pi responde
// {"cmd":"desarmar"}. Si la Pi no responde en este tiempo, se abre K1 igual
// (el operador está presente: mantuvo el botón 3 s).
constexpr uint32_t T_APAGADO_MAX_MS = 15000;

// ----------------------------------------------------------------------------
// Botón y comunicación
// ----------------------------------------------------------------------------
constexpr uint32_t T_ANTIRREBOTE_MS = 50;
constexpr uint32_t T_CORTA_MAX_MS   = 1000;  // pulsación corta: se suelta antes de 1 s
constexpr uint32_t T_LARGA_MS       = 3000;  // pulsación larga: se mantiene 3 s

constexpr uint32_t BAUDIOS = 115200;         // igual que esp32_bridge_node.py
constexpr uint32_t PERIODO_TELEMETRIA_MS = 100;  // 10 Hz

// ----------------------------------------------------------------------------
// Buzzer
// ----------------------------------------------------------------------------
// ACTIVO: trae oscilador propio, suena con solo darle voltaje (tono fijo).
// PASIVO: es un parlante piezo; la ESP32 genera el tono con PWM (permite
// sonidos de distinta altura). Se distinguen así: el activo suena al conectarlo
// directo a 3,3–5 V; el pasivo solo hace "clic".
constexpr bool BUZZER_PASIVO = false;
constexpr uint32_t BUZZER_FREC_HZ = 2700;           // tono de /cmd_buzzer (pasivo)
constexpr uint32_t T_RECORDATORIO_BLOQUEO_MS = 10000;  // repite el sonido de error

// ----------------------------------------------------------------------------
// Raspberry Pi: latido {"pi":1} que envía esp32_bridge_node cada 1 s.
// ----------------------------------------------------------------------------
// true: no se permite armar hasta recibir el latido (la Pi tarda 30–60 s en
// arrancar; sin ella nadie controla los motores ni hace el apagado ordenado).
// false: solo para pruebas en banco sin la Raspberry.
constexpr bool REQUIERE_PI = true;
constexpr uint32_t T_PI_TIMEOUT_MS = 3000;  // sin latido por 3 s = Pi perdida
