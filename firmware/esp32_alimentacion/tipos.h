// Tipos del firmware. Van en un header aparte porque el preprocesador de
// Arduino genera los prototipos de las funciones del .ino ANTES de los tipos
// declarados en él.
#pragma once
#include <stdint.h>

enum class Estado : uint8_t {
  DESARMADO,     // K1 y K2 abiertos. Espera pulsación corta.
  PRECARGANDO,   // K2 cerrado: el bus se carga por R_pre.
  CERRANDO_K1,   // K1 y K2 cerrados durante T_SOLAPE_MS.
  ARMADO,        // K1 cerrado, K2 abierto. Bus listo.
  APAGANDO,      // K1 cerrado; se pidió a la Pi dejar los motores en IDLE.
  ESPERA_FALLA,  // Falló un intento: K1 y K2 abiertos, enfriando la R.
  BLOQUEADO,     // Demasiadas fallas seguidas: requiere mantener el botón 3 s.
};

// Eventos del botón SW1 (uno por llamada a leerBoton()).
enum class Evento : uint8_t { NADA, CORTA, LARGA };

// Un paso de un sonido del buzzer: suena on_ms a frec_hz y calla off_ms.
// frec_hz solo se usa con buzzer PASIVO; el activo tiene su tono fijo.
struct Paso { uint16_t on_ms; uint16_t off_ms; uint16_t frec_hz; };
