
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <WiFi.h>
#include <WebSocketsClient.h>
#include <max6675.h>

const char* ssid = "ZTE-ebbda6";
const char* password = "78312beb";

const char* ws_host = "192.168.1.5";
const int ws_port = 8000;
const char* ws_url = "/ws_maquina";

const int sensorPinSharp = 32;
const int sensorPinSharp2 = 34;

const int pinRele = 26;
const int pinReleCalentamiento2 = 17;

const int pinBotonArranque = 33;
const int pinBotonParada = 16;
const int pinBotonAmarillo = 5;
const int pinBotonEmergencia = 4;

const int pinPul = 25;
const int pinDir = 27;

const int pinMAX_CLK = 18;
const int pinMAX_SO = 19;
const int pinMAX_CS1 = 13;
const int pinMAX_CS2 = 23;

const int RELE_ENCENDIDO = HIGH;
const int RELE_APAGADO = LOW;

const int FRECUENCIA_RAPIDA = 1600;

volatile int FRECUENCIA_PRECALENTAMIENTO = 3200;
const int FRECUENCIA_PRECALENTAMIENTO_MIN = 100;
const int FRECUENCIA_PRECALENTAMIENTO_MAX = 3200;
const unsigned long INTERVALO_RAMPA_MS = 40;
const int PASO_RAMPA_HZ = 100;
const int FRECUENCIA_INICIAL_RAMPA_HZ = 300;

volatile int FRECUENCIA_LENTA = 25;

const int RPM_RAPIDA = 120;
volatile int RPM_LENTA = 1;

const int FRECUENCIA_LENTA_MIN = 1;
const int FRECUENCIA_LENTA_MAX = 1600;

LiquidCrystal_I2C lcd(0x27, 16, 2);
WebSocketsClient webSocket;

MAX6675 termocupla1(
  pinMAX_CLK,
  pinMAX_CS1,
  pinMAX_SO
);

MAX6675 termocupla2(
  pinMAX_CLK,
  pinMAX_CS2,
  pinMAX_SO
);

volatile int contadorPacks = 0;
volatile int totalPacksProcesados = 0;

volatile bool actualizarLCD = true;
volatile bool maquinaEncendida = false;
volatile bool emergenciaEnclavada = false;
volatile bool calentamientoActivado = false;

volatile int rpmMotorActual = 0;
volatile int rpmObjetivoMotor = 0;

String lote = "";
volatile bool loteConfirmado = false;

const unsigned long TIEMPO_LOTE_EN_LCD_MS = 5000UL;
unsigned long instanteLoteConfirmado = 0;
bool mostrandoLoteEnLCD = false;

TaskHandle_t TareaSensores;

volatile unsigned long ultimoEnvioSensores = 0;
unsigned long ultimoTiempoLCD = 0;

const int intervaloEnvioConstante = 1000;

float temperaturaTermocupla1 = NAN;
float temperaturaTermocupla2 = NAN;
float temperaturaPromedio = NAN;

portMUX_TYPE mutexTemperaturas = portMUX_INITIALIZER_UNLOCKED;
volatile bool termocuplasValidas = false;
volatile bool fallaTermicaEnclavada = false;

const float ALFA_FILTRO = 0.45f;
const float SALTO_SOSPECHOSO_C = 20.0f;
const int MUESTRAS_SOSPECHOSAS_MAX = 3;

const float TEMP_CORTE_SEGURIDAD_C = 180.0f;

struct FiltroTemperatura {
  float historial[3] = {0, 0, 0};
  int muestras = 0;
  int indice = 0;
  float filtrada = NAN;
  int sospechosasSeguidas = 0;
  float ultimaCrudaAceptada = NAN;
  bool inicializada = false;
};

FiltroTemperatura filtroK1;
FiltroTemperatura filtroK2;

float medianaFiltro(const FiltroTemperatura &f) {
  if (f.muestras == 1) return f.historial[0];
  if (f.muestras == 2) return 0.5f * (f.historial[0] + f.historial[1]);

  float a = f.historial[0];
  float b = f.historial[1];
  float c = f.historial[2];
  if (a > b) { float tmp = a; a = b; b = tmp; }
  if (b > c) { float tmp = b; b = c; c = tmp; }
  if (a > b) { float tmp = a; a = b; b = tmp; }
  return b;
}

bool actualizarFiltroTemperatura(FiltroTemperatura &f, float raw,
                               bool &alarmaCritica) {
  alarmaCritica = false;

  if (!isfinite(raw) || raw <= 0.0f || raw > 500.0f) {
    f.sospechosasSeguidas++;
    return f.inicializada &&
           f.sospechosasSeguidas < MUESTRAS_SOSPECHOSAS_MAX;
  }

  if (raw >= TEMP_CORTE_SEGURIDAD_C) {
    alarmaCritica = true;
    return false;
  }

  if (f.inicializada &&
      fabsf(raw - f.ultimaCrudaAceptada) > SALTO_SOSPECHOSO_C) {
    f.sospechosasSeguidas++;
    return f.sospechosasSeguidas < MUESTRAS_SOSPECHOSAS_MAX;
  }

  f.sospechosasSeguidas = 0;
  f.ultimaCrudaAceptada = raw;
  f.historial[f.indice] = raw;
  f.indice = (f.indice + 1) % 3;
  if (f.muestras < 3) f.muestras++;

  float mediana = medianaFiltro(f);
  if (!f.inicializada) {
    f.filtrada = mediana;
    f.inicializada = true;
  } else {
    f.filtrada += ALFA_FILTRO * (mediana - f.filtrada);
  }
  return true;
}

const float PID_CONSIGNA_PRODUCCION = 150.0;
const float PID_CONSIGNA_PRECALENTAMIENTO = 200.0;

float PID_KP = 8.0;
float PID_KI = 0.03;
float PID_KD = 0.0001;

const unsigned long PID_INTERVALO_MS = 1000;
const unsigned long VENTANA_RELES_MS = 20000;
const unsigned long TIEMPO_MINIMO_CONMUTACION_MS = 2000;

float PID_CONSIGNA_ACTUAL = PID_CONSIGNA_PRODUCCION;

float pidIntegral = 0.0;
float pidErrorAnterior = 0.0;
float pidTemperaturaAnterior = 0.0;
float pidSalidaPorcentaje = 0.0;

unsigned long pidUltimoCalculo = 0;
unsigned long releInicioVentana = 0;

bool pidInicializado = false;

void actualizarRPMLenta() {

  RPM_LENTA = (int)(
    (float)FRECUENCIA_LENTA *
    (float)RPM_RAPIDA /
    (float)FRECUENCIA_RAPIDA
  );

  if (RPM_LENTA < 1) {
    RPM_LENTA = 1;
  }
}

void leerFrecuenciaLentaSerial() {

  if (!Serial.available()) {
    return;
  }

  String comandoOriginal = Serial.readStringUntil('\n');
  comandoOriginal.trim();
  if (comandoOriginal.length() == 0) return;

  String comando = comandoOriginal;
  comando.toUpperCase();

  if (!loteConfirmado) {
    if (comando.startsWith("L=") || comando.startsWith("L ") ||
        comando.startsWith("P=") || comando.startsWith("P ") ||
        comando == "RESET" || comando == "R") {
      Serial.println("PRIMERO DEBE INGRESAR EL LOTE (ejemplo: 001 o LOTE=001).");
      return;
    }

    String nuevoLote = comando.startsWith("LOTE=")
      ? comandoOriginal.substring(5) : comandoOriginal;
    nuevoLote.trim();

    if (nuevoLote.length() < 1 || nuevoLote.length() > 30 ||
        nuevoLote.indexOf('"') >= 0 || nuevoLote.indexOf('\\') >= 0) {
      Serial.println("LOTE INVALIDO: use 1 a 30 caracteres, sin comillas ni barras.");
      Serial.println("Ingrese lote:");
      return;
    }

    lote = nuevoLote;
    loteConfirmado = true;
    instanteLoteConfirmado = millis();
    mostrandoLoteEnLCD = true;
    actualizarLCD = true;
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Lote recibido:");
    lcd.setCursor(0, 1);
    lcd.print(lote.substring(0, 16));

    Serial.print("LOTE CONFIRMADO: ");
    Serial.println(lote);
    Serial.println("Sistema habilitado. Ahora puede usar ARRANQUE o PRECALENTAMIENTO.");
    Serial.println("Comandos: L=30 (lenta), P=3200 (precalentamiento), RESET (fallo).");
    return;
  }

  if (comando.startsWith("LOTE=")) {
    if (maquinaEncendida || calentamientoActivado || contadorPacks > 0) {
      Serial.println("No se puede cambiar el lote durante produccion/precalentamiento o con packs dentro.");
      return;
    }
    String nuevoLote = comandoOriginal.substring(5);
    nuevoLote.trim();
    if (nuevoLote.length() == 0 || nuevoLote.length() > 30 ||
        nuevoLote.indexOf('"') >= 0 || nuevoLote.indexOf('\\') >= 0) {
      Serial.println("ERROR: LOTE debe tener 1-30 caracteres sin comillas ni barras.");
    } else {
      lote = nuevoLote;
      Serial.print("Nuevo lote: ");
      Serial.println(lote);
    }
    return;
  }

  if (comando.startsWith("P=") || comando.startsWith("P ")) {
    String valorTexto = comando.substring(2);
    valorTexto.trim();
    int nuevaFrecuencia = valorTexto.toInt();
    if (nuevaFrecuencia >= FRECUENCIA_PRECALENTAMIENTO_MIN &&
        nuevaFrecuencia <= FRECUENCIA_PRECALENTAMIENTO_MAX) {
      FRECUENCIA_PRECALENTAMIENTO = nuevaFrecuencia;
      Serial.printf("Precalentamiento ajustado a %d Hz (objetivo).\n", nuevaFrecuencia);
    } else {
      Serial.printf("ERROR: P entre %d y %d Hz.\n",
                    FRECUENCIA_PRECALENTAMIENTO_MIN,
                    FRECUENCIA_PRECALENTAMIENTO_MAX);
    }
    return;
  }

  if (comando == "RESET" || comando == "R") {
    bool lecturaOK;
    bool temperaturaBaja;
    portENTER_CRITICAL(&mutexTemperaturas);
    lecturaOK = termocuplasValidas;
    temperaturaBaja = isfinite(temperaturaTermocupla1) &&
      isfinite(temperaturaTermocupla2) &&
      temperaturaTermocupla1 < TEMP_CORTE_SEGURIDAD_C - 10.0f &&
      temperaturaTermocupla2 < TEMP_CORTE_SEGURIDAD_C - 10.0f;
    if (lecturaOK && temperaturaBaja && !emergenciaEnclavada &&
        !maquinaEncendida && !calentamientoActivado) {
      fallaTermicaEnclavada = false;
    }
    bool reseteada = !fallaTermicaEnclavada;
    portEXIT_CRITICAL(&mutexTemperaturas);
    Serial.println(reseteada ?
      "FALLO TERMICO REARMADO. REVISAR LA CAUSA ANTES DE CALENTAR." :
      "NO REARMADO: apagar precalentamiento, detener maquina y revisar sensores.");
    return;
  }

  if (comando.startsWith("L=")) {

    String valorTexto = comando.substring(2);
    valorTexto.trim();

    int nuevaFrecuencia = valorTexto.toInt();

    if (
      nuevaFrecuencia >= FRECUENCIA_LENTA_MIN &&
      nuevaFrecuencia <= FRECUENCIA_LENTA_MAX
    ) {

      FRECUENCIA_LENTA = nuevaFrecuencia;

      actualizarRPMLenta();

      Serial.println();
      Serial.println("FRECUENCIA LENTA ACTUALIZADA");
      Serial.print("Nueva frecuencia: ");
      Serial.print(FRECUENCIA_LENTA);
      Serial.println(" Hz");

      Serial.print("RPM estimadas: ");
      Serial.println(RPM_LENTA);

    } else {

      Serial.println("ERROR: frecuencia fuera de rango.");
      Serial.print("Rango permitido: ");
      Serial.print(FRECUENCIA_LENTA_MIN);
      Serial.print(" a ");
      Serial.print(FRECUENCIA_LENTA_MAX);
      Serial.println(" Hz");
    }

  } else if (comando.startsWith("L ")) {

    String valorTexto = comando.substring(2);
    valorTexto.trim();

    int nuevaFrecuencia = valorTexto.toInt();

    if (
      nuevaFrecuencia >= FRECUENCIA_LENTA_MIN &&
      nuevaFrecuencia <= FRECUENCIA_LENTA_MAX
    ) {

      FRECUENCIA_LENTA = nuevaFrecuencia;

      actualizarRPMLenta();

      Serial.println("FRECUENCIA LENTA ACTUALIZADA");
      Serial.print("Nueva frecuencia: ");
      Serial.print(FRECUENCIA_LENTA);
      Serial.println(" Hz");

      Serial.print("RPM estimadas: ");
      Serial.println(RPM_LENTA);

    } else {

      Serial.println("ERROR: frecuencia fuera de rango.");
    }

  } else {

    Serial.println("COMANDO NO RECONOCIDO.");
    Serial.println("Ejemplo: L=30");
  }
}

void eventoWebSocket(
  WStype_t type,
  uint8_t *payload,
  size_t length
) {

  if (type == WStype_CONNECTED) {

    Serial.println(
      "[WS] Conectado a FastAPI - Listo para graficas!"
    );

  } else if (type == WStype_DISCONNECTED) {

    Serial.println(
      "[WS] Desconectado. Intentando reconectar..."
    );
  }
}

void codigoLecturaSensores(void *parameter);

void setup() {

  Serial.begin(115200);

  Serial.setTimeout(50);

  Serial.println();
  Serial.println("===== INGRESO OBLIGATORIO DE LOTE =====");
  Serial.println("Ingrese lote: (ejemplo 001 o LOTE=001)");
  Serial.println("La cinta y los calefactores permaneceran apagados hasta ingresarlo.");

  actualizarRPMLenta();

  Wire.begin();

  analogReadResolution(12);

  pinMode(pinRele, OUTPUT);
  digitalWrite(pinRele, RELE_APAGADO);

  pinMode(pinReleCalentamiento2, OUTPUT);
  digitalWrite(pinReleCalentamiento2, RELE_APAGADO);

  pinMode(sensorPinSharp, INPUT);
  pinMode(sensorPinSharp2, INPUT);

  pinMode(pinBotonArranque, INPUT_PULLUP);
  pinMode(pinBotonParada, INPUT_PULLUP);
  pinMode(pinBotonAmarillo, INPUT_PULLUP);
  pinMode(pinBotonEmergencia, INPUT_PULLUP);

  pinMode(pinPul, OUTPUT);
  pinMode(pinDir, OUTPUT);

  digitalWrite(pinPul, LOW);
  digitalWrite(pinDir, HIGH);

  lcd.init();
  lcd.backlight();

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("INGRESE LOTE");
  lcd.setCursor(0, 1);
  lcd.print("Monitor Serial");

  while (!loteConfirmado) {
    leerFrecuenciaLentaSerial();
    delay(10);
  }

  xTaskCreatePinnedToCore(
    codigoLecturaSensores,
    "Tarea_Sensores",
    4096,
    NULL,
    3,
    &TareaSensores,
    0
  );

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid, password);

  Serial.print("Conectando WiFi");
  unsigned long inicioWiFi = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - inicioWiFi < 5000UL) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();
  Serial.println(WiFi.status() == WL_CONNECTED ?
    "WiFi conectado" :
    "Sin WiFi: la maquina continua; se reintentara la conexion.");

  webSocket.begin(
    ws_host,
    ws_port,
    ws_url
  );

  webSocket.onEvent(eventoWebSocket);
  webSocket.setReconnectInterval(2000);

  Serial.println();
  Serial.println("INGRESE LOTE OBLIGATORIO: ");
  Serial.println("Escriba el identificador y Enter (ejemplo: 001).");

  Serial.println();
  Serial.println("CONTROL DE FRECUENCIA LENTA");
  Serial.println("Escriba L=valor para modificarla.");
  Serial.println("Escriba P=valor para ajustar la velocidad del precalentamiento.");
  Serial.print("Frecuencia lenta actual: ");
  Serial.print(FRECUENCIA_LENTA);
  Serial.println(" Hz");

  Serial.print("Frecuencia rapida fija: ");
  Serial.print(FRECUENCIA_RAPIDA);
  Serial.println(" Hz");

  Serial.print("Precalentamiento (rampa): ");
  Serial.print(FRECUENCIA_PRECALENTAMIENTO);
  Serial.println(" Hz (valor inicial de prueba)");
  Serial.println("Comparar con P=1600 si vibra o parece mas lenta a 3200.");
  Serial.println("Para rearmar una falla termica tras corregirla: RESET");

}

void codigoLecturaSensores(void *parameter) {

  const float alpha = 0.15;

  const float UMBRAL_ALTO = 2.0;
  const float UMBRAL_BAJO = 1.6;

  const int tiempoAntirrebote = 400;

  float voltajeFiltrado =
    analogRead(sensorPinSharp) *
    (3.3 / 4095.0);

  bool estadoAnteriorSharp =
    (voltajeFiltrado >= UMBRAL_ALTO);

  float voltajeFiltradoSharp2 =
    analogRead(sensorPinSharp2) *
    (3.3 / 4095.0);

  bool estadoAnteriorSharp2 =
    (voltajeFiltradoSharp2 >= UMBRAL_ALTO);

  bool estadoAnteriorBoton = false;
  bool estadoAnteriorBotonParada = false;

  unsigned long tiempoUltimoConteoSharp = 0;
  unsigned long tiempoUltimoConteoSharp2 = 0;

  unsigned long tiempoUltimoBoton = 0;
  unsigned long tiempoUltimoBotonParada = 0;

  int frecuenciaActualMotor = 0;
  unsigned long ultimoPasoRampa = 0;

  for (;;) {

    unsigned long tiempoActualCore0 = millis();

    bool contactoEmergenciaAbierto =
      (digitalRead(pinBotonEmergencia) == HIGH);

    if (contactoEmergenciaAbierto) {

      if (!emergenciaEnclavada) {
        Serial.println("EMERGENCIA ACTIVADA");
      }

      emergenciaEnclavada = true;

      maquinaEncendida = false;
      calentamientoActivado = false;

      digitalWrite(pinRele, RELE_APAGADO);
      digitalWrite(pinReleCalentamiento2, RELE_APAGADO);

      if (frecuenciaActualMotor != 0) {
        noTone(pinPul);
        digitalWrite(pinPul, LOW);
        frecuenciaActualMotor = 0;
      }

    }

    bool estadoActualBoton =
      (digitalRead(pinBotonArranque) == LOW);

    if (
      estadoActualBoton &&
      !estadoAnteriorBoton &&
      loteConfirmado &&
      !emergenciaEnclavada
    ) {

      if (
        tiempoActualCore0 - tiempoUltimoBoton >
        tiempoAntirrebote
      ) {

        maquinaEncendida = true;

        tiempoUltimoBoton = tiempoActualCore0;

        Serial.println(
          "Boton Arranque presionado. Maquina ENCENDIDA."
        );

        Serial.println(
          "Modo automatico: calentamiento segun deteccion de packs."
        );
      }
    }

    estadoAnteriorBoton = estadoActualBoton;

    bool estadoActualBotonParada =
      (digitalRead(pinBotonParada) == LOW);

    if (estadoActualBotonParada && !estadoAnteriorBotonParada &&
        !contactoEmergenciaAbierto && emergenciaEnclavada) {
      emergenciaEnclavada = false;
      Serial.println("EMERGENCIA REARMADA CON BOTON PARADA");
    }

    if (
      estadoActualBotonParada &&
      !estadoAnteriorBotonParada
    ) {

      if (
        tiempoActualCore0 - tiempoUltimoBotonParada >
        tiempoAntirrebote
      ) {

        maquinaEncendida = false;

        tiempoUltimoBotonParada = tiempoActualCore0;

        Serial.println(
          "Boton Parada presionado. Maquina APAGADA."
        );
      }
    }

    estadoAnteriorBotonParada = estadoActualBotonParada;

    bool estadoSwitchAmarillo =
      (digitalRead(pinBotonAmarillo) == LOW);

    calentamientoActivado =
      loteConfirmado &&
      estadoSwitchAmarillo &&
      !maquinaEncendida &&
      !emergenciaEnclavada;

    int lecturaRaw = analogRead(sensorPinSharp);

    float voltajeInstantaneo =
      lecturaRaw * (3.3 / 4095.0);

    voltajeFiltrado =
      alpha * voltajeInstantaneo +
      (1.0 - alpha) * voltajeFiltrado;

    bool estadoActualSharp = estadoAnteriorSharp;

    if (voltajeFiltrado >= UMBRAL_ALTO) {

      estadoActualSharp = true;

    } else if (voltajeFiltrado <= UMBRAL_BAJO) {

      estadoActualSharp = false;
    }

    if (
      maquinaEncendida &&
      !emergenciaEnclavada &&
      estadoActualSharp &&
      !estadoAnteriorSharp
    ) {

      if (
        tiempoActualCore0 - tiempoUltimoConteoSharp >
        tiempoAntirrebote
      ) {

        contadorPacks++;

        totalPacksProcesados++;

        actualizarLCD = true;

        tiempoUltimoConteoSharp = tiempoActualCore0;

        ultimoEnvioSensores = 0;

        Serial.print("Pack detectado en entrada. Packs dentro del tunel: ");
        Serial.println(contadorPacks);
      }
    }

    estadoAnteriorSharp = estadoActualSharp;

    int lecturaRawSharp2 =
      analogRead(sensorPinSharp2);

    float voltajeInstantaneoSharp2 =
      lecturaRawSharp2 * (3.3 / 4095.0);

    voltajeFiltradoSharp2 =
      alpha * voltajeInstantaneoSharp2 +
      (1.0 - alpha) * voltajeFiltradoSharp2;

    bool estadoActualSharp2 = estadoAnteriorSharp2;

    if (voltajeFiltradoSharp2 >= UMBRAL_ALTO) {

      estadoActualSharp2 = true;

    } else if (voltajeFiltradoSharp2 <= UMBRAL_BAJO) {

      estadoActualSharp2 = false;
    }

    if (
      maquinaEncendida &&
      !emergenciaEnclavada &&
      !estadoActualSharp2 &&
      estadoAnteriorSharp2
    ) {

      if (
        tiempoActualCore0 - tiempoUltimoConteoSharp2 >
        tiempoAntirrebote
      ) {

        if (contadorPacks > 0) {

          contadorPacks--;

          actualizarLCD = true;

          tiempoUltimoConteoSharp2 = tiempoActualCore0;

          Serial.print(
            "Pack despejo sensor de salida. Packs dentro del tunel: "
          );

          Serial.println(contadorPacks);
        }
      }
    }

    estadoAnteriorSharp2 = estadoActualSharp2;

    if (contadorPacks < 0) {
      contadorPacks = 0;
    }

    int frecuenciaObjetivo = 0;
    int rpmObjetivoActual = 0;

    if (
      loteConfirmado &&
      maquinaEncendida &&
      !emergenciaEnclavada
    ) {

      if (contadorPacks > 0) {

        frecuenciaObjetivo = FRECUENCIA_LENTA;
        rpmObjetivoActual = RPM_LENTA;

      } else {

        frecuenciaObjetivo = FRECUENCIA_RAPIDA;
        rpmObjetivoActual = RPM_RAPIDA;
      }

    } else if (
      loteConfirmado &&
      !maquinaEncendida &&
      calentamientoActivado &&
      !emergenciaEnclavada
    ) {

      frecuenciaObjetivo = FRECUENCIA_PRECALENTAMIENTO;
      rpmObjetivoActual = (int)((float)RPM_RAPIDA *
        FRECUENCIA_PRECALENTAMIENTO / FRECUENCIA_RAPIDA);

    } else {

      frecuenciaObjetivo = 0;
      rpmObjetivoActual = 0;
    }

    bool precalentamientoManual =
      (
        !maquinaEncendida &&
        calentamientoActivado &&
        !emergenciaEnclavada
      );

    bool calentamientoPorPack =
      (
        maquinaEncendida &&
        contadorPacks > 0 &&
        !emergenciaEnclavada
      );

    bool solicitudCalentamiento =
      loteConfirmado &&
      (precalentamientoManual || calentamientoPorPack);

    if (precalentamientoManual) {

      PID_CONSIGNA_ACTUAL =
        PID_CONSIGNA_PRECALENTAMIENTO;

    } else {

      PID_CONSIGNA_ACTUAL =
        PID_CONSIGNA_PRODUCCION;
    }

    unsigned long ahoraPID = millis();
    float tempControlK1, tempControlK2;
    bool sensoresOK, falloTermico;
    portENTER_CRITICAL(&mutexTemperaturas);
    tempControlK1 = temperaturaTermocupla1;
    tempControlK2 = temperaturaTermocupla2;
    sensoresOK = termocuplasValidas;
    falloTermico = fallaTermicaEnclavada;
    portEXIT_CRITICAL(&mutexTemperaturas);

    if (
      emergenciaEnclavada ||
      !solicitudCalentamiento ||
      !sensoresOK ||
      falloTermico
    ) {

      pidSalidaPorcentaje = 0.0;

      pidIntegral = 0.0;

      pidInicializado = false;

      digitalWrite(pinRele, RELE_APAGADO);
      digitalWrite(pinReleCalentamiento2, RELE_APAGADO);

      releInicioVentana = ahoraPID;

    } else {

      float temperaturaControl = max(tempControlK1, tempControlK2);

      if (!pidInicializado) {

        pidTemperaturaAnterior = temperaturaControl;

        pidErrorAnterior =
          PID_CONSIGNA_ACTUAL - temperaturaControl;

        pidUltimoCalculo = ahoraPID;

        releInicioVentana = ahoraPID;

        pidInicializado = true;
      }

      if (
        ahoraPID - pidUltimoCalculo >=
        PID_INTERVALO_MS
      ) {

        float dt =
          (ahoraPID - pidUltimoCalculo) / 1000.0;

        float error =
          PID_CONSIGNA_ACTUAL - temperaturaControl;

        float derivada =
          (temperaturaControl - pidTemperaturaAnterior) / dt;

        float integralPropuesta =
          pidIntegral + error * dt;

        if (integralPropuesta > 500.0) {
          integralPropuesta = 500.0;
        }

        if (integralPropuesta < -500.0) {
          integralPropuesta = -500.0;
        }

        float salidaPropuesta =
          PID_KP * error +
          PID_KI * integralPropuesta -
          PID_KD * derivada;

        if (
          (salidaPropuesta >= 0.0 && salidaPropuesta <= 100.0) ||
          (salidaPropuesta > 100.0 && error < 0.0) ||
          (salidaPropuesta < 0.0 && error > 0.0)
        ) {

          pidIntegral = integralPropuesta;
        }

        pidSalidaPorcentaje =
          PID_KP * error +
          PID_KI * pidIntegral -
          PID_KD * derivada;

        if (pidSalidaPorcentaje > 100.0) {
          pidSalidaPorcentaje = 100.0;
        }

        if (pidSalidaPorcentaje < 0.0) {
          pidSalidaPorcentaje = 0.0;
        }

        pidTemperaturaAnterior = temperaturaControl;

        pidErrorAnterior = error;

        pidUltimoCalculo = ahoraPID;

        Serial.print("PID | Consigna: ");
        Serial.print(PID_CONSIGNA_ACTUAL, 1);

        Serial.print(" C | Temperatura: ");
        Serial.print(temperaturaControl, 2);

        Serial.print(" C | Salida: ");
        Serial.print(pidSalidaPorcentaje, 1);

        Serial.println(" %");
      }

      if (
        ahoraPID - releInicioVentana >=
        VENTANA_RELES_MS
      ) {

        releInicioVentana = ahoraPID;
      }

      unsigned long tiempoEncendido =
        (unsigned long)(
          (pidSalidaPorcentaje / 100.0) *
          VENTANA_RELES_MS
        );

      if (
        tiempoEncendido > 0 &&
        tiempoEncendido < TIEMPO_MINIMO_CONMUTACION_MS
      ) {

        tiempoEncendido = 0;
      }

      if (
        tiempoEncendido < VENTANA_RELES_MS &&
        (VENTANA_RELES_MS - tiempoEncendido) <
        TIEMPO_MINIMO_CONMUTACION_MS
      ) {

        tiempoEncendido = VENTANA_RELES_MS;
      }

      bool encenderRelees =
        (
          ahoraPID - releInicioVentana <
          tiempoEncendido
        );

      int releCalentamientoObjetivo =
        encenderRelees ?
        RELE_ENCENDIDO :
        RELE_APAGADO;

      digitalWrite(
        pinRele,
        releCalentamientoObjetivo
      );

      digitalWrite(
        pinReleCalentamiento2,
        releCalentamientoObjetivo
      );
    }

    if (frecuenciaObjetivo == 0 || emergenciaEnclavada) {
      if (frecuenciaActualMotor != 0) {
        noTone(pinPul);
        digitalWrite(pinPul, LOW);
        frecuenciaActualMotor = 0;
      }
    } else if (tiempoActualCore0 - ultimoPasoRampa >= INTERVALO_RAMPA_MS) {
      ultimoPasoRampa = tiempoActualCore0;
      int frecuenciaNueva = frecuenciaActualMotor;
      if (frecuenciaActualMotor == 0) {
        frecuenciaNueva = min(frecuenciaObjetivo, FRECUENCIA_INICIAL_RAMPA_HZ);
      } else if (frecuenciaActualMotor < frecuenciaObjetivo) {
        frecuenciaNueva = min(frecuenciaObjetivo,
                              frecuenciaActualMotor + PASO_RAMPA_HZ);
      } else if (frecuenciaActualMotor > frecuenciaObjetivo) {
        frecuenciaNueva = max(frecuenciaObjetivo,
                              frecuenciaActualMotor - PASO_RAMPA_HZ);
      }
      if (frecuenciaNueva != frecuenciaActualMotor) {
        frecuenciaActualMotor = frecuenciaNueva;
        tone(pinPul, frecuenciaActualMotor);
      }
    }

    rpmMotorActual = (int)((float)RPM_RAPIDA *
                       frecuenciaActualMotor / FRECUENCIA_RAPIDA);
    rpmObjetivoMotor = rpmObjetivoActual;

    vTaskDelay(1);
  }
}

void loop() {

  unsigned long tiempoActualCore1 = millis();

  leerFrecuenciaLentaSerial();

  if (mostrandoLoteEnLCD &&
      millis() - instanteLoteConfirmado >= TIEMPO_LOTE_EN_LCD_MS) {
    mostrandoLoteEnLCD = false;
    lcd.clear();
    lcd.setCursor(0, 0);
    if (isnan(temperaturaPromedio)) {
      lcd.print("Temp: ERROR");
    } else {
      lcd.print("Temp: ");
      lcd.print(temperaturaPromedio, 1);
      lcd.print(" C");
    }
    lcd.setCursor(0, 1);
    lcd.print("Packs int: ");
    lcd.print(contadorPacks);
    actualizarLCD = false;
  }

  static unsigned long ultimoRecordatorioLote = 0;
  if (!loteConfirmado &&
      tiempoActualCore1 - ultimoRecordatorioLote >= 15000UL) {
    ultimoRecordatorioLote = tiempoActualCore1;
    Serial.println("INGRESE LOTE OBLIGATORIO (ejemplo: 001 o LOTE=001):");
  }

  if (WiFi.status() == WL_CONNECTED) {
    webSocket.loop();
  }

  if (
    loteConfirmado &&
    !mostrandoLoteEnLCD &&
    actualizarLCD &&
    (
      tiempoActualCore1 - ultimoTiempoLCD > 100
    )
  ) {

    ultimoTiempoLCD = tiempoActualCore1;

    lcd.setCursor(11, 1);
    lcd.print(contadorPacks);
    lcd.print("   ");

    actualizarLCD = false;
  }

  if (
    tiempoActualCore1 - ultimoEnvioSensores >=
    intervaloEnvioConstante
  ) {

    ultimoEnvioSensores = tiempoActualCore1;

    float rawK1 = termocupla1.readCelsius();
    float rawK2 = termocupla2.readCelsius();

    bool alarmaCriticaK1 = false;
    bool alarmaCriticaK2 = false;
    bool temp1Valida = actualizarFiltroTemperatura(
      filtroK1, rawK1, alarmaCriticaK1);
    bool temp2Valida = actualizarFiltroTemperatura(
      filtroK2, rawK2, alarmaCriticaK2);

    portENTER_CRITICAL(&mutexTemperaturas);
    temperaturaTermocupla1 = temp1Valida ? filtroK1.filtrada : NAN;
    temperaturaTermocupla2 = temp2Valida ? filtroK2.filtrada : NAN;
    termocuplasValidas = temp1Valida && temp2Valida;
    if (alarmaCriticaK1 || alarmaCriticaK2 || !termocuplasValidas) {
      fallaTermicaEnclavada = true;
    }
    portEXIT_CRITICAL(&mutexTemperaturas);

    if (alarmaCriticaK1 || alarmaCriticaK2) {
      Serial.println("ALARMA: SOBRE-TEMPERATURA EN LECTURA CRUDA. CALEFACCION BLOQUEADA.");
    }
    if (!temp1Valida || !temp2Valida) {
      Serial.println("ALARMA: SENSOR SIN LECTURA CONFIABLE. CALEFACCION BLOQUEADA.");
    }

    if (
      temp1Valida &&
      temp2Valida
    ) {

      temperaturaPromedio =
        (
          temperaturaTermocupla1 +
          temperaturaTermocupla2
        ) / 2.0;

    } else {

      temperaturaPromedio = NAN;
    }

    Serial.print("K1 raw: ");
    Serial.print(rawK1, 2);
    Serial.print(" / filtrada: ");

    if (!temp1Valida) {

      Serial.print("DESCONECTADA");

    } else {

      Serial.print(temperaturaTermocupla1, 2);
      Serial.print(" C");
    }

    Serial.print(" | K2 raw: ");
    Serial.print(rawK2, 2);
    Serial.print(" / filtrada: ");

    if (!temp2Valida) {

      Serial.println("DESCONECTADA");

    } else {

      Serial.print(temperaturaTermocupla2, 2);
      Serial.println(" C");
    }

    if (loteConfirmado && !mostrandoLoteEnLCD) {
      lcd.setCursor(0, 0);

      if (isnan(temperaturaPromedio)) {
        lcd.print("Temp: ERROR     ");
      } else if (
        !maquinaEncendida &&
        calentamientoActivado &&
        !emergenciaEnclavada
      ) {
        lcd.print("Temp cal: ");
        lcd.print(temperaturaPromedio, 1);
        lcd.print(" C ");
      } else {
        lcd.print("Temp: ");
        lcd.print(temperaturaPromedio, 1);
        lcd.print(" C   ");
      }
    }

    char tempPromedioJSON[16];
    char tempK1JSON[16];
    char tempK2JSON[16];

    if (isnan(temperaturaPromedio)) {

      strcpy(
        tempPromedioJSON,
        "null"
      );

    } else {

      snprintf(
        tempPromedioJSON,
        sizeof(tempPromedioJSON),
        "%.2f",
        temperaturaPromedio
      );
    }

    if (!temp1Valida) {

      strcpy(
        tempK1JSON,
        "null"
      );

    } else {

      snprintf(
        tempK1JSON,
        sizeof(tempK1JSON),
        "%.2f",
        temperaturaTermocupla1
      );
    }

    if (!temp2Valida) {

      strcpy(
        tempK2JSON,
        "null"
      );

    } else {

      snprintf(
        tempK2JSON,
        sizeof(tempK2JSON),
        "%.2f",
        temperaturaTermocupla2
      );
    }

    int rpm_real = rpmMotorActual;

    int rpm_objetivo = rpmObjetivoMotor;

    char json[350];

    snprintf(
      json,
      sizeof(json),
      "{"
      "\"temperatura\":%s,"
      "\"termocupla1\":%s,"
      "\"termocupla2\":%s,"
      "\"rpm_objetivo\":%d,"
      "\"rpm_real\":%d,"
      "\"estado\":\"%s\","
      "\"lote\":\"%s\","
      "\"packs\":%d,"
      "\"fallo_termico\":%s"
      "}",
      tempPromedioJSON,
      tempK1JSON,
      tempK2JSON,
      rpm_objetivo,
      rpm_real,
      (
        maquinaEncendida ?
        "NORMAL" :
        "DETENIDA"
      ),
      lote.c_str(),
      totalPacksProcesados,
      fallaTermicaEnclavada ? "true" : "false"
    );

    if (loteConfirmado && WiFi.status() == WL_CONNECTED) {
      webSocket.sendTXT(json);
    }
  }

  vTaskDelay(1);
}
