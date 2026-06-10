#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif
#include <BluetoothSerial.h>
#include <Wire.h>
#include <Adafruit_INA219.h>
#include <AccelStepper.h>

BluetoothSerial SerialBT;

Adafruit_INA219 ina219;

#define BASE_STEP_PIN      18
#define BASE_DIR_PIN       19
#define BASE_ENABLE_PIN     5

AccelStepper motorBase(
AccelStepper::DRIVER,
BASE_STEP_PIN,
BASE_DIR_PIN
);

#define BALDE_STEP_PIN      23
#define BALDE_DIR_PIN       22
#define BALDE_ENABLE_PIN    21

AccelStepper motorBalde(
AccelStepper::DRIVER,
BALDE_STEP_PIN,
BALDE_DIR_PIN
);

#define ENA_TRACCION   25
#define IN1_TRACCION   26
#define IN2_TRACCION   27

#define ENB_TRACCION   14
#define IN3_TRACCION   12
#define IN4_TRACCION   13

#define ENA_BRAZO      33
#define IN1_BRAZO      32
#define IN2_BRAZO      15

#define ENB_BRAZO       4
#define IN3_BRAZO      16
#define IN4_BRAZO      17

#define PWM_FREQ       5000
#define PWM_RESOLUTION 8

#define CANAL_PWM_MOTOR_IZQ     0
#define CANAL_PWM_MOTOR_DER     1

#define CANAL_PWM_BRAZO_LARGO   2
#define CANAL_PWM_BRAZO_CORTO   3

const float VOLTAJE_MAXIMO = 12.60;
const float VOLTAJE_MINIMO = 10.20;

float voltajeBateria = 0.0;
float corrienteBateria = 0.0;
float potenciaBateria = 0.0;

int porcentajeBateria = 0;

enum ModoSistema
{
MODO_MANUAL,
MODO_AUTONOMO
};

ModoSistema modoActual = MODO_MANUAL;

enum EstadoAutonomo
{
AUTO_IDLE,

AUTO_CERRAR_BALDE,

AUTO_SUBIR_BRAZO_LARGO,

AUTO_SUBIR_BRAZO_CORTO,

AUTO_GIRAR_BASE,

AUTO_ABRIR_BALDE,

AUTO_REGRESAR_BASE,

AUTO_BAJAR_BRAZO_CORTO,

AUTO_BAJAR_BRAZO_LARGO,

AUTO_FINALIZAR,

};

EstadoAutonomo estadoAuto = AUTO_IDLE;

unsigned long tiempoActual = 0;

unsigned long tiempoBluetooth = 0;
unsigned long tiempoTelemetria = 0;
unsigned long tiempoBateria = 0;

unsigned long tiempoInicioMovimiento = 0;

const uint32_t TIEMPO_SUBIR_LARGO = 3500;
const uint32_t TIEMPO_BAJAR_LARGO = 3500;

const uint32_t TIEMPO_SUBIR_CORTO = 2500;
const uint32_t TIEMPO_BAJAR_CORTO = 2500;

const long PASOS_VUELTA_BASE = 1600;

const long PASOS_90_GRADOS = 400;

bool bluetoothConectado = false;
void configurarPines();
void configurarPWM();
void escribirPWM(uint8_t pin, uint8_t canal, uint8_t valor);
void configurarBluetooth();
void configurarINA219();
void configurarMotoresPaso();
void moverAdelante();
void moverAtras();
void moverIzquierda();
void moverDerecha();
void detenerTraccion();
void subirBrazoLargo();
void bajarBrazoLargo();
void detenerBrazoLargo();
void subirBrazoCorto();
void bajarBrazoCorto();
void detenerBrazoCorto();
void girarBaseIzquierda(long pasos);
void girarBaseDerecha(long pasos);
void abrirBalde(long pasos);
void cerrarBalde(long pasos);
void leerBateria();
void verificarBateria();
void verificarBrazos();
void telemetriaAutomatica();
float horasRestantes();
String resumenEnergia();
void actualizarBase();
void actualizarBalde();
void procesarBluetooth();
void actualizarTelemetria();
void ejecutarModoAutonomo();

void setup()
{
Serial.begin(115200);

configurarPines();

configurarPWM();

configurarBluetooth();

configurarINA219();

configurarMotoresPaso();

Serial.println();
Serial.println("================================");
Serial.println(" EXCAVADORA ESP32 INICIADA");
Serial.println("================================");

}

void loop()
{
    tiempoActual = millis();

    procesarBluetooth();

    verificarBrazos();

    leerBateria();

    verificarBateria();

    telemetriaAutomatica();

    ejecutarModoAutonomo();

    actualizarBase();

    actualizarBalde();
}

void configurarPines()
{

pinMode(IN1_TRACCION, OUTPUT);
pinMode(IN2_TRACCION, OUTPUT);

pinMode(IN3_TRACCION, OUTPUT);
pinMode(IN4_TRACCION, OUTPUT);

pinMode(IN1_BRAZO, OUTPUT);
pinMode(IN2_BRAZO, OUTPUT);

pinMode(IN3_BRAZO, OUTPUT);
pinMode(IN4_BRAZO, OUTPUT);

pinMode(BASE_ENABLE_PIN, OUTPUT);

digitalWrite(BASE_ENABLE_PIN, LOW);

pinMode(BALDE_ENABLE_PIN, OUTPUT);

digitalWrite(BALDE_ENABLE_PIN, LOW);

detenerTraccion();

}

void configurarPWM(){
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(ENA_TRACCION, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(ENB_TRACCION, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(ENA_BRAZO, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(ENB_BRAZO, PWM_FREQ, PWM_RESOLUTION);
#else
  ledcSetup(CANAL_PWM_MOTOR_IZQ, PWM_FREQ, PWM_RESOLUTION); ledcAttachPin(ENA_TRACCION, CANAL_PWM_MOTOR_IZQ);
  ledcSetup(CANAL_PWM_MOTOR_DER, PWM_FREQ, PWM_RESOLUTION); ledcAttachPin(ENB_TRACCION, CANAL_PWM_MOTOR_DER);
  ledcSetup(CANAL_PWM_BRAZO_LARGO, PWM_FREQ, PWM_RESOLUTION); ledcAttachPin(ENA_BRAZO, CANAL_PWM_BRAZO_LARGO);
  ledcSetup(CANAL_PWM_BRAZO_CORTO, PWM_FREQ, PWM_RESOLUTION); ledcAttachPin(ENB_BRAZO, CANAL_PWM_BRAZO_CORTO);
#endif
}

void escribirPWM(uint8_t pin, uint8_t canal, uint8_t valor){
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, valor);
#else
  ledcWrite(canal, valor);
#endif
}

uint8_t velocidadTraccion = 180;

uint8_t velocidadBrazoLargo = 200;

uint8_t velocidadBrazoCorto = 200;

void motorIzquierdoAdelante()
{
digitalWrite(IN1_TRACCION, HIGH);
digitalWrite(IN2_TRACCION, LOW);

escribirPWM(ENA_TRACCION, CANAL_PWM_MOTOR_IZQ, velocidadTraccion);

}

void motorIzquierdoAtras()
{
digitalWrite(IN1_TRACCION, LOW);
digitalWrite(IN2_TRACCION, HIGH);

escribirPWM(ENA_TRACCION, CANAL_PWM_MOTOR_IZQ, velocidadTraccion);

}

void motorIzquierdoStop()
{
digitalWrite(IN1_TRACCION, LOW);
digitalWrite(IN2_TRACCION, LOW);

escribirPWM(ENA_TRACCION, CANAL_PWM_MOTOR_IZQ, 0);

}

void motorDerechoAdelante()
{
digitalWrite(IN3_TRACCION, HIGH);
digitalWrite(IN4_TRACCION, LOW);

escribirPWM(ENB_TRACCION, CANAL_PWM_MOTOR_DER, velocidadTraccion);
}

void motorDerechoAtras()
{
digitalWrite(IN3_TRACCION, LOW);
digitalWrite(IN4_TRACCION, HIGH);

escribirPWM(ENB_TRACCION, CANAL_PWM_MOTOR_DER, velocidadTraccion);

}

void motorDerechoStop()
{
digitalWrite(IN3_TRACCION, LOW);
digitalWrite(IN4_TRACCION, LOW);

escribirPWM(ENB_TRACCION, CANAL_PWM_MOTOR_DER, 0);

}

void moverAdelante()
{
motorIzquierdoAdelante();

motorDerechoAdelante();

Serial.println("ADELANTE");

}

void moverAtras()
{
motorIzquierdoAtras();

motorDerechoAtras();

Serial.println("ATRAS");

}

void moverIzquierda()
{
motorIzquierdoAtras();

motorDerechoAdelante();

Serial.println("IZQUIERDA");

}

void moverDerecha()
{
motorIzquierdoAdelante();

motorDerechoAtras();

Serial.println("DERECHA");

}

void detenerTraccion()
{
motorIzquierdoStop();

motorDerechoStop();

Serial.println("STOP");

}

void aumentarVelocidad()
{
if(velocidadTraccion < 255)
{
velocidadTraccion += 10;
}
}

void disminuirVelocidad()
{
if(velocidadTraccion > 30)
{
velocidadTraccion -= 10;
}
}

void detenerTodo()
{
detenerTraccion();

detenerBrazoLargo();

detenerBrazoCorto();

motorBase.stop();

motorBalde.stop();

}

bool brazoLargoActivo = false;

unsigned long inicioBrazoLargo = 0;

unsigned long tiempoObjetivoBrazoLargo = 0;

bool brazoCortoActivo = false;

unsigned long inicioBrazoCorto = 0;

unsigned long tiempoObjetivoBrazoCorto = 0;

void subirBrazoLargo()
{
digitalWrite(IN1_BRAZO, HIGH);
digitalWrite(IN2_BRAZO, LOW);

escribirPWM(ENA_BRAZO, CANAL_PWM_BRAZO_LARGO, velocidadBrazoLargo);

brazoLargoActivo = true;

inicioBrazoLargo = millis();

tiempoObjetivoBrazoLargo = TIEMPO_SUBIR_LARGO;

Serial.println("BRAZO LARGO SUBIENDO");

}

void bajarBrazoLargo()
{
digitalWrite(IN1_BRAZO, LOW);
digitalWrite(IN2_BRAZO, HIGH);

escribirPWM(ENA_BRAZO, CANAL_PWM_BRAZO_LARGO, velocidadBrazoLargo);

brazoLargoActivo = true;

inicioBrazoLargo = millis();

tiempoObjetivoBrazoLargo = TIEMPO_BAJAR_LARGO;

Serial.println("BRAZO LARGO BAJANDO");

}

void detenerBrazoLargo()
{
digitalWrite(IN1_BRAZO, LOW);
digitalWrite(IN2_BRAZO, LOW);

escribirPWM(ENA_BRAZO, CANAL_PWM_BRAZO_LARGO, 0);

brazoLargoActivo = false;

Serial.println("BRAZO LARGO STOP");

}

void verificarBrazoLargo()
{
if(!brazoLargoActivo)
{
return;
}

if(
    millis() - inicioBrazoLargo >=
    tiempoObjetivoBrazoLargo
  )
{
    detenerBrazoLargo();
}

}

void subirBrazoCorto()
{
digitalWrite(IN3_BRAZO, HIGH);
digitalWrite(IN4_BRAZO, LOW);

escribirPWM(ENB_BRAZO, CANAL_PWM_BRAZO_CORTO, velocidadBrazoCorto);

brazoCortoActivo = true;

inicioBrazoCorto = millis();

tiempoObjetivoBrazoCorto =
    TIEMPO_SUBIR_CORTO;

Serial.println("BRAZO CORTO SUBIENDO");

}

void bajarBrazoCorto()
{
digitalWrite(IN3_BRAZO, LOW);
digitalWrite(IN4_BRAZO, HIGH);

escribirPWM(ENB_BRAZO, CANAL_PWM_BRAZO_CORTO, velocidadBrazoCorto);

brazoCortoActivo = true;

inicioBrazoCorto = millis();

tiempoObjetivoBrazoCorto =
    TIEMPO_BAJAR_CORTO;

Serial.println("BRAZO CORTO BAJANDO");

}

void detenerBrazoCorto()
{
digitalWrite(IN3_BRAZO, LOW);
digitalWrite(IN4_BRAZO, LOW);

escribirPWM(ENB_BRAZO, CANAL_PWM_BRAZO_CORTO, 0);

brazoCortoActivo = false;

Serial.println("BRAZO CORTO STOP");

}

void verificarBrazoCorto()
{
if(!brazoCortoActivo)
{
return;
}

if(
    millis() - inicioBrazoCorto >=
    tiempoObjetivoBrazoCorto
  )
{
    detenerBrazoCorto();
}

}

void verificarBrazos()
{
verificarBrazoLargo();

verificarBrazoCorto();

}

void velocidadBrazoLargoMas()
{
if(velocidadBrazoLargo < 255)
{
velocidadBrazoLargo += 10;
}
}

void velocidadBrazoLargoMenos()
{
if(velocidadBrazoLargo > 50)
{
velocidadBrazoLargo -= 10;
}
}

void velocidadBrazoCortoMas()
{
if(velocidadBrazoCorto < 255)
{
velocidadBrazoCorto += 10;
}
}

void velocidadBrazoCortoMenos()
{
if(velocidadBrazoCorto > 50)
{
velocidadBrazoCorto -= 10;
}
}

const long PASOS_45_GRADOS  = 200;

const long PASOS_180_GRADOS = 800;

const long PASOS_360_GRADOS = 1600;

void configurarMotoresPaso()
{
digitalWrite(
BASE_ENABLE_PIN,
LOW
);

motorBase.setMaxSpeed(
    1200
);

motorBase.setAcceleration(
    600
);

motorBalde.setMaxSpeed(
    1000
);

motorBalde.setAcceleration(
    500
);

Serial.println(
    "Motores paso configurados"
);

}

void habilitarBase()
{
digitalWrite(
BASE_ENABLE_PIN,
LOW
);
}

void deshabilitarBase()
{
digitalWrite(
BASE_ENABLE_PIN,
HIGH
);
}

void girarBaseIzquierda(long pasos)
{
habilitarBase();

long destino =
    motorBase.currentPosition()
    - pasos;

motorBase.moveTo(
    destino
);

Serial.print(
    "Base Izquierda -> "
);

Serial.println(
    pasos
);

}

void girarBaseDerecha(long pasos)
{
habilitarBase();

long destino =
    motorBase.currentPosition()
    + pasos;

motorBase.moveTo(
    destino
);

Serial.print(
    "Base Derecha -> "
);

Serial.println(
    pasos
);

}

void baseDerecha45()
{
girarBaseDerecha(
PASOS_45_GRADOS
);
}

void baseDerecha90()
{
girarBaseDerecha(
PASOS_90_GRADOS
);
}

void baseDerecha180()
{
girarBaseDerecha(
PASOS_180_GRADOS
);
}

void baseIzquierda45()
{
girarBaseIzquierda(
PASOS_45_GRADOS
);
}

void baseIzquierda90()
{
girarBaseIzquierda(
PASOS_90_GRADOS
);
}

void baseIzquierda180()
{
girarBaseIzquierda(
PASOS_180_GRADOS
);
}

void moverBaseA(long posicion)
{
habilitarBase();

motorBase.moveTo(
    posicion
);

}

void centrarBase()
{
habilitarBase();

motorBase.moveTo(
    0
);

Serial.println(
    "Base centrada"
);

}

void detenerBase()
{
motorBase.stop();

Serial.println(
    "Base detenida"
);

}

long obtenerPosicionBase()
{
return
motorBase.currentPosition();
}

bool baseEnMovimiento()
{
return
motorBase.distanceToGo()
!= 0;
}

bool baseMovimientoFinalizado()
{
return
motorBase.distanceToGo()
== 0;
}

void actualizarBase()
{
motorBase.run();

if(
    motorBase.distanceToGo()
    == 0
  )
{
    deshabilitarBase();
}

}

const long PASOS_ABRIR_BALDE  = 300;

const long PASOS_CERRAR_BALDE = 300;

void habilitarBalde()
{

digitalWrite(
    BALDE_ENABLE_PIN,
    LOW
);

}

void deshabilitarBalde()
{
digitalWrite(
BALDE_ENABLE_PIN,
HIGH
);
}

void abrirBalde(long pasos)
{
habilitarBalde();

long destino =
    motorBalde.currentPosition()
    + pasos;

motorBalde.moveTo(
    destino
);

Serial.print(
    "Abrir balde -> "
);

Serial.println(
    pasos
);

}

void cerrarBalde(long pasos)
{
habilitarBalde();

long destino =
    motorBalde.currentPosition()
    - pasos;

motorBalde.moveTo(
    destino
);

Serial.print(
    "Cerrar balde -> "
);

Serial.println(
    pasos
);

}

void abrirBaldeCompleto()
{
abrirBalde(
PASOS_ABRIR_BALDE
);
}

void cerrarBaldeCompleto()
{
cerrarBalde(
PASOS_CERRAR_BALDE
);
}

void detenerBalde()
{
motorBalde.stop();

Serial.println(
    "Balde detenido"
);

}

long obtenerPosicionBalde()
{
return
motorBalde.currentPosition();
}

bool baldeEnMovimiento()
{
return
motorBalde.distanceToGo()
!= 0;
}

bool baldeMovimientoFinalizado()
{
return
motorBalde.distanceToGo()
== 0;
}

void moverBaldeA(long posicion)
{
habilitarBalde();

motorBalde.moveTo(
    posicion
);

}

void centrarBalde()
{
habilitarBalde();

motorBalde.moveTo(
    0
);

Serial.println(
    "Balde centrado"
);

}

void secuenciaCarga()
{
cerrarBaldeCompleto();

Serial.println(
    "Secuencia carga"
);

}

void secuenciaDescarga()
{
abrirBaldeCompleto();

Serial.println(
    "Secuencia descarga"
);

}

void actualizarBalde()
{
motorBalde.run();

if(
    motorBalde.distanceToGo()
    == 0
  )
{
    deshabilitarBalde();
}

}

void configurarBluetooth()
{
SerialBT.begin(
"EXCAVADORA_ESP32"
);

Serial.println(
    "Bluetooth iniciado"
);

}

void mostrarAyudaBluetooth()
{
SerialBT.println("");
SerialBT.println("===== COMANDOS =====");

SerialBT.println("F = Adelante");
SerialBT.println("B = Atras");
SerialBT.println("L = Izquierda");
SerialBT.println("R = Derecha");
SerialBT.println("S = Stop");

SerialBT.println("U = Brazo Largo Subir");
SerialBT.println("D = Brazo Largo Bajar");

SerialBT.println("I = Brazo Corto Subir");
SerialBT.println("K = Brazo Corto Bajar");

SerialBT.println("G = Base Izquierda");
SerialBT.println("H = Base Derecha");

SerialBT.println("O = Abrir Balde");
SerialBT.println("C = Cerrar Balde");

SerialBT.println("A = Modo Automatico");
SerialBT.println("M = Modo Manual");

SerialBT.println("T = Telemetria");
SerialBT.println("?");

}

void enviarTelemetriaBluetooth()
{
SerialBT.println("");

SerialBT.println("===== TELEMETRIA =====");

SerialBT.print("Voltaje: ");
SerialBT.print(voltajeBateria);
SerialBT.println(" V");

SerialBT.print("Corriente: ");
SerialBT.print(corrienteBateria);
SerialBT.println(" A");

SerialBT.print("Potencia: ");
SerialBT.print(potenciaBateria);
SerialBT.println(" W");

SerialBT.print("Bateria: ");
SerialBT.print(porcentajeBateria);
SerialBT.println(" %");

SerialBT.print("Base: ");
SerialBT.println(
    obtenerPosicionBase()
);

SerialBT.print("Balde: ");
SerialBT.println(
    obtenerPosicionBalde()
);

}

void procesarBluetooth()
{
if(!SerialBT.available())
{
return;
}

char comando =
toupper(
    SerialBT.read()
);

switch(comando)
{

    case 'F':

        moverAdelante();

        break;

    case 'B':

        moverAtras();

        break;

    case 'L':

        moverIzquierda();

        break;

    case 'R':

        moverDerecha();

        break;

    case 'S':

        detenerTodo();

        break;

    case 'U':

        subirBrazoLargo();

        break;

    case 'D':

        bajarBrazoLargo();

        break;

    case 'I':

        subirBrazoCorto();

        break;

    case 'K':

        bajarBrazoCorto();

        break;

    case 'G':

        baseIzquierda90();

        break;

    case 'H':

        baseDerecha90();

        break;

    case 'O':

        abrirBaldeCompleto();

        break;

    case 'C':

        cerrarBaldeCompleto();

        break;

    case 'A':

        modoActual =
        MODO_AUTONOMO;

        estadoAuto =
        AUTO_CERRAR_BALDE;

        SerialBT.println(
            "Modo Automatico"
        );

        break;

    case 'M':

        modoActual =
        MODO_MANUAL;

        estadoAuto =
        AUTO_IDLE;

        detenerTodo();

        SerialBT.println(
            "Modo Manual"
        );

        break;

    case 'T':

        enviarTelemetriaBluetooth();

        break;

    case '?':

        mostrarAyudaBluetooth();

        break;

}

}

void configurarINA219()
{
if(!ina219.begin())
{
Serial.println(
"ERROR INA219"
);
}
else
{
Serial.println(
"INA219 OK"
);
}
}

int calcularPorcentajeBateria(float voltaje)
{
if(voltaje >= 12.60)
{
return 100;
}

if(voltaje <= 10.20)
{
    return 0;
}

float porcentaje =
(
  (voltaje - 10.20)
  /
  (12.60 - 10.20)
) * 100.0;

return (int)porcentaje;

}

void leerBateria()
{
static unsigned long ultimoMuestreo = 0;

if(
    millis() - ultimoMuestreo
    < 1000
  )
{
    return;
}

ultimoMuestreo = millis();

float busVoltage =
ina219.getBusVoltage_V();

float current_mA =
ina219.getCurrent_mA();

float power_mW =
ina219.getPower_mW();

voltajeBateria =
busVoltage;

corrienteBateria =
current_mA / 1000.0;

potenciaBateria =
power_mW / 1000.0;

porcentajeBateria =
calcularPorcentajeBateria(
    voltajeBateria
);

}

String estadoBateria()
{
if(voltajeBateria >= 12.0)
{
return "ALTA";
}

if(voltajeBateria >= 11.0)
{
    return "MEDIA";
}

if(voltajeBateria >= 10.2)
{
    return "BAJA";
}

return "CRITICA";

}

void verificarBateria()
{
if(
voltajeBateria
<=
VOLTAJE_MINIMO
)
{
detenerTodo();

    modoActual =
    MODO_MANUAL;

    estadoAuto =
    AUTO_IDLE;

    Serial.println(
        "BATERIA CRITICA"
    );

    SerialBT.println(
        "BATERIA CRITICA"
    );
}

}

void mostrarBateriaSerial()
{
Serial.println("");

Serial.println(
    "===== BATERIA ====="
);

Serial.print(
    "Voltaje: "
);

Serial.print(
    voltajeBateria
);

Serial.println(
    " V"
);

Serial.print(
    "Corriente: "
);

Serial.print(
    corrienteBateria
);

Serial.println(
    " A"
);

Serial.print(
    "Potencia: "
);

Serial.print(
    potenciaBateria
);

Serial.println(
    " W"
);

Serial.print(
    "Carga: "
);

Serial.print(
    porcentajeBateria
);

Serial.println(
    " %"
);

Serial.print(
    "Estado: "
);

Serial.println(
    estadoBateria()
);

}

void telemetriaAutomatica()
{
static unsigned long ultimoEnvio = 0;

if(
    millis() - ultimoEnvio
    < 15000
  )
{
    return;
}

ultimoEnvio = millis();

mostrarBateriaSerial();

}

float horasRestantes()
{
if(corrienteBateria <= 0.05)
{
return 0;
}

float capacidad =
8.0;

return capacidad
       /
       corrienteBateria;

}

String resumenEnergia()
{
String txt = "";

txt += "Voltaje: ";
txt += String(
    voltajeBateria,
    2
);
txt += " V ";

txt += "Bateria: ";
txt += String(
    porcentajeBateria
);
txt += "% ";

txt += "Estado: ";
txt += estadoBateria();

return txt;

}

unsigned long tiempoEstadoAuto = 0;

bool accionEjecutada = false;

void cambiarEstadoAuto(
EstadoAutonomo nuevoEstado
)
{
estadoAuto = nuevoEstado;

accionEjecutada = false;

tiempoEstadoAuto = millis();

Serial.print(
    "Estado Auto -> "
);

Serial.println(
    (int)estadoAuto
);

}

void ejecutarModoAutonomo()
{
if(
modoActual
!=
MODO_AUTONOMO
)
{
return;
}

if(
    estadoAuto
    ==
    AUTO_CERRAR_BALDE
  )
{
    if(!accionEjecutada)
    {
        cerrarBaldeCompleto();

        accionEjecutada = true;
    }

    if(
        baldeMovimientoFinalizado()
      )
    {
        cambiarEstadoAuto(
            AUTO_SUBIR_BRAZO_LARGO
        );
    }
}

else if(
    estadoAuto
    ==
    AUTO_SUBIR_BRAZO_LARGO
  )
{
    if(!accionEjecutada)
    {
        subirBrazoLargo();

        accionEjecutada = true;
    }

    if(!brazoLargoActivo)
    {
        cambiarEstadoAuto(
            AUTO_SUBIR_BRAZO_CORTO
        );
    }
}

else if(
    estadoAuto
    ==
    AUTO_SUBIR_BRAZO_CORTO
  )
{
    if(!accionEjecutada)
    {
        subirBrazoCorto();

        accionEjecutada = true;
    }

    if(!brazoCortoActivo)
    {
        cambiarEstadoAuto(
            AUTO_GIRAR_BASE
        );
    }
}

else if(
    estadoAuto
    ==
    AUTO_GIRAR_BASE
  )
{
    if(!accionEjecutada)
    {
        baseDerecha90();

        accionEjecutada = true;
    }

    if(
        baseMovimientoFinalizado()
      )
    {
        cambiarEstadoAuto(
            AUTO_ABRIR_BALDE
        );
    }
}

else if(
    estadoAuto
    ==
    AUTO_ABRIR_BALDE
  )
{
    if(!accionEjecutada)
    {
        abrirBaldeCompleto();

        accionEjecutada = true;
    }

    if(
        baldeMovimientoFinalizado()
      )
    {
        cambiarEstadoAuto(
            AUTO_REGRESAR_BASE
        );
    }
}

else if(
    estadoAuto
    ==
    AUTO_REGRESAR_BASE
  )
{
    if(!accionEjecutada)
    {
        baseIzquierda90();

        accionEjecutada = true;
    }

    if(
        baseMovimientoFinalizado()
      )
    {
        cambiarEstadoAuto(
            AUTO_BAJAR_BRAZO_CORTO
        );
    }
}

else if(
    estadoAuto
    ==
    AUTO_BAJAR_BRAZO_CORTO
  )
{
    if(!accionEjecutada)
    {
        bajarBrazoCorto();

        accionEjecutada = true;
    }

    if(!brazoCortoActivo)
    {
        cambiarEstadoAuto(
            AUTO_BAJAR_BRAZO_LARGO
        );
    }
}

else if(
    estadoAuto
    ==
    AUTO_BAJAR_BRAZO_LARGO
  )
{
    if(!accionEjecutada)
    {
        bajarBrazoLargo();

        accionEjecutada = true;
    }

    if(!brazoLargoActivo)
    {
        cambiarEstadoAuto(
            AUTO_FINALIZAR
        );
    }
}

else if(
    estadoAuto
    ==
    AUTO_FINALIZAR
  )
{
    detenerTodo();

    modoActual =
    MODO_MANUAL;

    estadoAuto =
    AUTO_IDLE;

    accionEjecutada =
    false;

    Serial.println(
        "CICLO COMPLETADO"
    );

    SerialBT.println(
        "CICLO COMPLETADO"
    );
}

}