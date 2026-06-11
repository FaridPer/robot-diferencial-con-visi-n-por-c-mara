#include <AFMotor.h>
#include <SoftwareSerial.h>

SoftwareSerial espSerial(A2, A3);

AF_DCMotor motorIzq(3);
AF_DCMotor motorDer(4);

// --- Encoders ---
volatile int pulsosIzq = 0;
int pulsosDer = 0;
void contarIzq() { pulsosIzq++; }

// --- Odometria ---
const float RADIO_RUEDA   = 0.0342;  // metros
const float BASE_RUEDAS   = 0.1109;  // metros
const int   TICKS_VUELTA  = 20;
const float DIST_POR_TICK = (2.0 * PI * RADIO_RUEDA) / TICKS_VUELTA;

float x     = 0.0;
float y     = 0.0;
float theta = 0.0;  // angulo en radianes

int lastPulsosIzq = 0;
int lastPulsosDer = 0;

// --- Navegacion ---
bool navegando       = false;
float metaX          = 0.0;
float metaY          = 0.0;
const float TOL_POS  = 0.03;   // tolerancia posicion en metros (3cm)
const float TOL_ANG  = 0.08;   // tolerancia angulo en radianes (~5 grados)

// --- Configuracion motores ---
const int VEL_BASE = 255;
const int VEL_DER  = 255;

char estadoActual = 'S';

void setup() {
  Serial.begin(9600);
  espSerial.begin(9600);

  pinMode(2, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(2), contarIzq, RISING);
  pinMode(A0, INPUT_PULLUP);

  motorIzq.setSpeed(VEL_BASE);
  motorDer.setSpeed(VEL_DER);
  detener();

  Serial.println("Listo. Comandos: F B L R S G<x>,<y>");
}

void loop() {
  // Leer encoder derecho
  static int estadoAnterior = LOW;
  int estadoActual_enc = digitalRead(A0);
  if (estadoAnterior == LOW && estadoActual_enc == HIGH) pulsosDer++;
  estadoAnterior = estadoActual_enc;

  // Actualizar odometria
  actualizarOdometria();

  // Leer comandos del NodeMCU
  if (espSerial.available()) {
    String msg = espSerial.readStringUntil('\n');
    msg.trim();

    if (msg.startsWith("G")) {
      // Comando de navegacion: G<x>,<y>  ejemplo: G0.5,0.3
      int coma = msg.indexOf(',');
      if (coma != -1) {
        metaX = msg.substring(1, coma).toFloat();
        metaY = msg.substring(coma + 1).toFloat();
        navegando = true;
        Serial.print("Navegando a X:");
        Serial.print(metaX); Serial.print(" Y:"); Serial.println(metaY);
      }
    } else if (msg.length() == 1) {
      char comando = msg[0];
      navegando = false;
      estadoActual = comando;
      Serial.print("Comando: "); Serial.println(comando);
      switch (comando) {
        case 'F': moverAdelante();  break;
        case 'B': moverAtras();     break;
        case 'L': girarIzquierda(); break;
        case 'R': girarDerecha();   break;
        case 'S': detener();        break;
        case 'X': resetPose();      break;
      }
    }
  }

  // Logica de navegacion autonoma
  if (navegando) {
    navegarHacia(metaX, metaY);
  }

  // Imprimir posicion cada 500ms
  static unsigned long ultimaImpresion = 0;
  if (millis() - ultimaImpresion > 500) {
    Serial.print("X:"); Serial.print(x, 3);
    Serial.print(" Y:"); Serial.print(y, 3);
    Serial.print(" A:"); Serial.print(theta * 180.0 / PI, 1);
    Serial.print(" Izq:"); Serial.print(pulsosIzq);
    Serial.print(" Der:"); Serial.println(pulsosDer);
    ultimaImpresion = millis();
  }
}

// ============================================================
//  Odometria
// ============================================================
void actualizarOdometria() {
  int deltaIzq = pulsosIzq - lastPulsosIzq;
  int deltaDer = pulsosDer - lastPulsosDer;
  lastPulsosIzq = pulsosIzq;
  lastPulsosDer = pulsosDer;

  if (deltaIzq == 0 && deltaDer == 0) return;

  float distIzq = deltaIzq * DIST_POR_TICK;
  float distDer = deltaDer * DIST_POR_TICK;
  float distMedia = (distIzq + distDer) / 2.0;

  float deltaTheta = (distDer - distIzq) / BASE_RUEDAS;

  x     += distMedia * cos(theta + deltaTheta / 2.0);
  y     += distMedia * sin(theta + deltaTheta / 2.0);
  theta += deltaTheta;

  // Normalizar theta entre -PI y PI
  while (theta >  PI) theta -= 2 * PI;
  while (theta < -PI) theta += 2 * PI;
}

// ============================================================
//  Navegacion autonoma hacia (gx, gy)
// ============================================================
void navegarHacia(float gx, float gy) {
  float dx = gx - x;
  float dy = gy - y;
  float distancia = sqrt(dx * dx + dy * dy);

  if (distancia < TOL_POS) {
    detener();
    navegando = false;
    Serial.println("Meta alcanzada!");
    return;
  }

  // Angulo hacia la meta
  float anguloMeta = atan2(dy, dx);
  float error = anguloMeta - theta;

  // Normalizar error entre -PI y PI
  while (error >  PI) error -= 2 * PI;
  while (error < -PI) error += 2 * PI;

  if (abs(error) > TOL_ANG) {
    // Primero orientarse hacia la meta
    if (error > 0) girarIzquierda();
    else           girarDerecha();
  } else {
    // Ya orientado, avanzar
    moverAdelante();
  }
}

// ============================================================
//  Funciones de movimiento
// ============================================================
void moverAdelante() {
  motorIzq.run(FORWARD);
  motorDer.run(FORWARD);
}

void moverAtras() {
  motorIzq.run(BACKWARD);
  motorDer.run(BACKWARD);
}

void girarDerecha() {
  motorIzq.run(FORWARD);
  motorDer.run(RELEASE);
}

void girarIzquierda() {
  motorDer.run(FORWARD);
  motorIzq.run(RELEASE);
}

void detener() {
  motorIzq.run(RELEASE);
  motorDer.run(RELEASE);
}

void resetPose() {
  x = 0; y = 0; theta = 0;
  pulsosIzq = 0; pulsosDer = 0;
  lastPulsosIzq = 0; lastPulsosDer = 0;
  Serial.println("Posicion reseteada");
}
