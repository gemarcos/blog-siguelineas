// P4 Follow Line 
//
// Que hace el programa:
//  1. Espera a que el ESP32 le de la salida con el mensaje {GO}
//  2. Sigue la linea negra con los 3 sensores infrarrojos
//  3. Si pierde la linea, gira sobre si mismo hasta encontrarla
//  4. Cuando ve el obstaculo, frena y termina la vuelta
//
// Tareas de FreeRTOS: 
//  controlTask cada 5 ms: lee la linea y mueve los motores
//  sonarTask cada 15 ms: mide la distancia con el ultrasonido
//  serialTask habla con el ESP32 por el puerto serie


#include <Arduino_FreeRTOS.h>  // tareas
#include <semphr.h>   // semaforo que despierta a la tarea de control
#include <queue.h>    // colas para pasar mensajes entre tareas
#include <FastLED.h>    // LED RGB
#include <TimerOne.h>   // interrupcion cada 5 ms
#include "config.h"   // pines y valores ajustables

// Estados del robot 
const char WAITING   = 'W';   // esperando la salida
const char FOLLOWING = 'F';   // siguiendo la linea
const char SEARCHING = 'S';   // buscando la linea perdida
const char BRAKING   = 'B';   // frenando ante el obstaculo
const char FINISHED  = 'E';   // vuelta terminada (para repetir, boton reset)

// Datos que se pasan entre tareas 
// Mensajes que se mandan al ESP32 
const byte LINE_LOST         = 1;
const byte INIT_LINE_SEARCH  = 2;
const byte STOP_LINE_SEARCH  = 3;
const byte LINE_FOUND        = 4;
const byte OBSTACLE_DETECTED = 5;
const byte END_LAP           = 6;
const byte VISIBLE_LINE      = 7;
const byte ABORT             = 8;   // Robot se para si no encuentra la linea

struct Message {
  byte name;    // uno de los de arriba
  long value;   // su numero (0 si no lleva)
};

// Datos del robot en un momento concreto (sensores, distancia, motores y estado)
// Se mandan al panel 5 veces por segundo para ver que esta haciendo.
struct Telemetry {
  byte ir[3];   // infrarrojos: 0 (blanco) a 100 (negro)
  byte cm;    // 255 = nada delante
  int left, right;    // potencia de cada lado, negativo = atras
  char state;
};

SemaphoreHandle_t controlTick;  // avisa a controlTask cada 5 ms
QueueHandle_t messages;   // mensajes de controlTask a serialTask
QueueHandle_t telemetry;    // ultimos datos para el panel

const int FAR_CM = 255;   // distancia cuando no hay nada delante
volatile bool goReceived = false;   // true cuando llega {GO}
volatile byte distanceCm = FAR_CM;    // ultima distancia medida

// Variables de controlTask 
char state = WAITING;
unsigned long now = 0;    // millis() al empezar este ciclo
unsigned long lapStart = 0;   // millis() al empezar la vuelta
unsigned long stateStart = 0;   // millis() al empezar a buscar o a frenar

long ir[3];   // sensor infrarrojo
bool lineVisible = false;   // true si algun sensor ve la linea
int error = 0;    // -1000 (linea a la izq) a 1000 (linea a la der)
int lastError = 0;    // error del ciclo anterior
float derivative = 0;   // como de rapido cambia el error
int side = 1;   // ultimo lado de la linea: 1 derecha, -1 izquierda
int speed = MIN_SPEED;    // velocidad actual
int motorLeft = 0;    // potencia puesta en cada lado
int motorRight = 0;

int lostCount = 0;    // ciclos seguidos sin ver la linea
int foundCount = 0;   // ciclos seguidos viendola mientras busca
unsigned long totalCycles = 0;  // para calcular el % de linea vista
unsigned long lineCycles = 0;

CRGB leds[1];
int ledColor = -1;    // 1 verde, 0 rojo, -1 sin encender todavia


// MOTORES
// De -255 (atras) a 255 (adelante)
void setMotors(int left, int right) {
  motorLeft = constrain(left, -255, 255);
  motorRight = constrain(right, -255, 255);
  digitalWrite(PIN_Motor_BIN_1, motorLeft >= 0);    // sentido de giro  (izquierda)
  digitalWrite(PIN_Motor_AIN_1, motorRight >= 0);   //(derecha)
  analogWrite(PIN_Motor_PWMB, abs(motorLeft));      // potencia
  analogWrite(PIN_Motor_PWMA, abs(motorRight));
}

void stopMotors() {
  setMotors(0, 0);
  digitalWrite(PIN_Motor_STBY, LOW);
}


// Sensores de linea y LED 
// Lee los 3 infrarrojos y calcula hacia que lado esta la linea
void readLine() {
  const byte pins[3] = {PIN_IR_LEFT, PIN_IR_MIDDLE, PIN_IR_RIGHT};
  lineVisible = false;
  for (int i = 0; i < 3; i++) {
    // Pasamos la lectura a una escala de 0 (suelo) a 1000 (linea)
    long value = analogRead(pins[i]) - IR_FLOOR[i];
    value = value * 1000 / (IR_LINE[i] - IR_FLOOR[i]);
    ir[i] = constrain(value, 0, 1000);
    if (ir[i] > LINE_THRESHOLD) lineVisible = true;
  }

  if (lineVisible) {
    error = (ir[2] - ir[0]) * 1000 / (ir[0] + ir[1] + ir[2]);
    if (error > 100) side = 1;
    if (error < -100) side = -1;
  }
}

// LED verde si se ve la linea y rojo si no. Solo se escribe cuando cambia.
void updateLed() {
  if (ledColor == lineVisible) return;
  ledColor = lineVisible;
  if (lineVisible) {
    FastLED.showColor(CRGB(0, 255, 0));
  } else {
    FastLED.showColor(CRGB(255, 0, 0));
  }
}


// Que hace el robot en cada estado 
// Deja el mensaje en la cola y serialTask lo manda al ESP32
void sendMessage(byte name, long value) {
  Message m;
  m.name = name;
  m.value = value;
  xQueueSend(messages, &m, 0);  // 0: Si la cola esta llena no manda nada
}

void waitForGo() {
  if (goReceived) {
    lapStart = now;
    lastError = error;
    digitalWrite(PIN_Motor_STBY, HIGH);   // encender los motores
    state = FOLLOWING;
  }
}

void followLine() {
  int cm = distanceCm;

  // Si hay obstaculo delante frena y termina la vuelta
  if (cm <= STOP_CM) {
    setMotors(-BRAKE_PWM, -BRAKE_PWM);
    stateStart = now;
    sendMessage(OBSTACLE_DETECTED, cm);
    sendMessage(END_LAP, now - lapStart);
    sendMessage(VISIBLE_LINE, lineCycles * 10000 / totalCycles);  
    state = BRAKING;
    return;
  }

  // Si no se ve la linea, girar a tope hacia el ultimo lado donde estaba y
  // si pasan varios ciclos sin verla, se da por perdida.
  if (lineVisible) {
    lostCount = 0;
  } else {
    lostCount++;
    if (lostCount >= LOST_CYCLES) {
      sendMessage(LINE_LOST, 0);
      sendMessage(INIT_LINE_SEARCH, 0);
      foundCount = 0;
      stateStart = now;
      state = SEARCHING;
      return;
    }
    error = side * 1000;
  }

  // Controlador PD para calcular cuanto hay que girar
  derivative = derivative + D_FILTER * ((error - lastError) - derivative);
  lastError = error;
  int turn = KP * error + KD * derivative;

  // Velocidad maxima en recta y mas baja cuanto mas cerrada es la curva
  // Frena al momento, pero acelera poco a poco para no derrapar
  long e = abs(error);
  int target = BASE_SPEED - (BASE_SPEED - MIN_SPEED) * e / 1000 * e / 1000;
  if (target < speed) {
    speed = target;
  } else {
    speed = min(target, speed + ACCEL_STEP);
  }

  // Va despacio cerca del obstáculo
  int base = speed;
  if (cm <= SLOW_CM) base = min(base, SLOW_SPEED);

  setMotors(base + turn, base - turn);
}

void searchLine() {
  if (lineVisible) {
    foundCount++;
  } else {
    foundCount = 0;
  }

  // Si encuentra la linea vuelve a seguirla
  if (foundCount >= FOUND_CYCLES) {
    sendMessage(STOP_LINE_SEARCH, 0);
    sendMessage(LINE_FOUND, 0);
    lostCount = 0;
    derivative = 0;
    lastError = error;
    speed = MIN_SPEED;    // salir despacio
    state = FOLLOWING;
    return;
  }

  // para si lleva demasiado tiempo buscando 
  unsigned long elapsed = now - stateStart;
  if (elapsed >= SEARCH_TIMEOUT_MS) {
    stopMotors();
    sendMessage(ABORT, 0);
    state = FINISHED;
    return;
  }

  // Girar sobre si mismo primero hacia el ultimo lado visto y luego hacia el otro
  int direction = side;
  if (elapsed >= SEARCH_FLIP_MS) direction = -side;
  setMotors(direction * SEARCH_SPEED, -direction * SEARCH_SPEED);
}

void brake() {
  if (now - stateStart >= BRAKE_MS) {
    stopMotors();
    state = FINISHED;
  }
}

// Guarda los datos actuales para el panel
void saveTelemetry() {
  Telemetry t;
  for (int i = 0; i < 3; i++) {
    t.ir[i] = ir[i] / 10;
  }
  t.cm = distanceCm;
  t.left = motorLeft;
  t.right = motorRight;
  t.state = state;
  xQueueOverwrite(telemetry, &t);   // sustituye a los datos anteriores
}


// CONTROL DEL ROBOT
// Interrupcion de TimerOne cada 5 ms
void onTimer() {
  BaseType_t taskWoken = pdFALSE;
  xSemaphoreGiveFromISR(controlTick, &taskWoken);
  if (taskWoken) taskYIELD();   // pasar a controlTask
}

void controlTask(void *) {
  int telemetryCount = 0;
  Timer1.initialize(CONTROL_PERIOD_US);
  Timer1.attachInterrupt(onTimer);

  while (true) {
    xSemaphoreTake(controlTick, portMAX_DELAY);   // esperar a los 5 ms

    now = millis();
    readLine();
    updateLed();

    // Contar cuanto tiempo se ve la linea durante la vuelta
    if (state == FOLLOWING || state == SEARCHING) {
      totalCycles++;
      if (lineVisible) lineCycles++;
    }

    if (state == WAITING) waitForGo();
    else if (state == FOLLOWING) followLine();
    else if (state == SEARCHING) searchLine();
    else if (state == BRAKING) brake();

    telemetryCount++;
    if (TELEMETRIA && telemetryCount >= TELEMETRY_EVERY) {
      telemetryCount = 0;
      saveTelemetry();
    }
  }
}


// ULTRASONIDO
// Devuelve la distancia en cm, o FAR_CM si no hay nada delante
int measureDistance() {
  vTaskSuspendAll();
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long time = pulseInLong(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  xTaskResumeAll();

  int cm = time / 58;   // el sonido tarda 58 us por cm (ida y vuelta)
  if (cm == 0) return FAR_CM;   // no ha vuelto el eco
  return cm;
}

void sonarTask(void *) {
  int lastCm = FAR_CM;
  while (true) {
    if (digitalRead(ECHO_PIN) == LOW) {   // el eco anterior ya ha terminado
      int cm = measureDistance();
      // solo se hace caso si la medida anterior tambien era cercana
      if (cm <= SLOW_CM && lastCm > 2 * SLOW_CM) {
        distanceCm = FAR_CM;
      } else {
        distanceCm = cm;
      }
      lastCm = cm;
    }
    vTaskDelay(1);    // 1 tick = 15 ms
  }
}


// ESP32
// Lee lo que manda el ESP32 y busca el mensaje {GO}
void readSerial() {
  static char text[8];
  static int length = 0;

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '{') {
      length = 0;   // empieza un mensaje
    } else if (c == '}') {
      text[length] = '\0';    // fin del texto
      if (strcmp(text, "GO") == 0) goReceived = true;
      length = 0;
    } else if (length < 7) {
      text[length] = c;
      length++;
    }
  }
}

// Escribe el mensaje entre llaves
void printMessage(byte name, long value) {
  if (name == LINE_LOST) {
    Serial.print(F("{LINE_LOST}"));
  } else if (name == INIT_LINE_SEARCH) {
    Serial.print(F("{INIT_LINE_SEARCH}"));
  } else if (name == STOP_LINE_SEARCH) {
    Serial.print(F("{STOP_LINE_SEARCH}"));
  } else if (name == LINE_FOUND) {
    Serial.print(F("{LINE_FOUND}"));
  } else if (name == ABORT) {
    Serial.print(F("{ABORT}"));
  } else if (name == OBSTACLE_DETECTED) {
    Serial.print(F("{OBSTACLE_DETECTED:"));
    Serial.print(value);
    Serial.print('}');
  } else if (name == END_LAP) {
    Serial.print(F("{END_LAP:"));
    Serial.print(value);
    Serial.print('}');
  } else if (name == VISIBLE_LINE) {
    Serial.print(F("{VISIBLE_LINE:"));
    Serial.print(value / 100.0, 2);
    Serial.print('}');
  }
}

// Escribe {T:izq,centro,der,cm,motorIzq,motorDer,estado}
void printTelemetry(Telemetry t) {
  Serial.print(F("{T:"));
  for (int i = 0; i < 3; i++) {
    Serial.print(t.ir[i]);
    Serial.print(',');
  }
  Serial.print(t.cm);
  Serial.print(',');
  Serial.print(t.left);
  Serial.print(',');
  Serial.print(t.right);
  Serial.print(',');
  Serial.print(t.state);
  Serial.print('}');
}

// Escribe {CFG:velocidadRecta,velocidadMinima,KP,KD}
void printConfig() {
  Serial.print(F("{CFG:"));
  Serial.print(BASE_SPEED);
  Serial.print(',');
  Serial.print(MIN_SPEED);
  Serial.print(',');
  Serial.print(KP, 2);
  Serial.print(',');
  Serial.print(KD, 2);
  Serial.print('}');
}

void serialTask(void *) {
  Message m;
  Telemetry t;
  unsigned long lastReady = 0;
  bool configSent = false;

  while (true) {
    readSerial();

    // Avisaa al ESP32 cada 200 ms de que está listos, hasta que llegue {GO}
    if (!goReceived && millis() > START_DELAY_MS && millis() - lastReady >= 200) {
      lastReady = millis();
      Serial.print(F("{READY}"));
    }

    // Mensajes de la vuelta 
    if (xQueueReceive(messages, &m, 1) == pdTRUE) {
      printMessage(m.name, m.value);
    }

    // Datos para el panel
    if (TELEMETRIA) {
      if (goReceived && !configSent) {
        configSent = true;
        printConfig();
      }
      // Solo si hay sitio para escribirlos enteros sin esperar
      if (Serial.availableForWrite() >= 40 && xQueueReceive(telemetry, &t, 0) == pdTRUE) {
        printTelemetry(t);
      }
    }
  }
}


// ERRORES
// Para el robot y deja el LED en azul
void fatalError() {
  digitalWrite(PIN_Motor_STBY, LOW);
  FastLED.showColor(CRGB(0, 0, 255));
  while (true) {}
}

// FreeRTOS llama a estas dos funciones si se queda sin memoria
void vApplicationMallocFailedHook() { fatalError(); }
void vApplicationStackOverflowHook(TaskHandle_t, char *) { fatalError(); }


// ARRANQUE
// Pone el ultrasonido mirando al frente
void centerServo() {
  pinMode(PIN_SERVO, OUTPUT);
  for (int i = 0; i < 25; i++) {    // 25 pulsos, medio segundo
    digitalWrite(PIN_SERVO, HIGH);
    delayMicroseconds(SERVO_CENTER_US);
    digitalWrite(PIN_SERVO, LOW);
    for (int ms = 0; ms < 20; ms++) {   // esperar 20 ms
      delayMicroseconds(1000);
    }
  }
}

void setup() {
  pinMode(PIN_Motor_STBY, OUTPUT);
  digitalWrite(PIN_Motor_STBY, LOW);    // motores apagados hasta {GO}
  pinMode(PIN_Motor_AIN_1, OUTPUT);
  pinMode(PIN_Motor_BIN_1, OUTPUT);
  pinMode(PIN_Motor_PWMA, OUTPUT);
  pinMode(PIN_Motor_PWMB, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  centerServo();

  Serial.begin(9600);   // ESP32 
  FastLED.addLeds<NEOPIXEL, PIN_RGBLED>(leds, 1);
  FastLED.setBrightness(20);

  controlTick = xSemaphoreCreateBinary();
  messages = xQueueCreate(8, sizeof(Message));    // caben 8 mensajes
  telemetry = xQueueCreate(1, sizeof(Telemetry)); // solo los ultimos datos
  if (controlTick == NULL || messages == NULL || telemetry == NULL) fatalError();

  // funcion, nombre, memoria (bytes), parametro, prioridad, handle.
  if (xTaskCreate(controlTask, "ctl", 170, NULL, 3, NULL) != pdPASS) fatalError();
  if (xTaskCreate(sonarTask, "son", 150, NULL, 2, NULL) != pdPASS) fatalError();
  if (xTaskCreate(serialTask, "com", 210, NULL, 1, NULL) != pdPASS) fatalError();
}

void loop() {}                
