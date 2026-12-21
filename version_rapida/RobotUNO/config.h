// Pines y valores ajustables del robot
#pragma once

// PINES
#define TRIG_PIN 13   // pulso del ultrasonido
#define ECHO_PIN 12   // eco
#define PIN_IR_LEFT   A2   // infrarrojos
#define PIN_IR_MIDDLE A1
#define PIN_IR_RIGHT  A0
#define PIN_Motor_STBY  3   // enciende o apaga los motores
#define PIN_Motor_AIN_1 7   // sentido de giro (derecha)
#define PIN_Motor_PWMA  5   // potencia (derecha)
#define PIN_Motor_BIN_1 8   // sentido de giro (izquierda)
#define PIN_Motor_PWMB  6   // potencia (izquierda)
#define PIN_RGBLED 4   // LED RGB
#define PIN_SERVO 10   // servo donde el ultrasonido

// SENSORES DE LINEA
// Valores medidos calibrados
const int IR_FLOOR[3] = { 36,  34,  33};   // sobre el suelo blanco
const int IR_LINE[3]  = {750, 560, 690};   // sobre la linea negra
const int LINE_THRESHOLD = 300;   // de 0 a 1000, por encima hay linea

// CONTROLADOR PD
const unsigned long CONTROL_PERIOD_US = 5000;   // intervalo de control (5 ms)
const float KP = 0.28;   
const float KD = 2.00;   
const float D_FILTER = 0.5;   

// VELOCIDAD
const int BASE_SPEED = 255;   // en recta
const int MIN_SPEED  = 130;   // en las curvas mas cerradas
const int ACCEL_STEP = 6;   // aceleracion

// LINEA PERDIDA
const int LOST_CYCLES  = 6;   // ciclos sin ver la linea hasta dar por perdida
const int FOUND_CYCLES = 2;   // ciclos viendo la linea para darla por encontrada
const int SEARCH_SPEED = 140;   // velocidad al girar sobre si mismo
const int SEARCH_FLIP_MS    = 1200;   // tiempo girando hacia el ultimo lado visto
const int SEARCH_TIMEOUT_MS = 5000;   // tiempo maximo buscando

// OBSTACULO
const int SLOW_CM  = 25;   // distancia para a ir despacio
const int SLOW_SPEED = 100;   // velocidad cerca del obstaculo
const int STOP_CM  = 9;   // distancia para frenar
const int BRAKE_PWM = 120;   // potencia hacia atras para frenar
const int BRAKE_MS  = 50;   // tiempo frenando
const unsigned long ECHO_TIMEOUT_US = 3500;   // espera maxima del eco 

// ARRANQUE
const int SERVO_CENTER_US = 2142;   // pulso para que el ultrasonido mire defrente
const int START_DELAY_MS = 2000;  

// PANEL
// 1 manda los datos al panel y 0 no los manda
#define TELEMETRIA 1
const int TELEMETRY_EVERY = 40;   // ciclos entre envios
