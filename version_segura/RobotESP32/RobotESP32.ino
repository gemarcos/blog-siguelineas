// P4 Follow Line - ESP32-CAM
//1. Se conecta al WiFi y al servidor MQTT.
//2. Lee los mensajes que manda el Arduino por el puerto serie.
//3. Publica en MQTT el JSON y publica un ping cada 4 segundos para comprobar conexión

#include <WiFi.h>
#include <Adafruit_MQTT.h>
#include <Adafruit_MQTT_Client.h>
#include "secrets.h"    // usuario y contrasena del WiFi 

//Datos del equipo y del servidor
#define TEAM_NAME   "MontamosTuCoche"
#define TEAM_ID     "13"
#define TOPIC       "/SETR/2026/13/"
#define MQTT_SERVER "193.147.79.117"
#define MQTT_PORT   21883

// Topic extra para el programa Panel
#define PANEL_TOPIC "SETR-panel/2026/13"

// Pines del puerto serie hacia el UNO 

#define RXD2 33
#define TXD2 4

#define PING_PERIOD 4000    // ms entre PING

WiFiClient net;
Adafruit_MQTT_Client mqtt(&net, MQTT_SERVER, MQTT_PORT);

String buffer = "";   // mensaje del UNO que se esta leyendo
bool lapActive = false;   // true desde START_LAP hasta END_LAP
unsigned long lapStart = 0;   // millis() al empezar la vuelta
unsigned long nextPing = 0;     // cuando toca el siguiente PING (ms desde lapStart)
unsigned long lastKeepAlive = 0;



void connectWiFi() {
  Serial.println("Conectando a la WiFi...");
  WiFi.disconnect(true);
  WiFi.mode(WIFI_STA);
  if (USE_EDUROAM) {
    WiFi.begin("eduroam", WPA2_AUTH_PEAP, EAP_IDENTITY, EAP_USERNAME, EAP_PASSWORD);
  } else {
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);  // anclaje wifi
  }
  // espera como mucho 15 segundos
  for (int i = 0; i < 60 && WiFi.status() != WL_CONNECTED; i++) {
    delay(250);
  }
  if (WiFi.status() == WL_CONNECTED) {
    WiFi.setSleep(false);   // asi publica mas rapido
    Serial.print("IP: ");
    Serial.println(WiFi.localIP());
  }
}

// Devuelve true si hay WiFi y MQTT e intenta reconectar sino
bool checkConnection() {
  if (WiFi.status() == WL_CONNECTED && mqtt.connected()) {
    return true;
  }
  if (WiFi.status() != WL_CONNECTED) {
    connectWiFi();
    if (WiFi.status() != WL_CONNECTED) return false;
  }
  int8_t error = mqtt.connect();
  if (error != 0) {
    Serial.println(mqtt.connectErrorString(error));
    mqtt.disconnect();
    delay(500);
    return false;
  }
  Serial.println("MQTT conectado");
  return true;
}


// Publica {"team_name":..., "id":..., "action":..., <extra>}
// extra son campos adicionales, por ejemplo, "time":4000
// Devuelve true si se ha publicado bien
bool publishAction(String action, String extra) {
  String json = "{\"team_name\":\"" TEAM_NAME "\",\"id\":\"" TEAM_ID "\",\"action\":\""
                + action + "\"" + extra + "}";
  if (mqtt.publish(TOPIC, json.c_str())) {
    Serial.println("MQTT " + json);
    return true;
  }
  Serial.println("MQTT ERROR " + json);
  mqtt.disconnect();    // en la siguiente vuelta de loop() se reconecta
  return false;
}

// true si el texto solo tiene numeros, puntos, comas o signos menos.
// Asi, si no se publica un JSON roto si llega basura por el puerto serie
bool onlyNumbers(String s) {
  if (s.length() == 0) return false;
  for (int i = 0; i < s.length(); i++) {
    char c = s[i];
    if (!isDigit(c) && c != '.' && c != ',' && c != '-') return false;
  }
  return true;
}


// Recibe el texto de dentro de las llaves, por ejemplo "END_LAP:12260"
void handleMessage(String msg) {
  // separa "ACCION:valor"
  String action = msg;
  String value = "";
  int colon = msg.indexOf(':');
  if (colon >= 0) {
    action = msg.substring(0, colon);
    value = msg.substring(colon + 1);
  }

  if (action == "READY") {
    // Si ha empezado el recorrido o hemos llamado al START_LAP enviamos el GO
    if (lapActive) {
      Serial2.print("{GO}");
    } else if (publishAction("START_LAP", "")) {
      Serial2.print("{GO}");
      lapActive = true;
      lapStart = millis();
      nextPing = 0;
    }
  }
  else if (action == "LINE_LOST" || action == "INIT_LINE_SEARCH" ||
           action == "STOP_LINE_SEARCH" || action == "LINE_FOUND") {
    publishAction(action, "");
  }
  else if (action == "OBSTACLE_DETECTED" && onlyNumbers(value)) {
    publishAction(action, ",\"distance\":" + value);
  }
  else if (action == "END_LAP" && onlyNumbers(value)) {
    publishAction(action, ",\"time\":" + value);
    lapActive = false;
  }
  else if (action == "VISIBLE_LINE" && onlyNumbers(value)) {
    publishAction(action, ",\"value\":" + value);
  }
  else if (action == "ABORT") {
    lapActive = false;  // el robot no encontro la linea y se paro
  }
  // Mensajes solo para el Panel
  else if (action == "CFG" && onlyNumbers(value)) {
    mqtt.publish(PANEL_TOPIC, ("{\"cfg\":[" + value + "]}").c_str());
  }
  else if (action == "T") {
    // value = "izq,centro,der,cm,motorIzq,motorDer,estado" 
    int last = value.lastIndexOf(',');
    String numbers = value.substring(0, last);
    String state = value.substring(last + 1);
    if (last > 0 && onlyNumbers(numbers) && state.length() == 1) {
      mqtt.publish(PANEL_TOPIC, ("{\"t\":[" + numbers + "],\"st\":\"" + state + "\"}").c_str());
    }
  }
}

// Lee lo que haya llegado por el puerto serie y se descarta si no tiene conexión
void readSerial(bool connected) {
  while (Serial2.available()) {
    char c = Serial2.read();
    if (c == '{') {
      buffer = ""; //principio del mensaje
    } else if (c == '}') {
      if (connected) handleMessage(buffer);
      buffer = "";
    } else if (buffer.length() < 40) {
      buffer += c;
    }
  }
}



void setup() {
  Serial.begin(115200);   // mensajes para depurar
  Serial2.setRxBufferSize(1024);    // por si conectar tarda un poco
  Serial2.begin(9600, SERIAL_8N1, RXD2, TXD2);   // UNO (switch S1 en CAM)
}

void loop() {
  bool connected = checkConnection();
  readSerial(connected);

  unsigned long now = millis();

  // ping cada 4 segundos mientras dura la vuelta 
  if (connected && lapActive && now - lapStart >= nextPing) {
    publishAction("PING", ",\"time\":" + String(now - lapStart));
    nextPing += PING_PERIOD;
  }

  //cada 30 s comprobamos que el servidor sigue ahi
  if (connected && !lapActive && now - lastKeepAlive >= 30000) {
    lastKeepAlive = now;
    if (!mqtt.ping()) mqtt.disconnect();
  }

  delay(5);
}
