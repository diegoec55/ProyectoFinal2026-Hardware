#include <WiFi.h>
#include <Wire.h>
#include <HTTPClient.h>

#include <ArduinoJson.h>

#include "MAX30105.h"
#include "heartRate.h"

#include <MPU6050.h>

// ======================================================
// CONFIGURACIÓN WIFI
// ======================================================

const char* ssid = "SY-FIBER-2.4";
const char* password = "Cc04Jc14DcAr1985";

// Endpoint API Node.js
const char* serverName = "http://192.168.1.21:3000/api/data";

// ======================================================
// SENSOR MAX30102
// ======================================================

MAX30105 particleSensor;

const byte RATE_SIZE = 4;

byte rates[RATE_SIZE];
byte rateSpot = 0;

long lastBeat = 0;

float beatsPerMinute;
int beatAvg = 0;

// ======================================================
// SENSOR MPU6050
// ======================================================

MPU6050 mpu;

// Valores crudos del acelerómetro y giroscopio
int16_t ax, ay, az;
int16_t gx, gy, gz;

// Valores convertidos
float accX;
float accY;
float accZ;

// Magnitud total de aceleración
float accMagnitude;

// Estado de caída
bool fallDetected = false;

// ======================================================
// TEMPORIZADORES
// ======================================================

// envío de datos a la API cada 5 segundos
unsigned long ultimoEnvio = 0;
const unsigned long INTERVALO_ENVIO = 5000;

// lectura del MPU6050 cada 20ms (~50Hz)
unsigned long ultimaLecturaMPU = 0;
const unsigned long INTERVALO_MPU = 20;

// ======================================================
// FUNCION: LEER MPU6050
// ======================================================

void leerMPU()
{
    // Obtener acelerómetro y giroscopio
    mpu.getMotion6(
        &ax,
        &ay,
        &az,
        &gx,
        &gy,
        &gz
    );

    // Convertir a unidades "g"
    accX = ax / 16384.0;
    accY = ay / 16384.0;
    accZ = az / 16384.0;

    // Magnitud total
    accMagnitude = sqrt(
        accX * accX +
        accY * accY +
        accZ * accZ
    );
}

// ======================================================
// FUNCION: DETECTAR CAIDA
// ======================================================

bool detectarCaida()
{
    /*
      Un cuerpo quieto suele medir ~1g

      Si aparece un pico superior a 2.5g
      consideramos una posible caída.

      Averiguar para mas adelante implementar, SI ES POSIBLE(ver funcion matemat):
      - caída libre
      - impacto
      - inmovilidad posterior
    */

    if (accMagnitude > 2.5)
    {
        return true;
    }

    return false;
}

// ======================================================
// FUNCION: ENVIAR DATOS A LA API
// ======================================================

void enviarDatos()
{
    if (WiFi.status() != WL_CONNECTED)
    {
        Serial.println("WiFi desconectado");
        return;
    }

    HTTPClient http;

    http.begin(serverName);

    http.setTimeout(1500);

    http.addHeader(
        "Content-Type",
        "application/json"
    );

    // ==================================================
    // CREAR JSON CON ARDUINOJSON
    // ==================================================

    StaticJsonDocument<256> doc;

    doc["user_id"] = 3;
    doc["heart_rate"] = beatAvg;

    // Todavía no están implementados
    doc["blood_oxygen"] = nullptr;
    doc["temperature"] = nullptr;

    doc["fall_detected"] = fallDetected;

    doc["acc_x"] = accX;
    doc["acc_y"] = accY;
    doc["acc_z"] = accZ;

    doc["acc_magnitude"] = accMagnitude;

    String jsonData;

    serializeJson(doc, jsonData);

    Serial.println("JSON enviado:");
    Serial.println(jsonData);

    int httpResponseCode =
        http.POST(jsonData);

    Serial.print("HTTP Code: ");
    Serial.println(httpResponseCode);

    http.end();
}

// ======================================================
// SETUP
// ======================================================

void setup()
{
    Serial.begin(115200);

    Serial.println();
    Serial.println("Iniciando sistema");

    // Bus I2C
    Wire.begin(21, 22);

    // ==================================================
    // WIFI
    // ==================================================

    WiFi.begin(
        ssid,
        password
    );

    Serial.print("Conectando WiFi");

    while (WiFi.status() != WL_CONNECTED)
    {
        delay(500);
        Serial.print(".");
    }

    Serial.println();
    Serial.println("WiFi conectado");

    Serial.println(
        WiFi.localIP()
    );

    // ==================================================
    // MAX30102
    // ==================================================

    if (!particleSensor.begin(
        Wire,
        I2C_SPEED_STANDARD))
    {
        Serial.println(
            "MAX30102 no encontrado"
        );

        while (1);
    }

    particleSensor.setup(
        0x2F,
        2,
        2,
        100,
        411,
        4096
    );

    particleSensor.setPulseAmplitudeRed(0x2F);
    particleSensor.setPulseAmplitudeIR(0x2F);

    Serial.println(
        "MAX30102 listo"
    );

    // ==================================================
    // MPU6050
    // ==================================================

    mpu.initialize();

    Serial.println("Leyendo acelerometro...");

    int16_t ax, ay, az;
    int16_t gx, gy, gz;

    mpu.getMotion6(
      &ax,
      &ay,
      &az,
      &gx,
      &gy,
      &gz
    );

    Serial.print("AX: ");
    Serial.println(ax);

    Serial.print("AY: ");
    Serial.println(ay);

    Serial.print("AZ: ");
    Serial.println(az);

    Serial.println("MPU6050 inicializando");
}

// ======================================================
// LOOP PRINCIPAL
// ======================================================

void loop()
{
    unsigned long ahora = millis();

    // ==================================================
    // LEER MPU6050 A 50Hz
    // ==================================================

    if (ahora - ultimaLecturaMPU >= INTERVALO_MPU)
    {
        ultimaLecturaMPU = ahora;

        leerMPU();

        fallDetected = detectarCaida();
    }

    // ==================================================
    // LEER MAX30102
    // ==================================================

    long irValue = particleSensor.getIR();

    if (irValue > 30000)
    {
        if (checkForBeat(irValue))
        {
            long delta =
                millis() - lastBeat;

            lastBeat = millis();

            beatsPerMinute =
                60 / (delta / 1000.0);

            if (
                beatsPerMinute > 55 &&
                beatsPerMinute < 180
            )
            {
                rates[rateSpot++] =
                    (byte)beatsPerMinute;

                rateSpot %= RATE_SIZE;

                beatAvg = 0;

                for (
                    byte x = 0;
                    x < RATE_SIZE;
                    x++
                )
                {
                    beatAvg += rates[x];
                }

                beatAvg /= RATE_SIZE;

                Serial.print("BPM: ");
                Serial.println(beatAvg);
            }
        }
    }
    else
    {
        beatAvg = 0;
    }

    // ==================================================
    // ENVIAR DATOS CADA 5 SEGUNDOS
    // ==================================================

    if (ahora - ultimoEnvio >= INTERVALO_ENVIO)
    {
        ultimoEnvio = ahora;

        if (beatAvg > 0)
        {
            enviarDatos();
        }
    }
}