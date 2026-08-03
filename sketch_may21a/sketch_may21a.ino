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
const char* serverName = "http://192.168.1.21:3000/api/health/data";

// ======================================================
// SENSOR MAX30102
// ======================================================

MAX30105 particleSensor;

const byte RATE_SIZE = 2; //antes 4

byte rates[RATE_SIZE];
byte rateSpot = 0;

long lastBeat = 0;

float beatsPerMinute;
int beatAvg = 0;
int bloodOxygen = 0;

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
// IDENTIFICADOR ÚNICO DEL ESP32
// ======================================================

// Se obtiene automáticamente del chip.
// Cada ESP32 posee uno diferente de fábrica.
char deviceSerial[17];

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
    // Convertir lecturas del giroscopio a Grados por Segundo (°/s)
    float gyroX = gx / 131.0;
    float gyroY = gy / 131.0;
    float gyroZ = gz / 131.0;

    // Calcular la magnitud total del giro
    float rotMagnitude = sqrt(
        gyroX * gyroX +
        gyroY * gyroY +
        gyroZ * gyroZ
    );

    // Si gira a más de 200 grados por segundo, se considera un volteo brusco
    if (rotMagnitude > 200.0)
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

    doc["device_serial"] = deviceSerial;
    // Antes: doc["heart_rate"] = beatAvg;
    // Si beatAvg es 0, envía -1. Si no, envía el valor real.
    doc["heart_rate"] = (beatAvg == 0) ? -1 : beatAvg;

    // Antes: doc["blood_oxygen"] = nullptr;
    doc["blood_oxygen"] = (bloodOxygen == 0) ? -1 : bloodOxygen;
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

    Serial.println(WiFi.localIP());

    // ==================================================
    // NÚMERO DE SERIE DEL DISPOSITIVO
    // ==================================================

    // Obtener el identificador único del ESP32
    uint64_t chipId = ESP.getEfuseMac();

    sprintf(
        deviceSerial,
        "%04X%08X",
        (uint16_t)(chipId >> 32),
        (uint32_t)chipId
    );

    Serial.print("Serial del dispositivo: ");
    Serial.println(deviceSerial);

    // ==================================================
    // MAX30102
    // ==================================================

    if (!particleSensor.begin(
        Wire,
        I2C_SPEED_STANDARD))
    {
        Serial.println("MAX30102 no encontrado");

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

    Serial.println("MAX30102 listo");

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

        // probar caida simulada al girar la protoboard!!!!
        if (fallDetected) 
        {
            Serial.println("¡AVISO: Protoboard volteada!");
        }
    }

    // ==================================================
    // LEER MAX30102 (PULSO Y OXÍGENO)
    // ==================================================

    long irValue = particleSensor.getIR();
    long redValue = particleSensor.getRed(); // canal de luz roja

    if (irValue > 30000)
    {
        // --- Cálculo del Oxígeno en Sangre (SpO2) ---
        // Se calcula basándose en el ratio AC/DC de ambas señales de luz.
        if (redValue > 0 && irValue > 0) 
        {
            float ratio = (float)redValue / (float)irValue;
            
            // Fórmula matemática estándar empírica para el MAX30102
            float spo2Est = 110.0 - (25.0 * ratio); 

            // Validar que el porcentaje se mantenga en límites humanos reales
            if (spo2Est > 30.0 && spo2Est <= 100.0) 
            {
                bloodOxygen = (int)spo2Est;
            }
        }

        // --- Cálculo del Ritmo Cardíaco ---
        if (checkForBeat(irValue))
        {
            long delta = millis() - lastBeat;
            lastBeat = millis();

            beatsPerMinute = 60 / (delta / 1000.0);

            if (beatsPerMinute > 55 && beatsPerMinute < 180)
            {
                rates[rateSpot++] = (byte)beatsPerMinute;
                rateSpot %= RATE_SIZE;

                beatAvg = 0;

                for (byte x = 0; x < RATE_SIZE; x++)
                {
                    beatAvg += rates[x];
                }

                beatAvg /= RATE_SIZE;

                Serial.print("BPM: ");
                Serial.println(beatAvg);

                if (bloodOxygen > 0)
                {
                    Serial.print(" | Oxigeno (SpO2): ");
                    Serial.print(bloodOxygen);
                    Serial.println("%");
                }
                else
                {
                    Serial.println(" | Oxigeno: Calculando...");
                }

            }
        }

        

    }
    else
    {
        beatAvg = 0;
        bloodOxygen = 0;
    }

    // ==================================================
    // ENVIAR DATOS A LA API (CADA 5 SEGUNDOS O POR VOLTEO INSTANTÁNEO)
    // ==================================================

    // Condición 1: Pasaron 5 segundos Y hay un dedo puesto (beatAvg > 0)
    // Condición 2: Ocurrió un volteo (fallDetected es true, sin importar el dedo)
    if ((ahora - ultimoEnvio >= INTERVALO_ENVIO && beatAvg > 0) || fallDetected)
    {
        // Si entramos aquí por un volteo, imprimimos un aviso rápido en consola
        if (fallDetected) 
        {
            Serial.println("¡Volteo detectado! Enviando alerta inmediata a la API...");
        }

        ultimoEnvio = ahora; // Reiniciamos el temporizador

        enviarDatos(); // Envía el JSON con "fall_detected": true de inmediato

        // Evito que se envíen ráfagas de datos seguidas si la placa se queda volteada.
        // Si fue por volteo, forzamos una pequeña pausa de 2 segundos antes de volver a leer el MPU.
        if (fallDetected)
        {
            fallDetected = false;
            delay(2000); 
            ultimaLecturaMPU = millis(); // Ajustamos el tiempo para evitar saltos en el loop
        }
    }
}