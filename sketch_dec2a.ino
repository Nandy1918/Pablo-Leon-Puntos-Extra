/*
 * Proyecto: Diagnóstico de Consumo Eléctrico y Detección de Impactos Vehiculares
 * Sensores: ACS712 (Corriente Analógica) + ADXL345 (Acelerómetro Triaxial I2C)
 * Materia: Autotrónica - UPS
 */

#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_ADXL345_U.h>
#include <LiquidCrystal.h>

// Pantalla LCD 16x2 (RS, E, D4, D5, D6, D7)
LiquidCrystal lcd(12, 11, 10, 9, 7, 6);

// Objeto acelerómetro ADXL345 (ID único 12345)
Adafruit_ADXL345_Unified accel = Adafruit_ADXL345_Unified(12345);

const int pinACS712 = A0; // Entrada analógica del sensor de corriente
const int pinAlerta = 8;  // Salida LED de protección / impacto

// Parámetros ACS712 versión 20A (Sensibilidad = 100 mV/A = 0.100 V/A, Offset = 2.50 V)
const float SENSIBILIDAD = 0.100;
const float VOLTAJE_CERO = 2.50;

unsigned long ultimoRefresco = 0;

void setup() {
  Serial.begin(9600);
  pinMode(pinAlerta, OUTPUT);

  lcd.begin(16, 2);
  lcd.print("DIAG. VEHICULAR ");
  lcd.setCursor(0, 1);
  lcd.print("Iniciando...    ");
  delay(600);

  // Inicializar ADXL345 por bus I2C (dirección 0x53)
  if (!accel.begin()) {
    lcd.clear();
    lcd.print("Error ADXL345   ");
    while (1);
  }
  accel.setRange(ADXL345_RANGE_4_G); // Rango ±4G para dinámica automotriz
  lcd.clear();
}

void loop() {
  // 1. Lectura promediada del sensor de corriente ACS712 (evita ruido analógico)
  long sumaADC = 0;
  for (int i = 0; i < 20; i++) {
    sumaADC += analogRead(pinACS712);
  }
  float lecturaPromedio = sumaADC / 20.0;
  float voltaje = (lecturaPromedio * 5.0) / 1023.0;
  float corriente = abs((voltaje - VOLTAJE_CERO) / SENSIBILIDAD);
  if (corriente < 0.15) corriente = 0.0; // Zona muerta de reposo

  // 2. Lectura de aceleración triaxial del ADXL345 (convertida de m/s^2 a fuerzas G)
  sensors_event_t event;
  accel.getEvent(&event);

  float gx = event.acceleration.x / 9.81;
  float gy = event.acceleration.y / 9.81;
  float gz = event.acceleration.z / 9.81;

  // Magnitud resultante total en fuerzas G (en reposo horizontal = ~1.00 G)
  float gTotal = sqrt(gx * gx + gy * gy + gz * gz);

  // 3. Lógica de protección automotriz:
  // Alerta por sobrecorriente (> 15.0 A) o impacto/maniobra brusca (> 2.2 G)
  bool sobreCorriente = (corriente > 15.0);
  bool impactoDetectado = (gTotal > 2.20);
  bool alertaActiva = (sobreCorriente || impactoDetectado);

  digitalWrite(pinAlerta, alertaActiva ? HIGH : LOW);

  // 4. Actualización en LCD 16x2 y Virtual Terminal cada 400 ms
  if (millis() - ultimoRefresco >= 400) {
    ultimoRefresco = millis();

    char linea1[17];
    char strI[6], strG[6];
    dtostrf(corriente, 4, 1, strI);
    dtostrf(gTotal, 4, 2, strG);
    snprintf(linea1, sizeof(linea1), "I:%sA G:%sg ", strI, strG);
    lcd.setCursor(0, 0);
    lcd.print(linea1);

    lcd.setCursor(0, 1);
    if (sobreCorriente && impactoDetectado) {
      lcd.print("FALLA I + CHOQUE");
    } else if (sobreCorriente) {
      lcd.print("ALERTA SOBRECORR");
    } else if (impactoDetectado) {
      lcd.print("IMPACTO DETECT. ");
    } else {
      lcd.print("SISTEMA NORMAL  ");
    }

    // Telemetría serial detallada
    Serial.print("Corriente: "); Serial.print(corriente, 2);
    Serial.print(" A | Ax: "); Serial.print(gx, 2);
    Serial.print("g Ay: "); Serial.print(gy, 2);
    Serial.print("g Az: "); Serial.print(gz, 2);
    Serial.print("g | G_Total: "); Serial.print(gTotal, 2);
    Serial.print("g -> ");

    if (sobreCorriente) {
      Serial.println("[ALERTA: SOBRECORRIENTE > 15A]");
    } else if (impactoDetectado) {
      Serial.println("[ALERTA: IMPACTO / VOLCAMIENTO]");
    } else {
      Serial.println("[OPERACION NORMAL]");
    }
  }
}