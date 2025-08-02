/*
 * PID Temperatursteuerung - Finale Version
 * XIAO SAMD21 + MAX31855 + SBC-OLED 1.3" + Rotary Encoder
 * Optimiert für 180-230°C, adaptive Schritte, Encoder-Stabilisierung
 */

#include <SPI.h>
#include <Wire.h>
#include <Adafruit_MAX31855.h>
#include <Adafruit_SH110X.h>
#include <Adafruit_GFX.h>
#include <PID_v1.h>
#include <Encoder.h>

// Display Setup - SBC-OLED 1.3" (SH1106 Controller)
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
Adafruit_SH1106G display = Adafruit_SH1106G(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// MAX31855 Setup - Funktioniert mit Ihren Pins!
#define MAXDO   9   // D9 → DO Pin des MAX31855
#define MAXCS   1   // D1 → CS Pin des MAX31855
#define MAXCLK  8   // D8 → CLK Pin des MAX31855
Adafruit_MAX31855 thermocouple(MAXCLK, MAXCS, MAXDO);

// Rotary Encoder - XIAO SAMD21 Pins mit dynamischer Steuerung
#define ENCODER_CLK 0   // A0/D0
#define ENCODER_DT  2   // A2/D2
#define ENCODER_SW  3   // A3/D3
Encoder encoder(ENCODER_CLK, ENCODER_DT);
long encoderPos = 0;
unsigned long lastEncoderChange = 0;  // Für Geschwindigkeitsmessung
unsigned long encoderSpeedHistory[5] = {1000, 1000, 1000, 1000, 1000}; // Letzte 5 Zeiten
int speedHistoryIndex = 0;

// Button handling
bool buttonPressed = false;
unsigned long buttonPressTime = 0;
unsigned long lastButtonCheck = 0;

// SSR Pins - Nur 3 für Heizelemente (Lüfter läuft extern)
#define SSR_HEATER1 6   // A6/D6
#define SSR_HEATER2 7   // A7/D7
#define SSR_HEATER3 10  // A10/D10

// PID Variables - Optimiert für 180-230°C
double input, output, setpoint;
double Kp = 2.5, Ki = 0.8, Kd = 1.2;
PID myPID(&input, &output, &setpoint, Kp, Ki, Kd, DIRECT);

// Process Variables
enum ProcessState {
  SETUP_TEMP,
  SETUP_TIME,
  RUNNING,
  CONFIRM_ABORT,
  FINISHED
};

ProcessState currentState = SETUP_TEMP;
double targetTemp = 200.0;  // Optimaler Start für 180-230°C Bereich
unsigned long processDuration = 3600; // 60 Minuten
unsigned long processStartTime = 0;
bool processRunning = false;

// Temperature History for Graph
#define TEMP_HISTORY_SIZE 64
double tempHistory[TEMP_HISTORY_SIZE];
int historyIndex = 0;
unsigned long lastTempRecord = 0;

// Display & Sensor Update
unsigned long lastDisplayUpdate = 0;
unsigned long lastTempRead = 0;

// Time Estimation
double lastTemp = 0;
unsigned long lastTempTime = 0;
double tempRate = 0;
unsigned long estimatedTimeToTarget = 0;

void setup() {
  Serial.begin(9600);
  delay(1000);  // XIAO braucht Zeit beim Start
  
  Serial.println("=== PID Temperature Controller ===");
  Serial.println("XIAO SAMD21 + MAX31855 + SBC-OLED 1.3\"");
  Serial.println("Optimiert für 180-230°C Bereich");
  Serial.println();
  
  // Initialize Display - Test beide I2C Adressen
  if(!display.begin(0x3C, true)) {
    if(!display.begin(0x3D, true)) {
      Serial.println(F("SBC-OLED 1.3 nicht gefunden!"));
      for(;;);
    }
  }
  
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SH110X_WHITE);
  
  // Startup Screen
  display.setCursor(0,0);
  display.println("PID Controller");
  display.println("XIAO SAMD21");
  display.println("");
  display.println("Initialisiere...");
  display.display();
  
  // Initialize SSR Pins (nur 3 für Heizelemente)
  pinMode(SSR_HEATER1, OUTPUT);
  pinMode(SSR_HEATER2, OUTPUT);
  pinMode(SSR_HEATER3, OUTPUT);
  
  // Alle Heizungen aus beim Start
  digitalWrite(SSR_HEATER1, LOW);
  digitalWrite(SSR_HEATER2, LOW);
  digitalWrite(SSR_HEATER3, LOW);
  
  // Initialize Encoder
  pinMode(ENCODER_SW, INPUT_PULLUP);
  encoder.write(0);
  encoderPos = 0;
  
  // Initialize PID
  myPID.SetMode(AUTOMATIC);
  myPID.SetOutputLimits(0, 255);
  
  // Initialize temperature history
  for(int i = 0; i < TEMP_HISTORY_SIZE; i++) {
    tempHistory[i] = 25.0;  // Raumtemperatur
  }
  
  // Test MAX31855
  double testTemp = thermocouple.readCelsius();
  if(!isnan(testTemp) && testTemp > -40 && testTemp < 85) {
    Serial.print("MAX31855 OK: ");
    Serial.print(testTemp, 1);
    Serial.println("°C");
  } else {
    Serial.println("WARNUNG: MAX31855 Problem - prüfen Sie Verkabelung!");
  }
  
  Serial.println("System bereit!");
  Serial.println();
}

void loop() {
  readTemperature();
  handleEncoder();
  handleButton();
  
  switch(currentState) {
    case SETUP_TEMP:
      // Nur Display-Update nötig
      break;
    case SETUP_TIME:
      // Nur Display-Update nötig
      break;
    case RUNNING:
      handleRunning();
      break;
    case CONFIRM_ABORT:
      // Nur Display-Update nötig
      break;
    case FINISHED:
      handleFinished();
      break;
  }
  
  updateDisplay();
  delay(50);
}

void readTemperature() {
  if(millis() - lastTempRead > 250) { // Alle 250ms lesen
    double c = thermocouple.readCelsius();
    uint8_t error = thermocouple.readError();
    
    if(!isnan(c) && error == 0 && c > -50 && c < 300) {
      input = c;
      
      // Temperaturrate berechnen für Zeitschätzung
      if(processRunning && lastTempTime > 0) {
        unsigned long timeDiff = millis() - lastTempTime;
        if(timeDiff > 5000) { // Alle 5 Sekunden updaten
          tempRate = (input - lastTemp) / (timeDiff / 1000.0);
          
          if(tempRate > 0.1 && input < targetTemp) {
            estimatedTimeToTarget = (targetTemp - input) / tempRate;
            if(estimatedTimeToTarget > 7200) estimatedTimeToTarget = 0; // Max 2h
          }
          
          lastTemp = input;
          lastTempTime = millis();
        }
      } else if(processRunning && lastTempTime == 0) {
        lastTemp = input;
        lastTempTime = millis();
      }
      
      // Temperatur-Historie für Graph
      if(millis() - lastTempRecord > 2000) { // Alle 2 Sekunden
        tempHistory[historyIndex] = input;
        historyIndex = (historyIndex + 1) % TEMP_HISTORY_SIZE;
        lastTempRecord = millis();
      }
    } else {
      Serial.print("Sensor Fehler: ");
      Serial.print(c);
      Serial.print("°C, Error: ");
      Serial.println(error);
    }
    
    lastTempRead = millis();
  }
}

void handleEncoder() {
  long newPos = encoder.read() / 4; // Für Rastpositionen
  
  // Debouncing - ignoriere zu schnelle Änderungen
  if(millis() - lastEncoderChange < 30) {
    return;
  }
  
  if(newPos != encoderPos) {
    long diff = newPos - encoderPos;
    
    // Extreme Sprünge filtern (Störungen)
    if(abs(diff) > 10) {
      Serial.print("Encoder Störung gefiltert: ");
      Serial.println(diff);
      encoder.write(encoderPos * 4);
      return;
    }
    
    // Geschwindigkeit berechnen (Zeit seit letzter Änderung)
    unsigned long currentTime = millis();
    unsigned long timeSinceLastChange = currentTime - lastEncoderChange;
    
    // In Geschwindigkeits-Historie speichern (gleitender Durchschnitt)
    encoderSpeedHistory[speedHistoryIndex] = timeSinceLastChange;
    speedHistoryIndex = (speedHistoryIndex + 1) % 5;
    
    // Durchschnittliche Geschwindigkeit berechnen
    unsigned long avgSpeed = 0;
    for(int i = 0; i < 5; i++) {
      avgSpeed += encoderSpeedHistory[i];
    }
    avgSpeed /= 5;
    
    // Dynamische Schrittweite basierend auf Geschwindigkeit
    float stepSize = calculateDynamicStep(avgSpeed, currentState);
    
    encoderPos = newPos;
    lastEncoderChange = currentTime;
    
    // Debug-Output (optional)
    Serial.print("Encoder: Geschw=");
    Serial.print(avgSpeed);
    Serial.print("ms, Schritt=");
    Serial.println(stepSize, 1);
    
    switch(currentState) {
      case SETUP_TEMP:
        {
          double newTemp = targetTemp + (diff * stepSize);
          newTemp = constrain(newTemp, 50, 300);
          
          if(abs(newTemp - targetTemp) >= 0.1) {
            targetTemp = newTemp;
            
            // Zeige aktuelle Schrittweite im Serial Monitor
            Serial.print("Neue Temperatur: ");
            Serial.print(targetTemp, 1);
            Serial.print("°C (Schritt: ");
            Serial.print(stepSize, 1);
            Serial.println("°C)");
          }
        }
        break;
        
      case SETUP_TIME:
        {
          // Für Zeit: 1min bis 10min Schritte je nach Geschwindigkeit
          float timeStep = stepSize * 6; // 6-60 Sekunden Schritte
          if(timeStep < 60) timeStep = 60; // Minimum 1 Minute
          
          unsigned long newDuration = processDuration + (diff * (unsigned long)timeStep);
          newDuration = constrain(newDuration, 60, 14400); // 1min bis 4h
          
          if(abs((long)(newDuration - processDuration)) >= 30) {
            processDuration = newDuration;
            
            Serial.print("Neue Zeit: ");
            Serial.print(processDuration / 60);
            Serial.print(" min (Schritt: ");
            Serial.print(timeStep / 60, 1);
            Serial.println(" min)");
          }
        }
        break;
    }
  }
}

float calculateDynamicStep(unsigned long avgSpeed, ProcessState state) {
  // avgSpeed: Zeit zwischen Encoder-Schritten in Millisekunden
  // Langsam = große Zahl (z.B. 500ms zwischen Schritten)
  // Schnell = kleine Zahl (z.B. 50ms zwischen Schritten)
  
  float baseStep;
  float maxStep;
  
  if(state == SETUP_TEMP) {
    // Temperatur-Schritte: 1°C bis 10°C (praktischer Bereich)
    baseStep = 1.0;   // Minimum bei sehr langsamem Drehen
    maxStep = 10.0;   // Maximum bei sehr schnellem Drehen
    
    // Im kritischen 180-230°C Bereich etwas feiner
    if(targetTemp >= 180 && targetTemp <= 230) {
      baseStep = 0.5;   // Etwas feiner im Arbeitsbereich
      maxStep = 5.0;    // Nicht zu große Sprünge
    }
  } else {
    // Zeit-Schritte: 1min bis 10min
    baseStep = 1.0;   // 1 Minute minimum
    maxStep = 10.0;   // 10 Minuten maximum
  }
  
  // Geschwindigkeit in Schrittweite umrechnen
  // 400ms+ = langsam = kleine Schritte
  // 80ms- = schnell = große Schritte
  
  float speedFactor;
  if(avgSpeed >= 350) {
    speedFactor = 0.0;  // Sehr langsam = minimale Schritte
  } else if(avgSpeed <= 100) {
    speedFactor = 1.0;  // Sehr schnell = maximale Schritte
  } else {
    // Lineare Interpolation zwischen langsam und schnell
    speedFactor = (350.0 - avgSpeed) / (350.0 - 100.0);
  }
  
  // Schrittweite berechnen
  float step = baseStep + (maxStep - baseStep) * speedFactor;
  
  // Auf praktische Werte runden
  if(state == SETUP_TEMP) {
    if(step < 1.0) {
      step = 0.5;  // Nur 0.5°C oder ganze Grade
    } else {
      step = round(step);  // 1°C, 2°C, 3°C... 10°C
    }
  } else {
    step = round(step);  // Ganze Minuten
  }
  
  return step;
}

void handleButton() {
  bool currentButtonState = !digitalRead(ENCODER_SW);
  
  if(millis() - lastButtonCheck > 50) { // Entprellung
    if(currentButtonState && !buttonPressed) {
      buttonPressed = true;
      buttonPressTime = millis();
    } else if(!currentButtonState && buttonPressed) {
      unsigned long pressDuration = millis() - buttonPressTime;
      
      if(pressDuration > 2000) { // Langer Druck (2s)
        handleLongPress();
      } else if(pressDuration > 50) { // Kurzer Druck
        handleShortPress();
      }
      
      buttonPressed = false;
    }
    
    lastButtonCheck = millis();
  }
}

void handleShortPress() {
  switch(currentState) {
    case SETUP_TEMP:
      currentState = SETUP_TIME;
      break;
    case SETUP_TIME:
      startProcess();
      break;
    case CONFIRM_ABORT:
      abortProcess();
      break;
    case FINISHED:
      currentState = SETUP_TEMP;
      break;
  }
}

void handleLongPress() {
  if(currentState == RUNNING) {
    currentState = CONFIRM_ABORT;
  } else if(currentState == CONFIRM_ABORT) {
    currentState = RUNNING; // Abbruch abbrechen
  }
}

void startProcess() {
  currentState = RUNNING;
  processRunning = true;
  processStartTime = millis();
  setpoint = targetTemp;
  lastTempTime = 0;
  estimatedTimeToTarget = 0;
  
  // Temperatur-Historie zurücksetzen
  for(int i = 0; i < TEMP_HISTORY_SIZE; i++) {
    tempHistory[i] = input;
  }
  historyIndex = 0;
  
  Serial.println("=== PROZESS GESTARTET ===");
  Serial.print("Zieltemperatur: ");
  Serial.print(targetTemp, 1);
  Serial.println("°C");
  Serial.print("Dauer: ");
  Serial.print(processDuration / 60);
  Serial.println(" Minuten");
  Serial.println();
}

void handleRunning() {
  if(!processRunning) return;
  
  // Prozessdauer überschritten?
  unsigned long elapsed = (millis() - processStartTime) / 1000;
  if(elapsed >= processDuration) {
    finishProcess();
    return;
  }
  
  // PID ausführen
  setpoint = targetTemp;
  myPID.Compute();
  
  // Heizungen steuern
  controlHeaters();
}

void handleFinished() {
  // Heizungen aus
  digitalWrite(SSR_HEATER1, LOW);
  digitalWrite(SSR_HEATER2, LOW);
  digitalWrite(SSR_HEATER3, LOW);
}

void abortProcess() {
  processRunning = false;
  currentState = FINISHED;
  
  digitalWrite(SSR_HEATER1, LOW);
  digitalWrite(SSR_HEATER2, LOW);
  digitalWrite(SSR_HEATER3, LOW);
  
  Serial.println("PROZESS ABGEBROCHEN");
}

void finishProcess() {
  processRunning = false;
  currentState = FINISHED;
  
  digitalWrite(SSR_HEATER1, LOW);
  digitalWrite(SSR_HEATER2, LOW);
  digitalWrite(SSR_HEATER3, LOW);
  
  Serial.println("PROZESS ERFOLGREICH BEENDET");
}

void controlHeaters() {
  // Time-Proportioning für SSRs (da echte PWM nicht möglich)
  static unsigned long windowStartTime = 0;
  unsigned long windowSize = 5000; // 5 Sekunden Fenster
  
  unsigned long now = millis();
  if(now - windowStartTime > windowSize) {
    windowStartTime = now;
  }
  
  unsigned long onTime = (output / 255.0) * windowSize;
  bool heatersOn = (now - windowStartTime) < onTime;
  
  // Alle 3 Heizelemente synchron schalten
  digitalWrite(SSR_HEATER1, heatersOn);
  digitalWrite(SSR_HEATER2, heatersOn);
  digitalWrite(SSR_HEATER3, heatersOn);
}

void updateDisplay() {
  if(millis() - lastDisplayUpdate < 200) return; // Alle 200ms
  
  display.clearDisplay();
  display.setCursor(0, 0);
  display.setTextSize(1);
  
  switch(currentState) {
    case SETUP_TEMP:
      {  // Geschweifte Klammern für Variable-Scope
        display.println("TEMPERATUR EINSTELLEN");
        display.println();
        display.setTextSize(2);
        display.print(targetTemp, 1);  // Mit einer Dezimalstelle
        display.println(" C");
        display.setTextSize(1);
        display.println();
        
        // Aktuelle dynamische Schrittweite anzeigen
        unsigned long avgSpeed = 0;
        for(int i = 0; i < 5; i++) {
          avgSpeed += encoderSpeedHistory[i];
        }
        avgSpeed /= 5;
        float currentStep = calculateDynamicStep(avgSpeed, SETUP_TEMP);
        
        display.print("Schritt: ");
        if(currentStep < 1.0) {
          display.print(currentStep, 1);  // 0.5°C etc.
        } else {
          display.print((int)currentStep);  // 1°C, 5°C etc.
        }
        display.println(" C");
        
        // Geschwindigkeits-Indikator
        if(avgSpeed < 100) {
          display.println(">>> SCHNELL <<<");
        } else if(avgSpeed < 200) {
          display.println(">> Mittel <<");
        } else {
          display.println("> Langsam <");
        }
        
        display.println("Drehen: +/- | Kurz: OK");
      }
      break;
      
    case SETUP_TIME:
      {  // Geschweifte Klammern für Variable-Scope
        display.println("DAUER EINSTELLEN");
        display.println();
        display.setTextSize(2);
        display.print(processDuration / 60);
        display.println(" min");
        display.setTextSize(1);
        display.println();
        
        // Aktuelle dynamische Schrittweite für Zeit anzeigen
        unsigned long avgTimeSpeed = 0;
        for(int i = 0; i < 5; i++) {
          avgTimeSpeed += encoderSpeedHistory[i];
        }
        avgTimeSpeed /= 5;
        float currentTimeStep = calculateDynamicStep(avgTimeSpeed, SETUP_TIME);
        
        display.print("Schritt: ");
        display.print((int)currentTimeStep);
        display.println(" min");
        
        // Geschwindigkeits-Indikator für Zeit
        if(avgTimeSpeed < 100) {
          display.println(">>> SCHNELL <<<");
        } else if(avgTimeSpeed < 200) {
          display.println(">> Mittel <<");
        } else {
          display.println("> Langsam <");
        }
        
        display.println("Drehen: +/- | Kurz: START");
      }
      break;
      
    case RUNNING:
      {
        display.print("Ist:");
        display.print((int)input);
        display.print("C Soll:");
        display.print((int)targetTemp);
        display.println("C");
        
        unsigned long elapsed = (millis() - processStartTime) / 1000;
        unsigned long remaining = processDuration - elapsed;
        display.print("Zeit: ");
        display.print(remaining / 60);
        display.print(":");
        if((remaining % 60) < 10) display.print("0");
        display.println(remaining % 60);
        
        if(estimatedTimeToTarget > 0 && estimatedTimeToTarget < 7200) {
          display.print("Bis Ziel: ");
          display.print((int)(estimatedTimeToTarget / 60));
          display.println(" min");
        }
        
        display.print("Heizung: ");
        display.print((int)(output / 255.0 * 100));
        display.println("%");
        
        // Temperatur-Graph
        drawTemperatureGraph();
        
        display.println("Lang: Abbrechen");
      }
      break;
      
    case CONFIRM_ABORT:
      display.println("PROZESS ABBRECHEN?");
      display.println();
      display.setTextSize(2);
      display.println("JA");
      display.setTextSize(1);
      display.println();
      display.println("Kurz: JA (Abbrechen)");
      display.println("Lang: NEIN (Weiter)");
      break;
      
    case FINISHED:
      display.println("PROZESS BEENDET");
      display.println();
      display.print("Endtemp: ");
      display.print((int)input);
      display.println(" C");
      display.println();
      display.println("Kurz: Neustart");
      break;
  }
  
  display.display();
  lastDisplayUpdate = millis();
}

void drawTemperatureGraph() {
  // Temperatur-Graph im unteren Bereich
  int graphY = 45;
  int graphHeight = 15;
  int graphWidth = 100;
  
  // Min/Max für Skalierung finden
  double minTemp = tempHistory[0];
  double maxTemp = tempHistory[0];
  
  for(int i = 0; i < TEMP_HISTORY_SIZE; i++) {
    if(tempHistory[i] < minTemp) minTemp = tempHistory[i];
    if(tempHistory[i] > maxTemp) maxTemp = tempHistory[i];
  }
  
  // Sinnvolle Skalierung
  double tempRange = maxTemp - minTemp;
  if(tempRange < 20) tempRange = 20;
  minTemp -= tempRange * 0.1;
  maxTemp += tempRange * 0.1;
  tempRange = maxTemp - minTemp;
  
  // Temperaturkurve zeichnen
  for(int i = 1; i < TEMP_HISTORY_SIZE && i < graphWidth; i++) {
    int x1 = i - 1;
    int x2 = i;
    
    int histIdx1 = (historyIndex - TEMP_HISTORY_SIZE + i - 1 + TEMP_HISTORY_SIZE) % TEMP_HISTORY_SIZE;
    int histIdx2 = (historyIndex - TEMP_HISTORY_SIZE + i + TEMP_HISTORY_SIZE) % TEMP_HISTORY_SIZE;
    
    int y1 = graphY + graphHeight - ((tempHistory[histIdx1] - minTemp) / tempRange * graphHeight);
    int y2 = graphY + graphHeight - ((tempHistory[histIdx2] - minTemp) / tempRange * graphHeight);
    
    y1 = constrain(y1, graphY, graphY + graphHeight);
    y2 = constrain(y2, graphY, graphY + graphHeight);
    
    display.drawLine(x1, y1, x2, y2, SH110X_WHITE);
  }
  
  // Zieltemperatur-Linie (gestrichelt)
  if(targetTemp >= minTemp && targetTemp <= maxTemp) {
    int targetY = graphY + graphHeight - ((targetTemp - minTemp) / tempRange * graphHeight);
    for(int x = 0; x < graphWidth; x += 3) {
      display.drawPixel(x, targetY, SH110X_WHITE);
    }
  }
}