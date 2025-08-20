#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>

VL53L0X sensor;

const int pwmPin = 9;
const uint16_t ICR1_TOP = 639;  // PWM top for 25kHz

uint16_t  pwmForMaxDist = 0;  // PWM where ball is farthest away (max distance)
uint16_t  pwmForMinDist = 0;  // PWM where ball is closest (min distance)
uint16_t maxDist = 0;
uint16_t minDist = 0xFFFF;


// PID parameters - tune these later
float Kp = 0.0;
float Ki = 0.0;
float Kd = 0.0;

float integral = 0;
float lastError = 0;

// Setpoint (distance in mm) from serial input
uint16_t setpoint = 0;

void setupPWM() {
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;

  ICR1 = ICR1_TOP;

  TCCR1A = (1 << COM1A1) | (1 << WGM11);
  TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS10);
}

uint16_t readDistance() {
  int dist = sensor.readRangeContinuousMillimeters();
  if (sensor.timeoutOccurred()) {
    Serial.println("Sensor timeout!");
    return 0;
  }
  return (uint16_t)dist;
}

void calibrateMinMaxPWM() {
  // could do the up or down once only i guess
  Serial.println("Starting calibration");

  minDist = 0xFFFF;
  maxDist = 0;
  pwmForMinDist = 0;
  pwmForMaxDist = 0;
  const int samples = 5;

  // Sweep UP to find max distance (ball away)
  Serial.println("UP");
  for (int pwmValue = 0; pwmValue <= 150; pwmValue += 1) {
    OCR1A = pwmValue;
    delay(250);

    uint32_t distSum = 0;
    for (int i = 0; i < samples; i++) {
      distSum += readDistance();
      delay(10);
    }
    uint16_t dist = distSum / samples;
    if (dist == 0) continue;

    if (dist > maxDist) {
      maxDist = dist;
      pwmForMaxDist = pwmValue;
    }
  }

  // Sweep DOWN to find min distance (ball close)
    Serial.println("DOWN");
  for (int pwmValue = 150; pwmValue >= 0; pwmValue -= 1) {
    OCR1A = pwmValue;
    delay(250);

    uint32_t distSum = 0;
    for (int i = 0; i < samples; i++) {
      distSum += readDistance();
      delay(10);
    }
    uint16_t dist = distSum / samples;
    if (dist == 0) continue;

    if (dist < minDist) {
      minDist = dist;
      pwmForMinDist = pwmValue;
    }
  }

  Serial.println("Calibration complete:");
  Serial.print("Max Distance: "); Serial.print(maxDist); Serial.print(" mm at PWM "); Serial.println(pwmForMaxDist);
  Serial.print("Min Distance: "); Serial.print(minDist); Serial.print(" mm at PWM "); Serial.println(pwmForMinDist);
}

int mapDistanceToPWM(uint16_t targetDist) {
  if (targetDist <= minDist) return pwmForMinDist;
  if (targetDist >= maxDist) return pwmForMaxDist;
  return map(targetDist, minDist, maxDist, pwmForMinDist, pwmForMaxDist);
}


int controlPWM(uint16_t setpoint, uint16_t current) {
  float error = (float)setpoint - (float)current;

  integral += error;
  integral = constrain(integral, -1000, 1000);  
  float derivative = error - lastError;

  float output = Kp * error + Ki * integral + Kd * derivative;

  lastError = error;

  // Calculate PWM output and constrain it within calibrated min and max
  int pwmOut = (int)pwmForMinDist + (int)output;
  pwmOut = constrain(pwmOut, (int)pwmForMinDist, (int)pwmForMaxDist);
  return (uint16_t)pwmOut;

}

uint16_t percentToDistance(uint8_t percent) {
  if (percent > 100) percent = 100;
  // Map percentage to distance range but reversed because 0% = maxDist (far), 100% = minDist (close)
  return map(percent, 0, 100, maxDist, minDist);
}

// user input 
void readSerialSetpoint() {
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    int percent = input.toInt();

    if (percent < 0 || percent > 100) {
      Serial.println("Setpoint percentage must be 0-100");
      return;
    }

    setpoint = percentToDistance((uint8_t)percent);
    Serial.print("Setpoint updated to distance (mm): ");
    Serial.println(setpoint);
  }
}

// low pass filter 
float alpha = 0.4;            // Filterfactor: 0.1 = traag, 0.4 = sneller reagerend
float filteredDistance = 0;   // Startwaarde voor het filter

uint16_t lowPassFilter(uint16_t newDistance) {
  // Eerste keer: init filter met nieuwe waarde
  static bool firstCall = true;
  if (firstCall) {
      filteredDistance = newDistance;
      firstCall = false;
  }

  // EWMA: combineer oude waarde met nieuwe meting
  filteredDistance = alpha * newDistance + (1 - alpha) * filteredDistance;

  // Geef de gefilterde waarde terug
  return (uint16_t)filteredDistance;
}


// median filter
const int medianSampleSize = 5; // aantal waarden voor de median filter
uint16_t medianValues[medianSampleSize] = {0};
int medianIndex = 0;

uint16_t medianFilter(uint16_t newValue) {
  // Voeg nieuwe waarde toe in de array
  medianValues[medianIndex] = newValue;
  medianIndex = (medianIndex + 1) % medianSampleSize;

  // Kopieer array voor sortering
  uint16_t sorted[medianSampleSize];
  for (int i = 0; i < medianSampleSize; i++) {
    sorted[i] = medianValues[i];
  }

  // Eenvoudige sortering (bubble sort)
  for (int i = 0; i < medianSampleSize - 1; i++) {
    for (int j = i + 1; j < medianSampleSize; j++) {
      if (sorted[j] < sorted[i]) {
        uint16_t tmp = sorted[i];
        sorted[i] = sorted[j];
        sorted[j] = tmp;
      }
    }
  }

  // Retourneer de middelste waarde
  return sorted[medianSampleSize / 2];
}


unsigned long startTime = 0;

void setup() {
  // werkt preciezer, maar tijdens invoeren van schiet die omhoog.(houdt dus niet de laatste waarde vast)
  Kp = 10;
  Ki = 0.15;
  Kd = 250;

  Serial.begin(9600);
  Wire.begin();

  sensor.init();
  sensor.setTimeout(500);
  sensor.startContinuous();

  pinMode(pwmPin, OUTPUT);
  setupPWM();

  // Test sensor eens 2 keer
  bool sensorOk = false;
  for (int i = 0; i < 2; i++) {
    uint16_t dist = readDistance();
    if (dist > 0) {
      sensorOk = true;
      break;
    }
    delay(100);
  }

  if (!sensorOk) {
    Serial.println("ERROR: Sensor not responding! Calibration aborted.");
    while (true) {
      // Stoppen met verdergaan
      delay(1000);
    }
  }

  Serial.println("Starting calibration to find PWM for max and min distances");
  calibrateMinMaxPWM();

  setpoint = (minDist + maxDist) / 10;  // start in the middle
  Serial.print("Initial setpoint: ");
  Serial.println(setpoint);

  startTime = millis(); 
}

int currentStep = -1;  // onthoud welke stap al is uitgevoerd

void autosetpoint() {
  unsigned long now = millis();
  unsigned long elapsed = now - startTime;

  int step = -1;

  if (elapsed < 10000) {
    step = 10;
  } else if (elapsed < 20000) {
    step = 20;
  } else if (elapsed < 30000) {
    step = 30;
  } else if (elapsed < 40000) {
    step = 40;
  } else if (elapsed < 50000) {
    step = 50;
  } else if (elapsed < 60000) {
    step = 60;
  } else if (elapsed < 70000) {
    step = 70;
  } else if (elapsed < 80000) {
    step = 80;
  } else if (elapsed < 90000) {
    step = 90;
  } else if (elapsed < 100000) {
    step = 100;
  }

  // alleen uitvoeren als we in een nieuw blok zitten
  if (step != -1 && step != currentStep) {
    currentStep = step;
    setpoint = percentToDistance(step);

    Serial.print("Setpoint: ");
    Serial.print(step);
    Serial.println("%");
  }

  // einde
  if (elapsed > 110000 && currentStep != 999) {
    Serial.println("--------------DONE----------------");
    currentStep = 999; // markeer klaar
  }
}


void debugPrint(uint16_t Dist, int pwmOut, uint8_t positionPercent, uint16_t setpoint) {
  static unsigned long lastPrint = 0;
  unsigned long now = millis();

  if (now - lastPrint >= 250) {   // print elke 250 ms
    lastPrint = now;

    Serial.print(" mm | Dist: ");
    Serial.print(Dist);
    Serial.print(" mm | PWM: ");
    Serial.print(pwmOut);
    Serial.print(" | Pos: ");
    Serial.print(positionPercent);
    Serial.println("%");
  }
}


void loop() {
  readSerialSetpoint();

  uint16_t rawDist = readDistance();

  if (rawDist == 0) {
    Serial.println("Sensor timeout or error");
    delay(100);
    return;
  }

  // autosetpoint();

  uint16_t medianDist = medianFilter(rawDist);  // median filter toepassen 
  float smoothDist = lowPassFilter(medianDist); // low pass filter toepassen

  int pwmOut = controlPWM(setpoint, rawDist);
  OCR1A = pwmOut;

  uint8_t positionPercent = map(rawDist, maxDist, minDist, 0, 100);

  // Serial.print("Dist: ");
  // Serial.print(smoothDist);
  // Serial.print(" mm, PWM: ");
  // Serial.println(pwmOut);
  // Serial.print(", Position: ");
  // Serial.print(positionPercent);
  // Serial.println("%");

  debugPrint(smoothDist, pwmOut, positionPercent, setpoint);
}


