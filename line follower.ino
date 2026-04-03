#define NUM_SENSORS 5
int sensorPins[NUM_SENSORS] = {A0, A1, A2, A3, A4};

#define LEFT_MOTOR_PWM 5
#define LEFT_MOTOR_DIR 6
#define RIGHT_MOTOR_PWM 9
#define RIGHT_MOTOR_DIR 10

int sensorValues[NUM_SENSORS];
int weights[NUM_SENSORS] = {-2, -1, 0, 1, 2};

float Kp = 25.0;
float Ki = 0.0;
float Kd = 15.0;

int basespeed = 150;
int maxspeed = 255;

float error = 0, lastError = 0;
float integral = 0;

// Sensorleri okumak icin 
void readSensors() {
    for (int i = 0; i < NUM_SENSORS; i++) {
        sensorValues[i] = analogRead(sensorPins[i]);
    }
}

// cizgi konumunu hesaplamak icin
float calculateError() {
    long numerator = 0;
    long denominator = 0;

    for (int i = 0; i < NUM_SENSORS; i++) {
        int value = map(sensorValues[i], 0, 1023, 0, 1000);
        numerator += (long)value * weights[i];
        denominator += value;
    }

    if (denominator == 0) return lastError;
    return (float)numerator / denominator;
}

// PID hesaplamak icin
int computePID(float error) {
    integral += error;
    float derivative = error - lastError;

    float output = Kp * error + Ki * integral + Kd * derivative;
    lastError = error;

    return (int)output;
}

// motor kontrol icin
void setMotorSpeed(int leftSpeed, int rightSpeed) {
    leftSpeed = constrain(leftSpeed, -maxSpeed, maxSpeed);
    rightSpeed = constrain(rightSpeed, -maxSpeed, maxSpeed);

    // sol motor icin
    if (leftSpeed >= 0) {
        digitalWrite(LEFT_MOTOR_DIR, HIGH);
        analogWrite(LEFT_MOTOR_PWM, leftSpeed);
    } else {
        digitalWrite(LEFT_MOTOR_DIR, LOW);
        analogWrite(LEFT_MOTOR_PWM, -leftSpeed);
    }

    // sag motor icin
    if (rightSpeed >= 0) {
        digitalWrite(RIGHT_MOTOR_DIR, HIGH);
        analogWrite(RIGHT_MOTOR_PWM, rightSpeed);
    } else {
        digitalWrite(RIGHT_MOTOR_DIR, LOW);
        analogWrite(RIGHT_MOTOR_PWM, -rightSpeed);
    }
}

void setup() {
    for (int i = 0; i < NUM_SENSORS; i++) {
        pinMode(sensorPins[i], INPUT);
    }

    pinMode(LEFT_MOTOR_PWM, OUTPUT);
    pinMode(LEFT_MOTOR_DIR, OUTPUT);
    pinMode(RIGHT_MOTOR_PWM, OUTPUT);
    pinMode(RIGHT_MOTOR_DIR, OUTPUT);
}

void loop() {
    readSensors();
    error = calculateError();
    int correction = computePID(error);

    int leftSpeed = basespeed - correction;
    int rightSpeed = basespeed + correction;

    setMotorSpeed(leftSpeed, rightSpeed);
}
