#include <Wire.h>
#include <SparkFun_MMA8452Q.h>
#include <Servo.h>
#include <PID_v1.h>

MMA8452Q accel;

Servo ServoX;
Servo ServoY;

double xSetpoint = 0, xInput, xOutput;
double ySetpoint = 0, yInput, yOutput;

double xKp = 0, xKi = 0, xKd = 0;
PID xPID(&xInput, &xOutput, &xSetpoint, xKp, xKi, xKd, DIRECT);

double yKp = 0, yKi = 0, yKd = 0;
PID yPID(&yInput, &yOutput, &ySetpoint, yKp, yKi, yKd, DIRECT);

void setup() {
  Serial.begin(9600);
  ServoX.attach(5);
  ServoY.attach(6);
  Wire.begin();

  xPID.SetOutputLimits(-90,90);
  yPID.SetOutputLimits(-90,90);
  xPID.SetMode(AUTOMATIC);
  yPID.SetMode(AUTOMATIC);
  xPID.SetSampleTime(50);
  yPID.SetSampleTime(50);

  if (accel.begin() == false) {
    Serial.println("Not Connected. Please check connections and read the hookup guide.");
    while (1)
      ;
  }


  Serial.println("Sensor connected.");
}

void loop() {

  double x = accel.getX();
  double y = accel.getY();
  double z = accel.getZ();

  xInput = atan2(y, sqrt(x * x + z * z)) * 180.0 / PI;
  yInput = atan2(-x, sqrt(y * y + z * z)) * 180.0 / PI;

  xPID.Compute();
  yPID.Compute();

  analogWrite(5, xOutput);
  analogWrite(6, yOutput);
}