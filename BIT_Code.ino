#include <Wire.h>
#include <SPI.h>
#include <Adafruit_Sensor.h>
#include "Adafruit_BMP3XX.h"
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>
#include <math.h>
#include <Adafruit_GPS.h>
#include <SD.h>

// Set GPSECHO to 'true' to echo GPS data to the Serial Monitor
#define GPSECHO true

//BMP pin values
#define BMP_SCK 13
#define BMP_MISO 12
#define BMP_MOSI 11
#define BMP_CS 10

//pyro and status LED pins
#define statusLED 23
#define pyro 2

// magnetometer low pass
#define magGAIN .2

//acc low pass
#define accGAIN .2

//Intervals
#define intervalLED 1000 //the interval for normal blinks
#define SAMPLE_RATE 100 //sample rate 
#define intervalApogee 500 //velocity rate
#define WINDOW_SIZE 5 //rolling window accel

//Buzzer pin
#define buzzerPIN 33 
#define intervalBeep 2000 //beep interval
#define intervalBeepDuration 100 //beep duration
#define NOCONTintervalBeepDuration 500 //No cont. beep duration

#define LAUNCH_GATE 10 //launch accel gate

//---------------------------------------------------------------------------------------------------

Adafruit_BMP3XX bmp; //bmp

const float SLP = 1013.25;//BMP Sea lvl pressure calibration

const int apogee_gate = 0; //speed for apogee

float raw_alt; //BMP raw data

float old_alt = 0; //alt previous, used in low pass

unsigned long countApogee = 0; //used in timing of velocity sampling

float alt = 0;//BMP filtered

float prev_alt = 0;//previous, used for velocity calc

const float alpha = .3;//BMP low pass filter gain

bool apogee = false;//apogee

int launch = 0;//launch detect

float velocity;//velocity

float accelHistory[WINDOW_SIZE];

int indexx = 0;

//-------------------------------------------------------------------------
// Connect to the GPS on the hardware serial port Serial1
Adafruit_GPS GPS(&Serial1);

//------------------------------------------------------------------------
//IMU
Adafruit_BNO055 myIMU = Adafruit_BNO055();

// pitch and roll from raw gyro
float pitchG;
float rollG;
float yawG;

//final pitch and roll in radians (needed for tilt compensated magnetometer readings)
float pitchGRad;
float rollGRad;

//variables for magnetometer based roll
float xm;
float ym;
float rollM;

// low pass filter of magnet based roll
float rollMold = 0;
float rollMnew;

//needed for rotational velocity from gyro to displacement
float dt;
unsigned long millisOld;

//acceleration and low pass
float accel;
float accelNew;
float accelOld = 0;

//-----------------------------------------------------------------------
//SD card file
File logFile;

//Status vars --------------------------------------------------------------------------------------
int status = 0;
//led vars
bool LEDswitch = true;
int fireStage = 0;
int countdown = 6;
unsigned long previousLED = 0;

//buzzer vars 
bool BeepOn = false;
unsigned long previousBeep = 0;
unsigned long previousBeepDuration = 0;
//-------------------------------------------------------------------------------------------------------
unsigned long currentMillis;

unsigned long previous_sample = 0;

//startup condition
bool startup = true;

//voltage 
float voltage;

//data string
String dataStream = "";

void setup() {
  
  // put your setup code here, to run once:
  pinMode(statusLED, OUTPUT);
  pinMode(pyro, OUTPUT);

  while (!Serial);
  Serial.begin(115200);
  myIMU.begin();
  analogReadResolution(12);  // Set ADC resolution to 12 bits (0–4095)
  
  delay(1000);
  Serial.println("----------------------------------------------");
  Serial.println("INIT STATUS:");
  delay(1000);

  Serial.print("BMP 388: ");
  bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_8X);
  bmp.setPressureOversampling(BMP3_OVERSAMPLING_4X);
  bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
  bmp.setOutputDataRate(BMP3_ODR_50_HZ);
  delay(1000);
  if(!bmp.begin_SPI(BMP_CS)) {
    Serial.println("FAILED");
    startup = false;
  }
  else {
    Serial.println("PASSED");
  }
  delay(1000);

  Serial.print("BNO 055: ");
  myIMU.setExtCrystalUse(true);
  delay(1000);
  if(!myIMU.begin()) {
    Serial.print("FAILED");
    startup = false;
  }
  else Serial.println("PASSED");
  delay(1000);

  Serial.print("SD Log: ");
  delay(1000);
  if (!SD.begin(BUILTIN_SDCARD)) {
    Serial.println("FAILED");
    startup = false;
  }
  else Serial.println("PASSED");
  delay(1000);

  Serial.print("Ultimate GPS: ");
  Serial1.begin(9600);  // Start GPS hardware serial
  delay(1000);
  GPS.begin(9600);
  GPS.sendCommand(PMTK_SET_NMEA_OUTPUT_RMCGGA);
  GPS.sendCommand(PMTK_SET_NMEA_UPDATE_1HZ); // 1 Hz update rate
  delay(1000);
  Serial.println("PASSED");
  Serial1.flush();

  if (!startup) while (1);
  
  delay(2000);
  Serial.println("----------------------------------------------");
  millisOld = millis();
}

void loop() {
  // put your main code here, to run repeatedly:
  GPS.read();

  // Check if a complete new sentence has been received
  if (GPS.newNMEAreceived()) {
    if (!GPS.parse(GPS.lastNMEA())) return;  // Skip if invalid
  }
  statusCODE();

  dataCODE();
  
  detectionCODE();
  
}

//-------------------------END OF LOOP -------------------------------------------

void statusCODE(){
  currentMillis = millis();
  //LED Code
  if (currentMillis - previousLED > intervalLED) {
      if (LEDswitch){
        digitalWrite(statusLED, HIGH);
        LEDswitch = false;
      }
      else {
        digitalWrite(statusLED, LOW);
        LEDswitch = true;
      }
      previousLED = currentMillis;
      BeepOn = true;
    } 

  if (status == 0){ //status is nominal
    if (currentMillis - previousBeep > intervalBeep && !BeepOn){
    previousBeep = currentMillis;
    tone(buzzerPIN, 1300);
    BeepOn = true;
    previousBeepDuration = currentMillis;
  }
  if (BeepOn && currentMillis - previousBeepDuration > intervalBeepDuration){
    noTone(buzzerPIN);     // Stop the tone
    BeepOn = false;
  }
  }

  if (status == 1){ //no continuity 
    if (currentMillis - previousBeep > intervalBeep && !BeepOn){
    previousBeep = currentMillis;
    tone(buzzerPIN, 1100);
    BeepOn = true;
    previousBeepDuration = currentMillis;
  }
  if (BeepOn && currentMillis - previousBeepDuration > NOCONTintervalBeepDuration){
    noTone(buzzerPIN);     // Stop the tone
    BeepOn = false;
  }
  }
}


void dataCODE(){
  currentMillis = millis();
  //Sensor Data
  if (currentMillis - previous_sample > SAMPLE_RATE) {
    previous_sample = currentMillis;

    //BMP Data
    if (bmp.performReading()) {
      raw_alt = bmp.readAltitude(SLP);
      dataStream += String(raw_alt) + ",";
      alt = raw_alt*alpha + old_alt*(1-alpha);
      old_alt = alt;
      dataStream += String(alt) + ",";
    }

    //IMU Data
    uint8_t system, gyro, accel, mg = 0;
    myIMU.getCalibration(&system, &gyro, &accel, &mg);
    imu::Vector<3> acc =myIMU.getVector(Adafruit_BNO055::VECTOR_ACCELEROMETER);
    imu::Vector<3> gyr =myIMU.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
    imu::Vector<3> mag =myIMU.getVector(Adafruit_BNO055::VECTOR_MAGNETOMETER);

    //Acceleration Filters 
    accel = acc.x();
    accelNew = (1-accGAIN)*accelOld + accGAIN*accel;
    accelOld = accelNew;

    //gyro raw displacement calculation
    dt=(millis()-millisOld)/1000.;
    millisOld = millis();
    pitchG = pitchG+gyr.y()*dt;
    rollG = rollG-gyr.x()*dt;
    yawG = yawG-gyr.z()*dt;

    //roll from magnet with tilt compensation from pitch and roll 
    rollGRad=rollG/360*2*3.141592654;
    pitchGRad=pitchG/360*2*3.141592654;
    xm=mag.z()*cos(pitchGRad)-mag.y()*sin(rollGRad)*sin(pitchGRad)+mag.x()*cos(rollGRad)*sin(pitchGRad);
    ym=mag.y()*cos(rollGRad)+mag.x()*sin(rollGRad);
    rollM = atan2(ym,xm)/2/3.141592654*360;

    //low pass filter for roll
    rollMnew=(1-magGAIN)*rollMold + magGAIN*rollM;
    rollMold=rollMnew;

    dataStream += String(accel) + "," + String(gyro) + "," + String(mg) + "," + String(system) + "," + String(pitchG) + "," + String(rollG) + "," + String(yawG) + "," + String(rollMnew) + "," + String(accel) + "," + String(accelNew) + ",";

    //GPS Data
    if (GPS.fix) {
      dataStream += String(GPS.latitude) + "," + String(GPS.longitude) + "," + String(GPS.altitude) + "," + String(GPS.satellites) + ","; 
    }
    else {
      dataStream += "0,0,0,0,";
    }

    //Continutiy data
    voltage = analogRead(A0) *(3.3 / 4095.0)*5.545;
    if (voltage < 9.5){
      if(apogee) status = 2;
      else status = 1;
    } 
    else status = 0;
    dataStream += String(voltage) + ",";  // Convert to actual voltage

    //Status Data
    dataStream += String(apogee) + ",";

    dataStream += String(launch);

    //SD Card Logging
    logFile = SD.open("data.csv", FILE_WRITE);
    if (logFile) {
      logFile.println(dataStream);
      logFile.close();  // Always close after writing
      //Serial.println("Wrote to file.");
    } else Serial.println("Failed to open file.");
    Serial.println(dataStream);
    dataStream = "";
  }
}

void detectionCODE(){
  currentMillis = millis();
  if (currentMillis - countApogee > intervalApogee) {
    countApogee = currentMillis;
    velocity = (alt - prev_alt)/intervalApogee;
    if(velocity < apogee_gate && !apogee && launch){
      apogee = true;
      digitalWrite(pyro, HIGH);
    }
  } 
    // rolling window for launch detect

  accelHistory[indexx] = accelNew;
  indexx = (indexx + 1) % WINDOW_SIZE;


  if (launch == 0) {
    bool launch = 1;
    for (int i = 0; i < WINDOW_SIZE; i++) {
      if (accelHistory[i] < LAUNCH_GATE * 9.81) {
        launch = 0;
        break;
      }
    }
  } 

}
