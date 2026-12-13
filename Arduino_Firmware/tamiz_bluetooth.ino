#include "TimerOne.h"
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"

#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
    #include "Wire.h"
#endif

// MPU6050 Object
MPU6050 mpu;
#define OUTPUT_READABLE_YAWPITCHROLL

// MPU Variables
bool dmpReady = false;
uint8_t devStatus;
uint8_t fifoBuffer[64];
Quaternion q;
VectorFloat gravity;
float ypr[3];
//int16_t ax, ay, az, gx, gy, gz;
float pitch=0.0;

//filter variables
//float dt=0.01;
//float alpha = 0.99;


// Motor Pins
#define ENA 11
#define IN1 10
#define IN2 9
#define ENB 6 
#define IN3 8
#define IN4 7

// PID Variables
float error = 0.0, p_error = 0.0;
float integral = 0.0, p_integral = 0.0;
float derivative = 0.0, u = 50.0;
float Kp = 40 , Ki = 200 , Kd = 1.75 ;
float T = 0.01;
long int CT = 0;

//bluetooth Variables
#include <SoftwareSerial.h>
SoftwareSerial BTSerial(3,2);
String command=" " ;
int flag=0;
int rot=0;
long int ct=0;
long int ctr=0;


void setup() {
// Initialize I2C Communication
    #if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
        Wire.begin();
        Wire.setClock(400000);
    #elif I2CDEV_IMPLEMENTATION == I2CDEV_BUILTIN_FASTWIRE
        Fastwire::setup(400, true);
    #endif
    Serial.begin(115200);
    BTSerial.begin(9600);
    
// Initialize MPU6050
    devStatus = mpu.dmpInitialize();
    mpu.setXGyroOffset(152);
    mpu.setYGyroOffset(-123);
    mpu.setZGyroOffset(18);
    mpu.setXAccelOffset(-511);
    mpu.setYAccelOffset(554);
    mpu.setZAccelOffset(1516);
    
    if (devStatus == 0) {
        mpu.CalibrateAccel(6);
        mpu.CalibrateGyro(6);
        mpu.PrintActiveOffsets();
        mpu.setDMPEnabled(true);
        dmpReady = true;
    } else {
        Serial.print(F("DMP Initialization failed (code "));
        Serial.print(devStatus);
        Serial.println(F(")"));
    }
    
// Set Motor Pins as Output
    pinMode(ENA, OUTPUT);
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    pinMode(ENB, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);
}

void loop() {
    if (millis() - CT > T) {

// Read MPU6050 Data
        if (!dmpReady) return;
        if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) {
            mpu.dmpGetQuaternion(&q, fifoBuffer);
            mpu.dmpGetGravity(&gravity, &q);
            mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
            //mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
            pitch = ypr[1] * 180 / M_PI;
        if (BTSerial.available()){
            char c=BTSerial.read();
            if (c!='\n'){
                command+=c;  
            }
        }    
        else{
             //Serial.println(command);
            if (command=="su") {
                flag=1;
                //Serial.println("command was su");
                ct=millis();
            }
            if (command=="sd") {
                flag=2 ;
                //Serial.println("command was sd");
                ct=millis();
                  }
            if (command=="cw") {
                rot=1 ;
                //Serial.println("command was cw");
                ctr=millis();
            }   
            if (command=="ccw") {
                rot=2 ;
                //Serial.println("command was ccw");
                ctr=millis();
            }    
            command="";
        } 
           
        if (flag==0 or millis()-ct>=2000){
            //Serial.println("flag is 0");
            flag=0;
            error=pitch ;
            
        }
        if(flag==1){
            error=pitch+0.6;
            //Serial.println("suuu");
            
        }
        if(flag==2){
            error=pitch-0.6;
            //Serial.println("sddd");
            
        }

// Motor Control Based on Error
        if (u < 0) {
            digitalWrite(IN1, HIGH);
            digitalWrite(IN2, LOW);
            digitalWrite(IN3, LOW);
            digitalWrite(IN4, HIGH);
        }
        else {
            digitalWrite(IN1, LOW);
            digitalWrite(IN2, HIGH);
            digitalWrite(IN3, HIGH);
            digitalWrite(IN4, LOW);
        }
//PID calculation            
        integral = p_integral + T * error;
        derivative = (error - p_error) / T;
        u = Kp * error + Kd * derivative + Ki * integral;
        p_integral = integral;
        p_error = error;       
        if (u > 540) {
            u = 540;
        }
        if (u < -540) {
            u = -540;
        } 
        if (rot==0 or millis()-ctr>=2000){
            //Serial.println("rot is 0");
            rot=0;
            analogWrite(ENA, 60 + u * 250 / 700);
            analogWrite(ENB, 63 + u * 250 / 700); 
            
        }
        if(rot==1){
            analogWrite(ENA, 63 + u * 250 / 700);
            analogWrite(ENB, 55 + u * 250 / 700);            
            //Serial.println("cwwww");
            
        }
        if(rot==2){
            analogWrite(ENA, 55 + u * 250 / 700);
            analogWrite(ENB, 63 + u * 250 / 700);            
            //Serial.println("ccwww");  
        }
           
        CT = millis();
        //Serial.println(error);
        }
    }
}
