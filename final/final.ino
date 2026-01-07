#include <DynamixelShield.h>
#include <MPU6050_tockn.h>
#include <Wire.h>

#if defined(ARDUINO_AVR_UNO) || defined(ARDUINO_AVR_MEGA2560)
#include <SoftwareSerial.h>
SoftwareSerial soft_serial(7, 8); // DYNAMIXELShield UART RX/TX
#define DEBUG_SERIAL soft_serial
#elif defined(ARDUINO_SAM_DUE) || defined(ARDUINO_SAM_ZERO)
#define DEBUG_SERIAL SerialUSB
#else
#define DEBUG_SERIAL Serial
#endif
/*
#define P 0.0000095       //  40          75        10
#define I 0.000405    //  0.01         0.1      0.01
#define D 30.568       //  30          66       4.5             62.068

#define P 0.1       //  40          75        10
#define I 0.06    //  0.01         0.1      0.01
#define D 30.568       //  30          66       4.5             62.068*/

#define P 0.01       //  40          75        10
#define I 0.006    //  0.01         0.1      0.01
#define D 38.568       //  30          66       4.5             62.068


#define motor_A_en 22   //with gear
#define motor_B_en 24   //without gear

#define FILTER_N 20

const uint8_t DXL_ID = 1;
const float DXL_PROTOCOL_VERSION = 2.0;

DynamixelShield dxl;

//This namespace is required to use Control table item names
using namespace ControlTableItem;

//MPU6050
MPU6050 mpu6050(Wire);

long timer = 0;
float angle_x, angle_y, angle_z; //gyro_angle
float des_angle, mpu_offset_y, pre_mpu_offset_y;
float motor_spd, pre_motor_spd, error, error_sum, pre_error, prepre_error, PID_spd, pre_PID_spd;
float motor_err, motor_pre_err, motor_prepre_err, motor_PID_spd, motor_pre_PID_spd;
float mpu_err, mpu_pre_err, mpu_prepre_err, mpu_PID_spd, mpu_pre_PID_spd; 
float position_motor = 0;

void setup() {
  // put your setup code here, to run once:

  // For Uno, Nano, Mini, and Mega, use UART port of DYNAMIXEL Shield to debug.
  DEBUG_SERIAL.begin(115200);

  //enable
  pinMode(motor_A_en, OUTPUT);
  pinMode(motor_B_en, OUTPUT);

  //initialize
  digitalWrite(motor_A_en, LOW);
  digitalWrite(motor_B_en, LOW);
  
  //MPU6050 setting
  Wire.begin();
  mpu6050.begin();
  mpu6050.calcGyroOffsets(false); //是否顯示偏移量,false不顯示
  angle_x = mpu6050.getAngleX();
  angle_y = mpu6050.getAngleY();
  angle_z = mpu6050.getAngleZ();

  DEBUG_SERIAL.print("X : "); DEBUG_SERIAL.println(angle_x);
  DEBUG_SERIAL.print("Y : "); DEBUG_SERIAL.println(angle_y);
  DEBUG_SERIAL.print("Z : "); DEBUG_SERIAL.println(angle_z);


  // Set Port baudrate to 57600bps. This has to match with DYNAMIXEL baudrate.
  dxl.begin(57600);
  // Set Port Protocol Version. This has to match with DYNAMIXEL protocol version.
  dxl.setPortProtocolVersion(DXL_PROTOCOL_VERSION);
  // Get DYNAMIXEL information
  dxl.ping(DXL_ID);

  // Turn off torque when configuring items in EEPROM area
  dxl.torqueOff(DXL_ID);
  dxl.setOperatingMode(DXL_ID, OP_VELOCITY);
  dxl.torqueOn(DXL_ID);

  int counter = 0;
  while(counter < 250)
  {
    filter();
    counter++;
  }
  /*while (counter < 4000)
  {
    filter();
    DEBUG_SERIAL.print(mpu_offset_y);
    DEBUG_SERIAL.print(pre_mpu_offset_y);      
    if(abs(mpu_offset_y - pre_mpu_offset_y) < 0.5)
      com = 1;
    counter++;
  }*/
}

void loop() {
  // put your main code here, to run repeatedly:
  
  // Please refer to e-Manual(http://emanual.robotis.com) for available range of value.
  // Set Goal Velocity using RAW unit
  
  mpu6050.update();

  des_angle = mpu6050.getAngleY() - angle_y - mpu_offset_y;

  /*if(abs(des_angle) <= 2 )
  {
    error = motor  
  }*/

  mpu_control();
}

void mpu_control()
{
  error = -1 * des_angle;  
  if (error >= 200)
  {
    error = 200;
  }
  else if (error <= -200)
  {
    error = -200;
  }
  //DEBUG_SERIAL.print("error:");DEBUG_SERIAL.println(error);
  //DEBUG_SERIAL.print("pre_error:");DEBUG_SERIAL.println(pre_error);
  error_sum += error;
  //error = map(error, -180, 180, -100, 100);
  //DEBUG_SERIAL.print("error:");DEBUG_SERIAL.println(error);
  PID_spd = pre_PID_spd + P * error + I * error_sum + D * (error - pre_error);

  pre_PID_spd = PID_spd;
  motor_spd = PID_spd;

  if (motor_spd > 200)
  {
    motor_spd = 200;
  }
  else if (motor_spd < -200)
  {
    motor_spd = -200;
  }

  if ((dxl.getPresentPosition(1, UNIT_DEGREE) > (120) && motor_spd > 0) || (dxl.getPresentPosition(1, UNIT_DEGREE) < (-120) && motor_spd < 0))
  {
    motor_spd = 0;
    digitalWrite(motor_A_en, LOW);
    digitalWrite(motor_B_en, LOW);
  }
  else
  {
    digitalWrite(motor_A_en, HIGH);
    digitalWrite(motor_B_en, HIGH);  
  }

  //position_motor = map(des_angle, -10, 10, -100, 100);

  dxl.setGoalVelocity(DXL_ID, motor_spd);
  //dx1.setGoalPosition(DXL_ID, position_motor);

  //DEBUG_SERIAL.print("error:");DEBUG_SERIAL.println(error);
  //DEBUG_SERIAL.print("pre_error:");DEBUG_SERIAL.println(pre_error);
  pre_error = error;
  prepre_error = pre_error;
  pre_motor_spd = motor_spd;
  //delay(1);

  initialize_motor_err();

  // Show MPU6050 parameters
  //DEBUG_SERIAL.print("motor_pos:");DEBUG_SERIAL.println(dxl.getPresentPosition(1, UNIT_DEGREE));
  //DEBUG_SERIAL.print("motor_vel:");DEBUG_SERIAL.println(dxl.getPresentVelocity(1, UNIT_RPM));
    //DEBUG_SERIAL.println(mpu_offset_y);
  DEBUG_SERIAL.print("mpu_pos:");DEBUG_SERIAL.println(mpu6050.getAngleY() - angle_y - mpu_offset_y);
  //DEBUG_SERIAL.print("error:");DEBUG_SERIAL.println(error);
  //DEBUG_SERIAL.print("pre_error:");DEBUG_SERIAL.println(pre_error);
  //DEBUG_SERIAL.println(motor_spd);
  //DEBUG_SERIAL.println(error);  
}

float filter_buf[FILTER_N + 1];
void filter() {
  int i;
  float filter_sum = 0;
  float pre_filter_sum = 0;
  
  mpu6050.update();
  filter_buf[FILTER_N] = mpu6050.getAngleY() - angle_y;
  
  for(i = 0; i < (FILTER_N); i++) {
    //DEBUG_SERIAL.println(filter_buf[i]);
    //DEBUG_SERIAL.println(filter_sum);
    filter_sum += filter_buf[i];    
    filter_buf[i] = filter_buf[i + 1]; // 所有數據左移，低位仍掉
  }
  //DEBUG_SERIAL.println(filter_sum);
  //DEBUG_SERIAL.println(pre_filter_sum);
  mpu_offset_y = (float)(filter_sum / FILTER_N);

}

void initialize_mpu_err()
{
    mpu_err = 0; 
    mpu_pre_err = 0; 
    mpu_prepre_err = 0; 
    mpu_PID_spd = 0; 
    mpu_pre_PID_spd = 0;
}

void initialize_motor_err()
{
    motor_err = 0; 
    motor_pre_err = 0; 
    motor_prepre_err = 0; 
    motor_PID_spd = 0; 
    motor_pre_PID_spd = 0;
}
