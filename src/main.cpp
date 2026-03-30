#include <ps5Controller.h>
#include <RotaryEncoder.h>
#include <Wire.h>
#include <Adafruit_BNO08x.h>
#include <Arduino.h>
#include <Ticker.h>
#include <PID_v1.h>
#include <AccelStepper.h>
#include <ESP32Servo.h>
/// ######################################################################################
/// Variable
/// ######################################################################################

/// #############################################
/// Define Value
#define RXD2 16 //
#define TXD2 17 //
#define RXD1 18
#define TXD1 19
#define PWML_F 2
#define PWML_B 15
#define PWMR_F 32 // 18 32
#define PWMR_B 33 // 19 33
#define ENCODER_LEFT_A 14
#define ENCODER_LEFT_B 12
#define ENCODER_RIGHT_A 26
#define ENCODER_RIGHT_B 27
#define I2C_SDA1 21
#define I2C_SCL1 22
#define BNO08X_INT 4 // 17 -> 4
#define BNO08X_RST -1
#define BNO08X_ADDR 0x4B
#define motorInterfaceType 1 
/// ##############################################

/// UART2 Variable ##########################
int down_arm_cache = 0;
int up_arm_cache = 0;
int endeffector_cache = 0;
/// ##############################################
int arm_up_cmd = 0;
int arm_down_cmd = 0;
int arm_left_cmd = 0;
int arm_right_cmd = 0;
int arm_press_cmd = 0;
int arm_unpress_cmd = 0;
/// ##############################################

hw_timer_t *timer1 = NULL;
Adafruit_BNO08x bno085 = Adafruit_BNO08x();
unsigned long lastTimeStamp = 0;
/// ###############################################
/// JoyStick Variable
int analog_ly = 0;
int analog_rx = 0;
int up_btn = 0;
int down_btn = 0;
int left_btn = 0;
int rigth_btn = 0;
int cross_btn = 0;
int circle_btn = 0;
/// ###############################################

volatile float PWM_left; // Command PWM left
volatile float PWM_right; // Command PWM right
float analog_left;
float analog_right;
float angular_velocity; // Command angular velocity
float linear_velocity; // Command linear velocity
float left_wheel_velocity; // Left wheel command velocity (m/s)
float right_wheel_velocity; // Right wheel command velocity (m/s)
float timer1_interval = 10; // Timer for accelerate ramping (ms)
volatile bool timer_tick = false; // To tick ramping function
volatile bool serial_handle = false;
const double IMU_noise = 0.03;

float cmd_vel_L = 0; // Left Velocity CMD from Pi
float cmd_vel_R = 0; // Right Velocity CMD from Pi

/// ##############################################
/// Robot State
bool rotating;

bool manual_mode = 1;
/// ##############################################

/// ##############################################
/// Robot Spec
const float wheel_distance = 0.475; //Distance between wheels in m
const float wheel_diameter = 0.2032; //Wheel diameter in m
const float WHEEL_RADIUS = wheel_diameter/2;
const float GEAR_RATIO = 51.0; // Motor to wheel gear ratio
const int motor_RPM = 6000; // Motor RPM
const float ENCODE_PPR = 600.0;
const float MOTOR2ENCODE_RATIO = 1; //70.0/40.0; // Gear ratio from moter to encoder
const float WHEEL_CIRCUMFERENCE = PI * wheel_diameter; // 2*PI*R
/// ##############################################


/// ##############################################
/// Physical Variables
float distance = 0.0; // Reality distance traveled (m)
float RPM_LEFT = 0.0; // Reality left wheel RPM
float RPM_RIGHT = 0.0; // Reality right wheel RPM
float velocity_mps_left = 0.0; // Reality left wheel velocity (m/s)
float velocity_mps_right = 0.0; // Reality right wheel velocity (m/s)
/// ##############################################

/// ##############################################
/// Differential Drive Variables
const float max_speed = 0.3; //Max linear speed in m/s
const float max_angular_speed = 45.0; //Max angular speed in deg/s
/// ##############################################


/// ##############################################
/// Encoder Variables 
static int lastPos_left = 0;
static int lastPos_right = 0;
unsigned long previousMillis = 0;
const long encoder_interval = 20; // calculate every 20 ms
long oldPos_left = 0;
long oldPos_right = 0;
const float ENCODER_MULTIPILIER = 2.0; // Use TWO03 latch mode
float velocity_mps_left_filtered = 0.0;
float velocity_mps_right_filtered = 0.0;
const float filter_alpha = 0.05; // Lower is smoother (0.05 - 0.2 is typical)
unsigned long last_encoder_time = 0;
const float COUNTS_PER_REVOLUTION = 1600; //ENCODE_PPR * MOTOR2ENCODE_RATIO * ENCODER_MULTIPILIER;
long currentPos_left = 0;
long currentPos_right = 0;
/// ###############################################


/// ###############################################
/// IMU Variables
/// Quaternion
float imu_r; 
float imu_i; 
float imu_j; 
float imu_k; 

float yaw = 0;

uint32_t last_imu_time = 0;
double angular_vel_z = 0.0; // IMU angular velocity
/// ###############################################


/// ###########################################
/// Encode Setup 
RotaryEncoder *encoder_left = nullptr;
RotaryEncoder *encoder_right = nullptr;

IRAM_ATTR void checkPositon() {
  encoder_left->tick();
  encoder_right->tick();
}
/// ############################################


/// ############################################
/// Ticker Setup
Ticker uartTimer;
Ticker controlTimer;
Ticker SerialTimer;
Ticker uart2Timer;

/// ############################################



/// ############################################
/// UART Setup
const int ARRAY_SIZE = 8;
const int ARM_ARRAY_SIZE = 3;
float incomingData[ARRAY_SIZE];
float arm_in_Data[ARM_ARRAY_SIZE];
volatile float outgoingData[13] = {0};
volatile float armData[6] = {0};
/// ############################################


/// ############################################
/// PID Variable
double PIDsetpoint; // Desire value for PID left
double PIDinput; // Reality current value for PID left
double PIDoutput; // Output value for PID left
/// PID Setup
double Kp=500, Ki=50, Kd=1;
unsigned long straightStartTime = 0;
const float FADE_DURATION = 500.0; // Half a second fade-in

PID ControlPID(&PIDinput, &PIDoutput, &PIDsetpoint, Kp, Ki, Kd, DIRECT);
/// ############################################


/// ##################################
///Wheel profile variables
double startWheelL = 0, targetWheelL = 0, currentProfiledWheelL = 0; // Output velocity from S-Curve
double startWheelR = 0, targetWheelR = 0, currentProfiledWheelR = 0; // Output velocity from S-Curve
unsigned long moveStartTime = 0;
const double RAMP_DURATION = 0.5 * 1000.0; // Duration of accelerate from initial to desire value
/// ##################################

/// ##############################################
/// Global State for Change Detection
float last_joystick_linear = 0.0;
float last_joystick_angular = 0.0;
const float JOYSTICK_THRESHOLD = 0.02; // 2% change triggers new ramp
/// ##############################################

/// ##############################################
/// Command Variable
float L_PWM_out = 0; // Left PWM out to motor
float R_PWM_out = 0; // Right PWM out to motor
/// ##############################################

/// ##############################################
/// Safety Variable
const int SAFETY_PWM = 177; // To prevent PWM from exceed
/// ##############################################

/// ###########################################################################################
/// ARM CODE
bool Home_pose = false;
float Home_status = 0;
int hall_sensor = 1;
int ir_sensor = 0;
float up_stepper_pos = 0;
float down_stepper_pos = 0;
/// ###########################################################################################

/// ##############################################
/// Initial Value
int pos = 0;
/// ##############################################


/// ######################################################################################
/// Function
/// ######################################################################################
void notify()
{
  char messageString[200];
  sprintf(messageString, "%4d,%4d,%4d,%4d,%3d,%3d,%3d,%3d,%3d,%3d,%3d,%3d,%3d,%3d,%3d,%3d,%3d,%3d,%3d,%3d,%3d,%3d,%3d,%3d",
  ps5.LStickX(),
  ps5.LStickY(),
  ps5.RStickX(),
  ps5.RStickY(),
  ps5.Left(),
  ps5.Down(),
  ps5.Right(),
  ps5.Up(),
  ps5.Square(),
  ps5.Cross(),
  ps5.Circle(),
  ps5.Triangle(),
  ps5.L1(),
  ps5.R1(),
  ps5.L2(),
  ps5.R2(),  
  ps5.Share(),
  ps5.Options(),
  ps5.PSButton(),
  ps5.Touchpad(),
  ps5.Charging(),
  ps5.Audio(),
  ps5.Mic(),
  ps5.Battery());

  //Only needed to print the message properly on serial monitor. Else we dont need it.
  if (millis() - lastTimeStamp > 50)
  {
    Serial.println(messageString);
    lastTimeStamp = millis();
  }
}

void onConnect()
{
  Serial.println("Connected!.");
}

void onDisConnect()
{
  Serial.println("Disconnected!.");    
}

int deadzone(int value) {
  /*
    Function to handle deadzone of joystick controller.
  */
  const int DEAD_ZONE_THRESHOLD = 8; 
  if (abs(value) < DEAD_ZONE_THRESHOLD) {
    return 0; // Returns 0 if centered
  } else {
    return value; // Returns the actual value
  }
}

void zero_handle(){
  if (analog_right == 0) angular_velocity = 0;
  if (analog_left == 0) linear_velocity = 0;
}

float deg2rad(float deg){
  /*
    Function to convert degree to radian.
  */
  return (deg *(PI/180));
}

float rad2deg(float rad){
  /*
    Function to convert radian to degree.
  */
  return (rad * (180/PI));
}

double velocity2RPM(double linear_vel){
  /*
    Function to convert linear velocity to RPM
  */
  return (linear_vel / (2.0 * PI * WHEEL_RADIUS)) * 60.0 * GEAR_RATIO;
}

double RPM2velocity(double RPM){
  /*
    Function to convert RPM to linear velocity
  */
  return ((2.0 * PI * WHEEL_RADIUS) * RPM) / (GEAR_RATIO * 60.0);
}

int speed2pwm(float speed){
  /*
    Function to convert desired speed (m/s) to PWM value (0-255).
  */ 
  float wheel_circumference = PI * wheel_diameter; 
  float RPS = speed / wheel_circumference;
  float RPM = RPS * 60;
  float motor_speed = RPM * GEAR_RATIO;
  float duty_cycle = motor_speed / motor_RPM;
  float PWM = duty_cycle * 255.0;
  if (PWM > 255){
    PWM = 255;
  }
  return PWM;
}

void pwm_command(int pwml1, int pwml2, int pwmr1, int pwmr2){
  /*
    Function to send PWM values to motor driver.
  */
  analogWrite(PWML_F,pwml1); // left wheel backward
  analogWrite(PWML_B,pwml2); //left wheel forward
  analogWrite(PWMR_F,pwmr1); // right wheel forward
  analogWrite(PWMR_B,pwmr2); // right wheel backward
}

void diffdrive_equation(float v, float w, float L, float &vl, float &vr){
  /*
    Differential drive kinematic equations to calculate left and right wheel velocities.
    v: linear velocity (m/s)
    w: angular velocity (rad/s)
    L: distance between wheels (m)
    vl: left wheel velocity (m/s)
    vr: right wheel velocity (m/s)
  */
  vr = v + ((w * L) / 2);
  vl = v - ((w * L) / 2);
}

void IRAM_ATTR onTimer(){
  /*
    Timer interrupt to tick function.
  */
  timer_tick = true;
}

void SerialTick() {
  serial_handle = true;
}

void Arm_control_manual() {
  /*
    Function to manual control arm.
  */
  if (ps5.Right() == 1) {
    arm_right_cmd = 1;
  } else {
    arm_right_cmd = 0;
  }

  if (ps5.Left() == 1) {
    arm_left_cmd = 1;
  }else {
    arm_left_cmd = 0;
  }

  if (ps5.Up() == 1) {
    arm_up_cmd = 1;
  }else {
    arm_up_cmd = 0;
  }

  if (ps5.Down() == 1) {
    arm_down_cmd = 1;
  }else {
    arm_down_cmd = 0;
  }

  if (ps5.Cross() == 1){
    arm_press_cmd = 1;
  } else{
    arm_press_cmd = 0;
  }

  if (ps5.Circle() == 1) {
    arm_unpress_cmd = 1;
  } else {
    arm_unpress_cmd = 0;
  }
}

void control(int PWM_l, int PWM_r){
  /*
    Function to control motor PWM based on desired left and right PWM values.
  */
  if ((PWM_l > 0) && (PWM_r > 0) && (PWM_l == PWM_r)){ /// Moving Foward
    pwm_command(0,abs(PWM_l),abs(PWM_r),0);
    
  }else if((PWM_l < 0) && (PWM_r < 0) && (PWM_l == PWM_r)){ /// Moving Backward
    pwm_command(abs(PWM_l),0,0,abs(PWM_r));
    
  }else if((PWM_l < 0) && (PWM_r > 0) && (abs(PWM_l) == abs(PWM_r))){ /// Rotating Counter Clockwise
    pwm_command(abs(PWM_l),0,abs(PWM_r),0);
    
  }else if((PWM_l > 0) && (PWM_r < 0) && (abs(PWM_l) == abs(PWM_r))){ /// Rotating Clockwise
    pwm_command(0,abs(PWM_l),0,abs(PWM_r));
    
  }else if((PWM_l > 0) && (PWM_r > 0) && (PWM_l < PWM_r)){ /// Turning Left Foward
    pwm_command(0,abs(PWM_l),abs(PWM_r),0);
    
  }else if((PWM_l > 0) && (PWM_r > 0) && (PWM_l > PWM_r)){ /// Turning Right Foward
    pwm_command(0,abs(PWM_l),abs(PWM_r),0);
    
  }else if((PWM_l < 0) && (PWM_r < 0) && (abs(PWM_l) < abs(PWM_r))){ /// Turning Left Backward
    pwm_command(abs(PWM_l),0,0,abs(PWM_r));
    
  }else if((PWM_l < 0) && (PWM_r < 0) && (abs(PWM_l) > abs(PWM_r))){ /// Turning Right Backward
    pwm_command(abs(PWM_l),0,0,abs(PWM_r));
    
  }else if((PWM_l == 0) && (PWM_r == 0)){ /// Stop
    pwm_command(0,0,0,0);
    
  }else{
    pwm_command(0,0,0,0);
    
  }
}

void encoder_calculate() {
  /*
    Function to calculate value from encoder to use in PID.
  */
  unsigned long currentMillis = millis();
  
  if (currentMillis - previousMillis >= encoder_interval) {
    float dt = (currentMillis - previousMillis) / 1000.0;
    previousMillis = currentMillis;

    currentPos_left = encoder_left->getPosition();
    currentPos_right = encoder_right->getPosition();
    
    // 1. Calculate Delta Distance (m) directly
    // (Delta Ticks / Ticks per Rev) * Circumference
    float delta_dist_L = ((float)(currentPos_left - oldPos_left) / COUNTS_PER_REVOLUTION) * WHEEL_CIRCUMFERENCE;
    float delta_dist_R = ((float)(currentPos_right - oldPos_right) / COUNTS_PER_REVOLUTION) * WHEEL_CIRCUMFERENCE;

    // 2. Raw Velocity = Distance / Time
    float raw_vel_L = delta_dist_L / dt;
    float raw_vel_R = delta_dist_R / dt;

    // velocity_mps_left = raw_vel_L;
    // velocity_mps_right = raw_vel_R;

    // 3. Apply Filter
    velocity_mps_left = (filter_alpha * raw_vel_L) + ((1.0 - filter_alpha) * velocity_mps_left);
    velocity_mps_right = (filter_alpha * raw_vel_R) + ((1.0 - filter_alpha) * velocity_mps_right);

    // Update variables for Odom/Debug
    RPM_LEFT = (raw_vel_L / WHEEL_CIRCUMFERENCE) * 60.0;
    RPM_RIGHT = (raw_vel_R / WHEEL_CIRCUMFERENCE) * 60.0;


    // Calculate distance
    distance = ((float)currentPos_left + (float)currentPos_right) / (2.0 * COUNTS_PER_REVOLUTION) * WHEEL_CIRCUMFERENCE;

    oldPos_left = currentPos_left;
    oldPos_right = currentPos_right;
  }
}

double SCurve(double t, double start, double delta_vel, double duration){
  /*
    Functuin to calculate S-Curve.
  */
  if (t >= duration) return start + delta_vel;
  t /= duration / 2;
  if (t < 1) return delta_vel / 2 * t * t * t + start;
  t -= 2;
  return delta_vel / 2 * (t * t * t + 2) + start;
}

void IMU_Quaternion(){
  sh2_SensorValue_t sensorValue;
  if (bno085.getSensorEvent(&sensorValue)) {
    if (sensorValue.sensorId == SH2_GAME_ROTATION_VECTOR) {
      imu_i = sensorValue.un.gameRotationVector.i; // x
      imu_j = sensorValue.un.gameRotationVector.j; // y
      imu_k = sensorValue.un.gameRotationVector.k; // z
      imu_r = sensorValue.un.gameRotationVector.real; // w

      yaw = atan2(2.0 * (imu_r * imu_k + imu_i * imu_j), 1.0 - 2.0 * (imu_j * imu_j + imu_k * imu_k));
    }
  }
}

void Arm_Auto_Cmd() {
  if (up_arm_cache == 1) {
    arm_up_cmd = 1;
    arm_down_cmd = 0;
  }else if (up_arm_cache == -1){
    arm_up_cmd = 0;
    arm_down_cmd = 1;
  }else if (up_arm_cache == 0)
  {
    arm_up_cmd = 0;
    arm_down_cmd = 0;
  }

  if (down_arm_cache == 1) {
    arm_right_cmd = 1;
    arm_left_cmd = 0;
  }else if (down_arm_cache == -1){
    arm_right_cmd = 0;
    arm_left_cmd = 1;
  }else if (down_arm_cache == 0){
    arm_right_cmd = 0;
    arm_left_cmd = 0;
  }

  if (endeffector_cache == 1) {
    arm_press_cmd = 1;
    arm_unpress_cmd = 0;
  } else if (endeffector_cache == 0) {
    arm_press_cmd = 0;
    arm_unpress_cmd = 1;
  } else if (endeffector_cache == -1){
    arm_press_cmd = 0;
    arm_unpress_cmd = -1;
  }
}
void UART_bridge(){
  /*
    Function to send/receive data from Raspberry Pi 5
  */
  outgoingData[0] = (float)millis();
  outgoingData[1] = currentPos_left;
  outgoingData[2] = currentPos_right;
  outgoingData[3] = yaw;
  outgoingData[4] = 0;
  outgoingData[5] = Home_status;
  outgoingData[6] = down_stepper_pos;
  outgoingData[7] = up_stepper_pos;
  outgoingData[8] = PIDsetpoint;
  outgoingData[9] = PIDinput;
  outgoingData[10] = PIDoutput;
  outgoingData[11] = L_PWM_out;
  outgoingData[12] = R_PWM_out;

  uint8_t header = 0xAA;
  Serial2.write(header);

  Serial2.write((uint8_t*)outgoingData, sizeof(outgoingData));



  while (Serial2.available() > 0 && Serial2.peek() != 0xAA) {
      Serial2.read();
    }

  if (Serial2.available() >= (1 + ARRAY_SIZE * sizeof(float))) {
    uint8_t header = Serial2.read();

    if (header == 0xAA){
      Serial2.readBytes((char*)incomingData, sizeof(incomingData));
      cmd_vel_L = incomingData[0];
      cmd_vel_R = incomingData[1];
      down_arm_cache = incomingData[2];
      up_arm_cache = incomingData[3];
      endeffector_cache = incomingData[4];
    }
  }
}

void UART2_bridge() {
  armData[0] = arm_up_cmd;
  armData[1] = arm_down_cmd;
  armData[2] = arm_left_cmd;
  armData[3] = arm_right_cmd;
  armData[4] = arm_press_cmd;
  armData[5] = arm_unpress_cmd;

  uint8_t ESPheader = 0x55;
  Serial1.write(ESPheader);

  Serial1.write((uint8_t*)armData, sizeof(armData));

  while (Serial1.available() > 0 && Serial1.peek() != 0x55) {
    Serial1.read();
  }

  if (Serial1.available() >= (1 + ARM_ARRAY_SIZE * sizeof(float))) {
    uint8_t ESPheader = Serial1.read();

    if (ESPheader == 0x55) {
      Serial1.readBytes((char*)arm_in_Data, sizeof(arm_in_Data));
      up_stepper_pos = arm_in_Data[0];
      down_stepper_pos = arm_in_Data[1];
      Home_status = arm_in_Data[2];
    }
  }
}

void encoder_debug(){
  Serial.print("Output PWM : ");
  Serial.print(PWM_left);
  Serial.print(" | ");
  Serial.print(PWM_right);
  Serial.print("  RPM l/r : ");
  Serial.print(RPM_LEFT);
  Serial.print(" | ");
  Serial.print(RPM_RIGHT);
  Serial.print(" - Velocity l/r (m/s) : ");
  Serial.print(velocity_mps_left);
  Serial.print(" | ");
  Serial.print(velocity_mps_right);
  Serial.print(" - Distance (m): ");
  Serial.println(distance);
}

void debug(){
  Serial.print(analog_ly);
  Serial.print(" | ");
  Serial.print(analog_rx);
  Serial.print(" | ");
  Serial.print(deadzone(analog_ly));
  Serial.print(" | ");
  Serial.println(deadzone(analog_rx));
}

void speed_debug(){
  Serial.print("V (m/s): ");
  Serial.print(linear_velocity);
  Serial.print(" | ");
  Serial.print("W (deg/s): ");
  Serial.print(angular_velocity);
  Serial.print(" | ");
  Serial.print("W (rad/s): ");
  Serial.println(deg2rad(angular_velocity));
}

void PWM_debug(){
  Serial.print("L Wheel V: ");
  Serial.print(left_wheel_velocity);
  Serial.print(" | R Wheel V: ");
  Serial.print(right_wheel_velocity);
  Serial.print(" | PWM left: ");
  Serial.print(PWM_left);
  Serial.print(" | PWM right: ");
  Serial.println(PWM_right);
}

void PID_debug(){
  Serial.print("Setpoint :");
  Serial.print(PIDsetpoint);
  Serial.print(" | Feedback:");
  Serial.print(PIDinput);
  Serial.print(" | error:");
  Serial.print(PIDsetpoint-PIDinput);
  Serial.print(" | PIDoutput :");
  Serial.print(PIDoutput);
  Serial.print(" | PWM_L_out :");
  Serial.print(L_PWM_out);
  Serial.print(" | PWM_R_out :");
  Serial.println(R_PWM_out);
}

void PS5receiver(){
  /*
    Function to receive signal fron joystick
  */
  analog_ly = ps5.LStickY();
  analog_rx = ps5.RStickX();
  analog_right = deadzone(analog_rx);
  analog_left = deadzone(analog_ly);
  angular_velocity = -map(analog_right,-128,127,-max_angular_speed,max_angular_speed); // deg
  linear_velocity = map(analog_left,-128,127,-(max_speed * 1000),(max_speed * 1000)) / 1000.0;
  zero_handle(); /// Handle zero deadzone case.
}

void ControlMode(){
  /*
    Function to change control mode of robot.
  */
  int triangle = ps5.Triangle();
  int square = ps5.Square();
  if ((triangle == 1)){
    manual_mode = 1;
  }else if (square == 1){
    manual_mode = 0;
  }
}

void updateControl(){
  /// S-Curve calculate
  unsigned long elapsed = millis() - moveStartTime;
  currentProfiledWheelL = SCurve((double)elapsed, startWheelL, targetWheelL - startWheelL, RAMP_DURATION);
  currentProfiledWheelR = SCurve((double)elapsed, startWheelR, targetWheelR - startWheelR, RAMP_DURATION);

  PWM_left = speed2pwm(currentProfiledWheelL);
  PWM_right = speed2pwm(currentProfiledWheelR);

  if (PWM_right > SAFETY_PWM){
    PWM_right = SAFETY_PWM;
  }
  
  if (PWM_left > SAFETY_PWM){
    PWM_left = SAFETY_PWM;
  }

  if (PWM_right < -SAFETY_PWM){
    PWM_right = -SAFETY_PWM;
  }

  if (PWM_left < -SAFETY_PWM){
    PWM_left = -SAFETY_PWM;
  }
  encoder_calculate();

  bool isMoving = (abs(targetWheelL) > 0.01 || abs(targetWheelR) > 0.01);

  if (manual_mode == 1) {
    if (rotating == false){
      if (ControlPID.GetMode() == MANUAL){
        PIDoutput = 0;
        ControlPID.SetMode(AUTOMATIC);
        straightStartTime = millis(); // Mark the moment we started going straight
      }

      PIDsetpoint = 0;
      PIDinput =  velocity_mps_right - velocity_mps_left;


      if (isMoving){
        ControlPID.Compute();

        /// PID Fade-in logic
        float timeSinceStraight = millis() - straightStartTime;
        float pidScalar = timeSinceStraight / FADE_DURATION;

        if (pidScalar > 1.0) pidScalar = 1.0;
        if (pidScalar < 0) pidScalar = 0;

        L_PWM_out = PWM_left - (PIDoutput * pidScalar);
        R_PWM_out = PWM_right + (PIDoutput * pidScalar);
      } else{
        PIDoutput = 0;
        L_PWM_out = PWM_left;
        R_PWM_out = PWM_right;
      }    

    } else if (rotating == true){
      ControlPID.SetMode(MANUAL);
      PIDoutput = 0;
      L_PWM_out = PWM_left;
      R_PWM_out = PWM_right;
    }
  }else {
    L_PWM_out = PWM_left;
    R_PWM_out = PWM_right;
  }
  
  

  
  control((int)round(L_PWM_out),(int)round(R_PWM_out));
  // control((int)round(PWM_left),(int)round(PWM_right), 0); // Main control function.
}


/// ######################################################################################
/// Main
/// ######################################################################################
void setup() 
{
  Serial.begin(115200); /// Set Serial Baud rate.
  Serial2.begin(115200, SERIAL_8N1, RXD2, TXD2); /// UART Setup
  Serial1.begin(115200, SERIAL_8N1, RXD1, TXD1); /// ESP2ESP UART Setup

  /// ##################################
  /// Pin Setup
  pinMode(PWML_F,OUTPUT);
  pinMode(PWML_B,OUTPUT);
  pinMode(PWMR_F,OUTPUT);
  pinMode(PWMR_B,OUTPUT);

  /// ##################################


  /// ##################################
  /// Timer Setup 
  timer1 = timerBegin(0, 80, true); /// 80 MHz / 80 = 1 MHz (1 tick = 1 us).
  timerAttachInterrupt(timer1, &onTimer, true);
  timerAlarmWrite(timer1, timer1_interval * 1000, true);
  timerAlarmEnable(timer1);
  /// ##################################
  

  /// ##################################
  /// PS5 Controller Setup
  ps5.attachOnConnect(onConnect);
  ps5.attachOnDisconnect(onDisConnect);
  ps5.begin("90:B6:85:3C:00:79");  /// your PS5 controller mac address.
  while (ps5.isConnected() == false) 
  { 
    Serial.println("PS5 controller not found");
    delay(300);
  }
  Serial.println("Ready.");
  /// ##################################


  /// ##################################
  /// PID safety code !!!
  ControlPID.SetOutputLimits(-80,80);

  ControlPID.SetSampleTime(20);

  ControlPID.SetMode(AUTOMATIC);
  /// ##################################


  /// ##################################
  /// Encdoer Setup 
  encoder_left = new RotaryEncoder(ENCODER_LEFT_A, ENCODER_LEFT_B, RotaryEncoder::LatchMode::TWO03);
  encoder_right = new RotaryEncoder(ENCODER_RIGHT_A, ENCODER_RIGHT_B, RotaryEncoder::LatchMode::TWO03);
  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_A), checkPositon, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_B), checkPositon, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_RIGHT_A), checkPositon, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_RIGHT_B), checkPositon, CHANGE);
  /// ##################################


  /// ##################################
  /// BNO085 Setup
  bno085.begin_I2C();
  bno085.enableReport(SH2_GAME_ROTATION_VECTOR);
  bno085.enableReport(SH2_GYROSCOPE_CALIBRATED);
  /// ##################################


  /// ##################################
  /// Ticker Initialize
  uartTimer.attach(0.01, UART_bridge);
  uart2Timer.attach(0.01, UART2_bridge);
  controlTimer.attach(0.02, updateControl);
  SerialTimer.attach(0.05, SerialTick);
}



/// LOOP # -----------------------------------------------------------------------------------------------------
void loop() 
{
  
  /// Read PS5 Controller Joystick values and calculate desired velocities.
  PS5receiver();

  if (serial_handle){
    serial_handle = false;
    // Serial.print(cmd_vel_L);
    // Serial.print(" | ");
    // Serial.print(cmd_vel_R);
    // Serial.print(" | ");
    // Serial.println(cmd_vel_L - cmd_vel_R);
    
  }

  if (timer_tick){
    timer_tick = false;

    ControlMode();


    if (manual_mode == 1) {
      Arm_control_manual();
    } else if (manual_mode == 0) {
      Arm_Auto_Cmd();
    }
    
    IMU_Quaternion();
    
    //encoder_debug();
    
    // up_stepper.run();
    // down_stepper.run();
    // PID_debug();
    // Serial.print(velocity_mps_left);
    // Serial.print(" ");
    // Serial.print(velocity_mps_right);
    // Serial.print(" ");
    // Serial.println(velocity_mps_left - velocity_mps_right);
  }
  
  /// ################################################
  
  if (cmd_vel_L > 0.5){
    cmd_vel_L = 0.5;
  }else if (cmd_vel_R > 0.5){
    cmd_vel_R = 0.5;
  }else if (cmd_vel_L < -0.5){
    cmd_vel_L = -0.5;
  }else if (cmd_vel_R < -0.5){
    cmd_vel_R = -0.5;
  }


  if ((angular_velocity != 0) || (abs(cmd_vel_L - cmd_vel_R) > 0.008)) {
    rotating = true;
  } else{
    rotating = false;
  }


  /// Convert angular velocity for negative velocity case.
  if (linear_velocity < 0){
    angular_velocity = -angular_velocity;
  }

  /// Use differential drive equations to calculate velocities and convert to PWM values.
  if (manual_mode == 1){
    diffdrive_equation(linear_velocity,deg2rad(angular_velocity),wheel_distance, left_wheel_velocity, right_wheel_velocity);
  // left_wheel_velocity = cmd_vel_L;
  }else if(manual_mode == 0){
    left_wheel_velocity = cmd_vel_L;
    right_wheel_velocity = cmd_vel_R;
  }
  
  // right_wheel_velocity = cmd_vel_R;
  if (abs(left_wheel_velocity - targetWheelL) > 0.01 || abs(right_wheel_velocity - targetWheelR) > 0.01) {
    startWheelL = currentProfiledWheelL;
    startWheelR = currentProfiledWheelR;
    targetWheelL = left_wheel_velocity;
    targetWheelR = right_wheel_velocity;
    moveStartTime = millis();
  }

}