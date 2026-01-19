#if (ARDUINO >= 100)
    #include <Arduino.h>
#else
    #include <WProgram.h>
#endif

#include <Servo.h>
#include <string>
//#include <SimpleKalmanFilter.h>
//#include "ros.h"
///#include "ros/time.h"
//header file for publishing velocities for odom
//#include "lino_msgs/Velocities.h"
//header file for cmd_subscribing to "cmd_vel"
//#include "geometry_msgs/Twist.h"
//#include "sensor_msgs/Range.h"
//header file for pid server
//#include "lino_msgs/PID.h"
//header file for imu
//#include "lino_msgs/Imu.h"

//#include "lino_base_config.h"
//#include "Motor.h"
#include "Kinematics.h"
//#include "PID.h"
#include "Imu.h"
#include "JY901_Serial.h"
#include "MotionGenerator.h"
//#include "Urm4parser.h"

#include <std_msgs/Byte.h>
#include <std_msgs/Int16MultiArray.h>
/*
#define ENCODER_OPTIMIZE_INTERRUPTS // comment this out on Non-Teensy boards
#include "Encoder.h"
*/
#include "Encoder2RPM.h"
//hz
#define IMU_PUBLISH_RATE 50 
#define IMU_PUBLISH_INTERVAL 20 
#define COMMAND_RATE 50 
#define COMMAND_INTERVAL 20 
#define DEBUG_RATE 5
#define BLINK_RATE 2 

#define _MODBUS_ACTIVE

#include <ModbusMaster.h>
#include <TeensyThreads.h>

#define IMU_SERIAL Serial3

#define BMS_RS485_SERIAL Serial1
#define BMS_RS485_DIR_PIN 6

#define MODBUS_WAIT_TIME 700
#define TEENSY_RS485_DIR_PIN 37 
#define MODBUS_SERIAL Serial5
#define REG_ENABLE 0x200E 
#define REG_TARGET_SPEED 0x2088
#define REG_ACCDEC_TIMES 0x2080
#define REG_ENCODER 0x20A7
#define DRIVE_ENABLE 0x08
#define DRIVE_DISABLE 0x07
#define DRIVE_CLEAR_FAULT 0x06

int gBuffers[10];
int t_count = 0;
int t_cmd = 0;
int t_dir = 1;

ModbusMaster modbus_drive;

void preTransmission() { digitalWrite( TEENSY_RS485_DIR_PIN, 1); }
void postTransmission() { digitalWrite( TEENSY_RS485_DIR_PIN, 0); }
Encoder2RPM motor_encoder_left( COUNTS_PER_REV );
Encoder2RPM motor_encoder_right( COUNTS_PER_REV );


#include "PPM_Signal.h"
PPM_Signal remote_chs(PPM_SIGNAL_PIN);


MotionGenerator motor_right_profilegen(400,300,0);
MotionGenerator motor_left_profilegen(400,300,0);
/*
Controller motor_right_controller(Controller::MOTOR_DRIVER, MOTOR1_PWM, MOTOR1_DIR, 0);
Controller motor_left_controller(Controller::MOTOR_DRIVER, MOTOR2_PWM, MOTOR2_DIR, 0); 

const int pwm_max = 200;
const int pwm_min = -200;

PID motor_right_pid(pwm_min, pwm_max, K_P, K_I, K_D);
PID motor_left_pid(pwm_min, pwm_max, K_P, K_I, K_D);
*/
float target_motor_rpm_left = 0;
float target_motor_rpm_right = 0;
bool b_moving = true;
int16_t i_reset_drive = -1;

Kinematics kinematics(Kinematics::LINO_BASE, MAX_RPM, WHEEL_DIAMETER, FR_WHEELS_DISTANCE, LR_WHEELS_DISTANCE);

enum ControlMode{
    AUTO_MODE=0,
    MANUAL_MODE=1,
    BRAKE_MODE=2,
    ABR_BRAKE_MODE=3
};

ControlMode ctr_mode = AUTO_MODE;

float g_req_linear_vel_x = 0;
float g_req_linear_vel_y = 0;
float g_req_angular_vel_z = 0;

unsigned long g_prev_command_time = 0;

//callback function prototypes
void commandCallback(const geometry_msgs::Twist& cmd_msg);
void ioCallback(const std_msgs::Byte& io_msg);
//void PIDCallback(const lino_msgs::PID& pid);

ros::NodeHandle nh;

/*
sensor_msgs::Range range_left;
sensor_msgs::Range range_right;
SimpleKalmanFilter kf_left(0.01, 0.01, 0.05);
SimpleKalmanFilter kf_right(0.01, 0.01, 0.05);
ros::Publisher pub_range_left("/ultrasound_left", &range_left);
ros::Publisher pub_range_right("/ultrasound_right", &range_right);

unsigned int old_sensor_reading[2];

float left_sensor;
float right_sensor;
float left_sensor_kf;
float right_sensor_kf;
*/
bool b_rosConnected = false;
bool b_Door_Active = false; 
bool b_Blink = false;
bool b_Move = false;
bool b_Bumper = false;
bool b_TouchlessSwitch = false;
bool b_ZLTECH = true;
unsigned long prev_io_time = 0;
bool b_Emergency = true;

ros::Subscriber<geometry_msgs::Twist> cmd_sub("cmd_vel", commandCallback);
//ros::Subscriber<lino_msgs::PID> pid_sub("pid", PIDCallback);
ros::Subscriber<std_msgs::Byte> io_sub("inout", ioCallback);

lino_msgs::Imu raw_imu_msg;
ros::Publisher raw_imu_pub("raw_imu", &raw_imu_msg);

lino_msgs::Velocities raw_vel_msg;
ros::Publisher raw_vel_pub("raw_vel", &raw_vel_msg);

std_msgs::Int16MultiArray rbStates_msg;
ros::Publisher rbStates_pub("rbStates", &rbStates_msg);
/*
///// Ultrasonic Functions /////
int returnLastValidRead(unsigned int sensorArray, unsigned int cm)
{
   if( cm != 0 )
      return old_sensor_reading[sensorArray] = cm;
   else
      return old_sensor_reading[sensorArray];
}

void applyKF()
{
   left_sensor = returnLastValidRead(1, urmData[1])*0.01;
   right_sensor = returnLastValidRead(0, urmData[0])*0.01;
   left_sensor_kf = kf_left.updateEstimate(left_sensor);
   right_sensor_kf = kf_right.updateEstimate(right_sensor); 
}
//////////////////////////////
*/

////////////////////////////////////////////////////////
//////////////// BMS //////////////
byte bms_received_bytes[100];
struct BAT_Properties
{
   int16_t vol;
   int16_t amp;
   int16_t res_cap;
   int16_t nor_cap;
   int16_t cycle;
   uint8_t percent;
};

BAT_Properties bat_prop;

bool extract_bat_properties(int16_t no_data)
{
  uint16_t checksum = 0xFFFF;
  for( int index = 2; index < no_data - 3; index++ )
    checksum -= bms_received_bytes[index];
  checksum += 1;
  uint16_t recv_checksum = bms_received_bytes[no_data-3] << 8 | bms_received_bytes[no_data-2];
  if( checksum == recv_checksum )
  {
    bat_prop.vol = bms_received_bytes[4] << 8 | bms_received_bytes[5];
    bat_prop.amp = bms_received_bytes[6] << 8 | bms_received_bytes[7];
    bat_prop.res_cap = bms_received_bytes[8] << 8 | bms_received_bytes[9];
    bat_prop.nor_cap =  bms_received_bytes[10] << 8 | bms_received_bytes[11];
    bat_prop.cycle =  bms_received_bytes[12] << 8 | bms_received_bytes[13];
    bat_prop.percent = bms_received_bytes[23];
    return true;
  }
  else
    return false;
}

void bms_thread()
{
  byte requested_bytes[7]={0xDD, 0xA5, 0x03, 0x00, 0xFF, 0xFD, 0x77};
  int16_t byte_idx = 0;
  while (1)
  {
    digitalWrite( BMS_RS485_DIR_PIN, HIGH );
    BMS_RS485_SERIAL.write(requested_bytes, 7);
    BMS_RS485_SERIAL.flush();
    digitalWrite( BMS_RS485_DIR_PIN, LOW );
    short int no_available_data = BMS_RS485_SERIAL.available();
    while( no_available_data != 0 )
    {
      byte data = BMS_RS485_SERIAL.read();
      if( data == 0xDD )
        byte_idx = 0;
      bms_received_bytes[byte_idx] = data;
      byte_idx ++;
      if( data == 0x77 || byte_idx == 100 )
        break;
      no_available_data = BMS_RS485_SERIAL.available();
    }
    if( extract_bat_properties(byte_idx) )
    {
      /*Serial.print(bat_prop.vol); Serial.print(" ");
      Serial.print(bat_prop.amp); Serial.print(" ");
      Serial.print(bat_prop.res_cap); Serial.print(" ");
      Serial.print(bat_prop.nor_cap);Serial.print(" ");
      Serial.print(bat_prop.cycle);Serial.print(" ");
      Serial.print(bat_prop.percent);
      Serial.println();*/
    }
    threads.delay(500);
  }
}
////////////////////////////////////////////////////////
volatile bool imu_is_initialized = false;
volatile uint8_t imu_result = 0;
typedef struct _IMU_Data{
    double ax, ay, az;
    double gx, gy, gz;
    double mx, my, mz;
} _IMU_Data;

Threads::Mutex imu_lock;
volatile _IMU_Data raw_imu_data;
void imu_thread()
{
    unsigned long prv_time = 0;
    unsigned long del_time = 0;
    while(1)
    {
        prv_time = millis();
        //sanity check if the IMU is connected
        #if 0 
        if (!imu_is_initialized)
        {
            imu_result = initIMU();
            if( imu_result != 0 )
                imu_is_initialized = false;
            else
                imu_is_initialized = true;
        }
        else 
        {
            lino_msgs::Imu raw_imu; 
            
            //pass accelerometer data to imu object
            raw_imu.linear_acceleration = readAccelerometer();
            //pass gyroscope data to imu object
            raw_imu.angular_velocity = readGyroscope();
            //pass accelerometer data to imu object
            raw_imu.magnetic_field = readMagnetometer();
            if( imu_lock.lock() )
            {
                raw_imu_data.ax = raw_imu.linear_acceleration.x;
                raw_imu_data.ay = raw_imu.linear_acceleration.y;
                raw_imu_data.az = raw_imu.linear_acceleration.z;
                raw_imu_data.gx = raw_imu.angular_velocity.x;
                raw_imu_data.gy = raw_imu.angular_velocity.y;
                raw_imu_data.gz = raw_imu.angular_velocity.z;
                raw_imu_data.mx = raw_imu.magnetic_field.x;
                raw_imu_data.my = raw_imu.magnetic_field.y;
                raw_imu_data.mz = raw_imu.magnetic_field.z;
                imu_lock.unlock();
            }
        }
        #else
        if( imu_lock.lock() ) 
        {
            JY901.receiveSerialData();
            imu_lock.unlock();
        }
        #endif
        del_time = (millis() - prv_time)%IMU_PUBLISH_INTERVAL;
        threads.delay(IMU_PUBLISH_INTERVAL - del_time);
    }
}

volatile double current_rpm_left = 0;
volatile double current_rpm_right = 0;
volatile bool b_zltech_status = true;
volatile bool b_zltech_status_prv = false;
volatile int16_t smooth_motor_rpm_left = 0;
volatile int16_t smooth_motor_rpm_right = 0;
volatile bool b_EnableDrive = false;

void zltech_thread()
{
    static int16_t smooth_motor_rpm_left_prv = 0;
    static int16_t smooth_motor_rpm_right_prv = 0;
    static bool b_EnableDrive_prv = false;

    int32_t motor_left_encoder = 0;
    int32_t motor_right_encoder = 0;
    uint8_t modbus_result;

    unsigned long prv_time = 0;
    unsigned long del_time = 0;
    while( 1 )
    {
        prv_time = millis();
        if( b_EnableDrive_prv != b_EnableDrive )
        {
            b_EnableDrive_prv = b_EnableDrive;
            if( !b_EnableDrive )
            {
                threads.delay(1);
                modbus_result = modbus_drive.writeSingleRegister( REG_ENABLE, DRIVE_CLEAR_FAULT );
            }
            int16_t enable = b_EnableDrive ? DRIVE_ENABLE : DRIVE_DISABLE; 
            threads.delay(1);
            modbus_result = modbus_drive.writeSingleRegister( REG_ENABLE, enable );
            /// Set acc/dec 
            threads.delay(1);
            modbus_drive.setTransmitBuffer(0, 250); 
            modbus_drive.setTransmitBuffer(1, 250); 
            modbus_drive.setTransmitBuffer(2, 250); 
            modbus_drive.setTransmitBuffer(3, 250); 
            modbus_result = modbus_drive.writeMultipleRegisters( REG_ACCDEC_TIMES, 4);
            if( modbus_result != modbus_drive.ku8MBSuccess )
                b_zltech_status = false;
            else
                b_zltech_status = true;
            /// Set Kp/Ki,Kf
            threads.delay(1);
            modbus_drive.setTransmitBuffer(0, 1200);
            modbus_drive.setTransmitBuffer(1, 700);
            modbus_drive.setTransmitBuffer(2, 500);
            modbus_drive.writeMultipleRegisters( 0x203C, 3);
            threads.delay(1);
            modbus_drive.writeMultipleRegisters( 0x206C, 3);
        }

        if( b_EnableDrive )
        {
            threads.delay(1);
            modbus_result = modbus_drive.readHoldingRegisters( REG_ENCODER, 4 );
            if( modbus_result == modbus_drive.ku8MBSuccess )
            {
                uint16_t upper_byte = modbus_drive.getResponseBuffer(0);
                uint16_t lower_byte = modbus_drive.getResponseBuffer(1);
                motor_right_encoder = upper_byte << 16 | lower_byte;
                //gBuffers[5] = motor_right_encoder;
                current_rpm_right = motor_encoder_right.getRPM(motor_right_encoder);
                
                upper_byte = modbus_drive.getResponseBuffer(2);
                lower_byte = modbus_drive.getResponseBuffer(3);
                motor_left_encoder = upper_byte << 16 | lower_byte;
                //gBuffers[4] = -motor_left_encoder;
                current_rpm_left = motor_encoder_left.getRPM(-motor_left_encoder);
                b_zltech_status = true; 
            }
            else 
            {
                b_zltech_status = false; 
            }

            if( smooth_motor_rpm_left != smooth_motor_rpm_left_prv || smooth_motor_rpm_right != smooth_motor_rpm_right_prv )
            {
                threads.delay(1); 
                modbus_drive.setTransmitBuffer(1, smooth_motor_rpm_left); 
                modbus_drive.setTransmitBuffer(0, smooth_motor_rpm_right); 
                modbus_result = modbus_drive.writeMultipleRegisters( REG_TARGET_SPEED, 2);
                if( modbus_result != modbus_drive.ku8MBSuccess )
                    b_zltech_status = false;
                smooth_motor_rpm_left_prv = smooth_motor_rpm_left;
                smooth_motor_rpm_right_prv = smooth_motor_rpm_right;
            }
        }
        del_time = (millis() - prv_time)%COMMAND_INTERVAL;
        threads.delay(COMMAND_INTERVAL - del_time); 
    }
}

void setup()
{
    uint16_t mode;
    pinMode(BMS_RS485_DIR_PIN, OUTPUT);
    digitalWrite(BMS_RS485_DIR_PIN, LOW);

    pinMode(TEENSY_RS485_DIR_PIN, OUTPUT);
    digitalWrite(TEENSY_RS485_DIR_PIN, 0);
    #ifdef _MODBUS_ACTIVE 
    MODBUS_SERIAL.begin(115200);
    modbus_drive.begin(1, MODBUS_SERIAL);
    modbus_drive.preTransmission(preTransmission);
    modbus_drive.postTransmission(postTransmission);
    #endif 
    pinMode(TEENSY_LED_PIN, OUTPUT);
 
    pinMode(STATUS_LED_PIN, OUTPUT);
    delay(1);
    digitalWrite(STATUS_LED_PIN, LOW);
  
    pinMode(TOUCHLESS_SWITCH_PIN, INPUT);

    pinMode(EMERGENCY_PIN, INPUT);
    delay(1);
    if( digitalRead(EMERGENCY_PIN) == 0 )
        b_Emergency = true;
    else
        b_Emergency = false;
    
    nh.initNode();
    nh.getHardware()->setBaud(115200);
    //nh.getHardware()->setBaud(57600);
    //nh.getHardware()->setBaud(230400);
    //nh.subscribe(pid_sub);
    nh.subscribe(cmd_sub);
   
    nh.subscribe(io_sub);

    nh.advertise(raw_vel_pub);
    nh.advertise(raw_imu_pub);
/*
    nh.advertise(pub_range_left);
    nh.advertise(pub_range_right);
 
    range_left.radiation_type = sensor_msgs::Range::ULTRASOUND;
    range_left.header.frame_id = "ultrasound_left";
    range_left.field_of_view = 0.5236;
    range_left.min_range = 0.04;
    range_left.max_range = 5.0;
    
    range_right.radiation_type = sensor_msgs::Range::ULTRASOUND;
    range_right.header.frame_id = "ultrasound_right";
    range_right.field_of_view = 0.5236;
    range_right.min_range = 0.04;
    range_right.max_range = 5.0;
*/
    int msg_data_length = 5;
    rbStates_msg.layout.dim = (std_msgs::MultiArrayDimension *)malloc(sizeof(std_msgs::MultiArrayDimension));
    rbStates_msg.layout.dim[0].label = "RobotState";
    rbStates_msg.layout.dim[0].size = msg_data_length; 
// 0 - EMG,Bumper, 1 - % Bat, 2 - Vol Bat, 3 - Drive Status
    rbStates_msg.layout.dim[0].stride = 1;
    rbStates_msg.layout.data_offset = 0;
    //rbStates_msg.data = (unsigned char*)malloc(sizeof(unsigned char)*msg_data_length);
    rbStates_msg.data = (int16_t*)malloc(sizeof(int16_t)*msg_data_length);
    rbStates_msg.data[0] = 0; 
    rbStates_msg.data[1] = 0; 
    rbStates_msg.data[2] = 0;
    rbStates_msg.data[3] = 1;
    rbStates_msg.data_length = msg_data_length;
    nh.advertise(rbStates_pub); 
    //Set Enable Drive
    /*#ifdef _MODBUS_ACTIVE 
    pinMode(ENABLE_DRIVE_PIN, OUTPUT);
    delay(1);
    digitalWrite(ENABLE_DRIVE_PIN, LOW); 
    #endif
    */
    b_EnableDrive = false;
    /*
    //Set Auto Door
    pinMode(AUTO_DOOR_PIN_1, OUTPUT);
    pinMode(AUTO_DOOR_PIN_2, OUTPUT);
    delay(1);
    digitalWrite(AUTO_DOOR_PIN_1, LOW);
    digitalWrite(AUTO_DOOR_PIN_2, HIGH);
    delay(1000);
    digitalWrite(AUTO_DOOR_PIN_2, LOW);
    //Set Bumper
    pinMode(BUMPER_PIN, INPUT); 
    */ 
    IMU_SERIAL.begin(115200);
    JY901.attach(IMU_SERIAL);    
    
    while (!nh.connected())
    {
        nh.spinOnce();
    }
    nh.loginfo("LINOBASE CONNECTED");
    //* Disable For Now 
    BMS_RS485_SERIAL.begin(9600);
    threads.addThread(bms_thread);
    //Enable Drive 
    threads.addThread(zltech_thread);
    threads.addThread(imu_thread);
    #ifdef _MODBUS_ACTIVE 
    //digitalWrite(ENABLE_DRIVE_PIN, HIGH);
    b_EnableDrive = true;
    #endif 
    //*/
    /*
    delay(1);
    motor_right_pid.set_deadband_comp( 14, -14 );
    motor_left_pid.set_deadband_comp( 14, -14 );
    urmInit();
    */
}

void loop()
{
    bool rbStates_changed = false;
    uint8_t result;
    #ifdef _MODBUS_ACTIVE  
    if( !nh.connected() )
    {
        if( b_EnableDrive )
            b_EnableDrive = false;
        nh.spinOnce();
        return;
    }
    else 
    {
        if( !b_EnableDrive && i_reset_drive < 0 )
            b_EnableDrive = true;
        else if( i_reset_drive > 0 )
        {
            i_reset_drive -= 1;
        }
    }
    #endif 
    static unsigned long prev_control_time = 0;
    static unsigned long prev_imu_time = 0;
    static unsigned long prev_debug_time = 0;
    static unsigned long prev_blink_time = 0;
    //static unsigned long prev_urm4_time = 0;
    //this block drives the robot based on defined rate
    if ((millis() - prev_control_time) >= (1000 / COMMAND_RATE))
    {
        int32_t * chs = remote_chs.read_rc();
        prev_io_time = millis(); 
        if( chs[6] < 250 )
        {
            if( !b_EnableDrive )
            {
                b_EnableDrive = true;
                digitalWrite(STATUS_LED_PIN, HIGH);
            }
        }
        else 
        {
            if( b_EnableDrive )
            {
                b_EnableDrive = false;
                digitalWrite(STATUS_LED_PIN, LOW);
            }
        }
        
        if( chs[5] < 250 )
        {
	        ctr_mode = AUTO_MODE;
        }
        else if( chs[5] > 750 )
        {
            ctr_mode = MANUAL_MODE;
#define NORMAL_LIN_VEL_X_SPEED 0.6
#define NORMAL_ANG_VEL_Z_SPEED 0.6
            float lin_vel_x = NORMAL_LIN_VEL_X_SPEED, ang_vel_z = NORMAL_ANG_VEL_Z_SPEED;
            if( chs[3] > -10 )
            {
                float in = ( chs[3] < 0 ) ? 0. : chs[3];
                lin_vel_x *= in*0.001;
            }
            else
                lin_vel_x = 0.;

            if( chs[4] > -10 )
            {
                float in = ( chs[4] < 0 ) ? 0. : chs[4];
                ang_vel_z *= in*0.001;
            }
            else
                ang_vel_z = 0.;
            
            float lin_vel_x_ctrl = (chs[2] - 500) * 0.002;
            float ang_vel_z_ctrl = (chs[1] - 500) * 0.002;

           
            if( chs[2] <= 1000 && chs[2] >= 0 )
            {
                if( chs[2] <= 505 && chs[2] >= 495 )
                    lin_vel_x = 0;
                else
                    lin_vel_x *= lin_vel_x_ctrl;
            }
            else
                lin_vel_x = 0.;
            
            if( chs[1] <= 1000 && chs[1] >= 0 )
            {
                if( chs[1] <= 510 && chs[1] >= 490 )
                    ang_vel_z = 0.;
                else
                    ang_vel_z *= -ang_vel_z_ctrl;
            }
            else
                ang_vel_z = 0.;

            Kinematics::rpm req_rpm = kinematics.getRPM( lin_vel_x, 0, ang_vel_z);
            target_motor_rpm_right = req_rpm.motor2;
            target_motor_rpm_left = req_rpm.motor1;
        } 
        if( DEBUG )
        {
            gBuffers[0] = chs[1];
            gBuffers[1] = chs[2];
            gBuffers[2] = chs[3];
            gBuffers[3] = chs[4];
            gBuffers[4] = chs[5];
            gBuffers[5] = chs[6];
        }
///////////////
/*
// Check Bumper
        int bumper_in = digitalRead(BUMPER_PIN);
        if( bumper_in == 0 )
        {
            ctr_mode = ABR_BRAKE_MODE;
            if( !b_Bumper )
            {
                b_Bumper = true; //Send this state all the time.
                rbStates_msg.data[1] = 0;
                rbStates_changed = true; 
            }
        }
        else if( bumper_in == 1 )
        {
            if( b_Bumper )
            {
                b_Bumper = false;
                rbStates_msg.data[1] = 1;
                rbStates_changed = true;
            }
        }
// Touch Switch
        int touchless_in = digitalRead(TOUCHLESS_SWITCH_PIN);
        if( touchless_in == 0 && !b_TouchlessSwitch )
        {
            b_TouchlessSwitch = true;
            rbStates_msg.data[2] = 0;
            rbStates_changed = true;
        }
        else if( touchless_in == 1 && b_TouchlessSwitch )
        {
            b_TouchlessSwitch = false;
            rbStates_msg.data[2] = 1;
            rbStates_changed = true;
        }
// Emergency Switch
       int emergency_in = digitalRead(EMERGENCY_PIN);
       if( b_Emergency && emergency_in == 0 )
        {
            b_Emergency = false;
            rbStates_msg.data[0] = 0;
            rbStates_changed = true;
        }
        else if( !b_Emergency && emergency_in == 1 )
        {
            b_Emergency = true;
            rbStates_msg.data[0] = 1;
            rbStates_changed = true;
        }
*/    
        moveBase();
        prev_control_time = millis();
    }
/*    
    runUrm4();
    if ((millis() - prev_urm4_time) > 50 )
    {
        applyKF();

        range_left.range = left_sensor_kf;
        range_right.range = right_sensor_kf; 
        
        range_left.header.stamp = nh.now();
        range_right.header.stamp = nh.now();

        pub_range_left.publish(&range_left);
        pub_range_right.publish(&range_right);
        prev_urm4_time = millis();
    }
*/
    //this block stops the motor when no command is received
    if ((millis() - g_prev_command_time) >= 1000)
    {
        stopBase();
    }

    //this block publishes the IMU data based on defined rate
    if ((millis() - prev_imu_time) >= (1000 / IMU_PUBLISH_RATE))
    {
        //sanity check if the IMU is connected
        #if 0 
        if (!imu_is_initialized)
        {
            if( imu_result == 1 )
                nh.logfatal("(1) IMU failed to initialize. Check your IMU connection.");
            else if( imu_result == 2 )
                nh.logfatal("(2) IMU failed to initialize. Check your IMU connection.");
            else if( imu_result == 3 )
                nh.logfatal("(3) IMU failed to initialize. Check your IMU connection.");
        }
        else
        #endif
        {
            publishIMU();
        }
        prev_imu_time = millis();
    }

    //change DEBUG to 0 if you don't want to display
    if(DEBUG)
    {
        if ((millis() - prev_debug_time) >= (1000 / DEBUG_RATE))
        {
            printDebug();
            prev_debug_time = millis();
        }
    }
    if ((millis() - prev_blink_time) >= (1000 / BLINK_RATE))
    {
        if( b_Blink )
        {
            b_Blink = false;
            digitalWrite(TEENSY_LED_PIN, HIGH);
        }
        else
        {
	    b_Blink = true;
            digitalWrite(TEENSY_LED_PIN, LOW);
        }
        
        rbStates_msg.data[1] = bat_prop.percent;
        rbStates_msg.data[2] = bat_prop.vol;
        rbStates_changed = true;
        prev_blink_time = millis();
    }
////////////////////////////////////////////////////////////
    if( rbStates_changed )
        rbStates_pub.publish(&rbStates_msg);
////////////////////////////////////////////////////////////    
    //call all the callbacks waiting to be called
    nh.spinOnce();
}
/*
void PIDCallback(const lino_msgs::PID& pid)
{
    //callback function every time PID constants are received from lino_pid for tuning
    //this callback receives pid object where P,I, and D constants are stored
    motor_right_pid.updateConstants(pid.p, pid.i, pid.d);
    motor_left_pid.updateConstants(pid.p, pid.i, pid.d);
}
*/
void commandCallback(const geometry_msgs::Twist& cmd_msg)
{
    //callback function every time linear and angular speed is received from 'cmd_vel' topic
    //this callback function receives cmd_msg object where linear and angular speed are stored
    g_req_linear_vel_x = cmd_msg.linear.x;
    g_req_linear_vel_y = cmd_msg.linear.y;
    g_req_angular_vel_z = cmd_msg.angular.z;

    g_prev_command_time = millis();
    #ifdef _MODBUS_ACTIVE 
    b_moving = true;
    b_EnableDrive = true; 
    #endif
}

void ioCallback(const std_msgs::Byte & io_msg)
{
    if( (io_msg.data & (1 << 0) ) != 0 )
    {
        b_Door_Active = true;
        prev_io_time = millis(); 
        digitalWrite(AUTO_DOOR_PIN_1, HIGH);
        digitalWrite(AUTO_DOOR_PIN_2, LOW);
    }
    else if( (io_msg.data & (1 << 1) ) != 0 ) 
    {
        digitalWrite(AUTO_DOOR_PIN_1, LOW);
        digitalWrite(AUTO_DOOR_PIN_2, HIGH);
    }
    if( (io_msg.data & (1 << 2)) != 0 )
    {
        int emergency_in = digitalRead(EMERGENCY_PIN);
        if( emergency_in == 0 )
        {
            b_Emergency = false;
            rbStates_msg.data[0] = 0;
            rbStates_pub.publish(&rbStates_msg);
        }
        else if( emergency_in == 1 )
        {
            b_Emergency = true;
            rbStates_msg.data[0] = 1;
            rbStates_pub.publish(&rbStates_msg);
        }
    }
    if( (io_msg.data & (1 << 3)) != 0 )
    {
        i_reset_drive = 70;
        b_EnableDrive = false;
    }
}

void moveBase()
{
    uint8_t result;
    #ifdef _MODBUS_ACTIVE 
    if( b_zltech_status != b_zltech_status_prv )
    {
        b_zltech_status_prv = b_zltech_status;
        if( !b_zltech_status )
        {
            rbStates_msg.data[3] = 0;
            rbStates_pub.publish(&rbStates_msg);
            return;
        }
        else
        {
            rbStates_msg.data[3] = 1;
            rbStates_pub.publish(&rbStates_msg);
        }
    }
    if( b_moving )
    {
        if( ctr_mode == AUTO_MODE )
        {
            Kinematics::rpm req_rpm = kinematics.getRPM(g_req_linear_vel_x, g_req_linear_vel_y, g_req_angular_vel_z);
            target_motor_rpm_left = req_rpm.motor1;
            target_motor_rpm_right = req_rpm.motor2;
        }
        smooth_motor_rpm_left = -target_motor_rpm_left; 
        smooth_motor_rpm_right = target_motor_rpm_right; 
        //smooth_motor_rpm_left = static_cast<int16_t>(motor_left_profilegen.update( -target_motor_rpm_left )); 
        //smooth_motor_rpm_right = static_cast<int16_t>(motor_right_profilegen.update( target_motor_rpm_right )); 
        if( !b_EnableDrive )
        {
            smooth_motor_rpm_left = 0.;
            smooth_motor_rpm_right = 0.;
        }
    }
    #endif
    Kinematics::velocities current_vel;
    current_vel = kinematics.getVelocities(current_rpm_left, current_rpm_right, 0, 0);//, current_rpm3, current_rpm4);
    
    //pass velocities to publisher object
    raw_vel_msg.linear_x = current_vel.linear_x;
    raw_vel_msg.linear_y = current_vel.linear_y;
    raw_vel_msg.angular_z = current_vel.angular_z;
    //publish raw_vel_msg
    raw_vel_pub.publish(&raw_vel_msg);
     
    if(0)//DEBUG)
    {
        gBuffers[0] = current_rpm_left;
        gBuffers[1] = current_rpm_right;
        gBuffers[2] = smooth_motor_rpm_left;
        gBuffers[3] = smooth_motor_rpm_right;
        gBuffers[4] = target_motor_rpm_left;
        gBuffers[5] = target_motor_rpm_right;
    }
     
    if( !b_ZLTECH )
    {
        b_ZLTECH = true;
        rbStates_msg.data[3] = 1;
        rbStates_pub.publish(&rbStates_msg);
    }
}

void stopBase()
{
    g_req_linear_vel_x = 0;
    g_req_linear_vel_y = 0;
    g_req_angular_vel_z = 0;
}

void publishIMU()
{
    if( imu_lock.lock() )
    {  
        #if 0
        /*
        raw_imu_msg.linear_acceleration = readAccelerometer();

        //pass gyroscope data to imu object
        raw_imu_msg.angular_velocity = readGyroscope();

        //pass accelerometer data to imu object
        raw_imu_msg.magnetic_field = readMagnetometer();
        */ 
        //publish raw_imu_msg
        //pass accelerometer data to imu object
        raw_imu_msg.linear_acceleration.x = raw_imu_data.ax;
        raw_imu_msg.linear_acceleration.y = raw_imu_data.ay;
        raw_imu_msg.linear_acceleration.z = raw_imu_data.az;

        //pass gyroscope data to imu object
        raw_imu_msg.angular_velocity.x = raw_imu_data.gx;
        raw_imu_msg.angular_velocity.y = raw_imu_data.gy;
        raw_imu_msg.angular_velocity.z = raw_imu_data.gz;

        //pass accelerometer data to imu object
        raw_imu_msg.magnetic_field.x = raw_imu_data.mx;
        raw_imu_msg.magnetic_field.y = raw_imu_data.my;
        raw_imu_msg.magnetic_field.z = raw_imu_data.mz;
        #else
        /*geometry_msgs::Vector3 zeros;
        zeros.x = zeros.y = zeros.z = 0;
        raw_imu_msg.angular_velocity = zeros;
        zeros.z = 9.8;
        raw_imu_msg.linear_acceleration = zeros;*/
        //pass accelerometer data to imu object
        geometry_msgs::Vector3 accel;
        accel.x = JY901.getAccX()*9.80665;
        accel.y = JY901.getAccY()*9.80665;
        accel.z = JY901.getAccZ()*9.80665;
        raw_imu_msg.linear_acceleration = accel;

        //pass gyroscope data to imu object
        geometry_msgs::Vector3 gyro;
        gyro.x = JY901.getGyroX()*M_PI/180.;
        gyro.y = JY901.getGyroY()*M_PI/180.;
        gyro.z = JY901.getGyroZ()*M_PI/180.;
        raw_imu_msg.angular_velocity = gyro;

        //pass accelerometer data to imu object
        geometry_msgs::Vector3 mag;
        mag.x = JY901.getMagX();
        mag.y = JY901.getMagY();
        mag.z = JY901.getMagZ();
        raw_imu_msg.magnetic_field = mag;
        #endif   
        raw_imu_pub.publish(&raw_imu_msg);
        imu_lock.unlock(); 
    }
}

float mapFloat(float x, float in_min, float in_max, float out_min, float out_max)
{
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

void printDebug()
{
//    return;
    char buffer[50];
     
    sprintf( buffer, "%d %d %d %d %d %d", gBuffers[0], gBuffers[1], gBuffers[2], gBuffers[3], gBuffers[4], gBuffers[5]);
    nh.loginfo(buffer);
    /*
    sprintf (buffer, "Encoder FrontLeft  : %ld", -motor_encoder_right.read());
    nh.loginfo(buffer);
    sprintf (buffer, "Encoder FrontRight : %ld", motor_encoder_left.read());
    nh.loginfo(buffer);
    */
}

