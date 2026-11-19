#define LOG_TAG "DMR"

#include <cybergarage/upnp/cdevice.h>

#include <include/cybergarage/typedef.h>

#include <binder/IPCThreadState.h>

#include <binder/IServiceManager.h>

#include <media/IMediaPlayerService.h>

#include "yani/IYani.h"

#include <string.h>

#include <stdlib.h>

#include <sys/times.h>

#include <time.h>

#include <linux/time.h>

#include "mpu.h"

#include "IR.cpp"

#include <net/if.h>

#include <envitems/ENVUIDlist.h>

#include <envitems/EnvHelperFunc.h>

#include "luci/luci_helper.h"

#include <transportinfo.h>

#include "cutils/properties.h"

#include "AppControl.h"

#include <linux/i2c.h>

#include "dxl_hal.h"

#include "color.h"

#include "nino_defines.h"

#include "gpio.h"

#include <ftphelper.h>

#include <JsonLibre/include/json.h>

#include <JsonLibre/include/reader.h>

#include <JsonLibre/include/value.h>

#include <vector>

#include <time.h>

#include "VL53L0X.h"

#include <sys/socket.h>

#include <arpa/inet.h>

#include <stddef.h>

#include <stdint.h>

#include "osc.h"


#include <queue>

bool DIRECTION = 0; // LEFT = 0, RIGHT = 1     
float MAGNITUDE = 0; //0 - 10

//#define LONG_RANGE
//#define HIGH_SPEED
#define HIGH_ACCURACY
int perform_action = 0; // This variable defines if nino does action while content is being played. 
int fileled;
void ledcolor(uint8_t red, uint8_t blue, uint8_t green);
void i2cwrite2byte(uint8_t regaddr, uint8_t data1, uint8_t data2);
void i2cwrite1byte(uint8_t regaddr, uint8_t data1);
void led_init();
void set_colour(uint8_t red, uint8_t blue, uint8_t green);
void set_colour_choice(uint8_t red, uint8_t blue, uint8_t green, uint8_t ledchoice);
void Led_Pca_setparameter(struct eye * e1, struct eye * e2, uint8_t mode);
float PIDcal2(float setpoint, float actual_position, int value);

volatile int LEDDEVICE = 5, zeroposition = 0, touchflag = 0;
int battery_critical_voltage; //critical volatge multiplied with 10(108 is equal to 10.8V)
#define i2c "/dev/i2c-0"
#define pi 3.1415f
volatile int STEPWALK = 0;
#define sleep_critical 60
#define sleep_notcritical 60
#define NUM_ACTUATOR 12
#define TOTAL_MOTOR 20
#define converttopos 652.229
volatile int motion; //sirena demo
volatile int playmotion = 1;
//volatile int batterystatus;//sinera demo
extern PlayBackCompleteListener playbackcomplete;
bool wacTriggered = false;
bool doRespond = true;
CgMutex * globalCGMutex = NULL;
sp < PlayBackTimer > m_Timer = NULL;
CgUpnpDevice * dev = NULL;
#define PI 3.141592f
void dmrDEinit();
extern void stopOnWacTrigger();
extern void set_compliance_hand(uint8_t a);
void set_compliance_hmotor_CW(uint8_t a);
void set_compliance_hmotor_ACW(uint8_t a);
void Neutral(void);
void Namaste(void);
void rightlegstep(float speedwalk, float dip, float side_off, float boffset, int fw_bw);
void leftlegstep(float speedwalk, float dip, float side_off, float boffset, int fw_bw);
void * DownAction(void * arg);
void * UpperbodyAction(void * arg);
void * FootAction(void * arg);
void STEP_WALK(uint16_t action_no, uint8_t speed);
IMU mpu;
volatile int16_t WALKA, WALKB;
int Touch_status, Imu_status, Tof_status, Power_status, Powervol, Sharp_status, Fall_Protect, Mic_status, Net_status, cloud_actions;
volatile int Touch_check = 1, Tof_check = 1, Sharp_check = 1, Imu_check = 1;
int Config_value;
int touch_thresold = 25;
bool flag_for_fall = false;
int backflip = 0;
int16_t acc_data[3];
int16_t gyr_data[3];
int16_t A;
int16_t B;
int fall_check = 0;
float gyr_angle[3];
float P_gain = 0, I_gain = 0, D_gain = 0;
long unsigned int now, now_walk, last_walk, looptimestop, looptimestart;
long unsigned int last_walk1, start_time, elapsed_time, stop_time;
long unsigned int last, start, stop;
volatile int DOWN = 0;
float pitchoffa, pitchoffb;
char conn_closed[2];
volatile float walk_para[26];
volatile unsigned char walk_parameter[26];
bool intensional_fall = false;
int gpio_fd_open();
void actions1();
void actions2();
void actions3();
void actions4();
void actions5();
void actions6();
void actions7();
void actions8();
void actions9();
void actions10();
int sit_flag=0;

struct Apacket {
  struct Apacket * into;
  uint8_t ddms_nino_state;
  uint32_t time_stamp;
  uint16_t action_no;
  uint8_t speed;
};
struct adata {
  int count;
  struct Apacket * pac_head;
  struct Apacket * pac_tail;

};
struct adata apacket_info;
struct Lpacket {
  struct Lpacket * into;
  uint8_t ddms_nino_state;
  uint32_t time_stamp;
  uint8_t color;
  uint8_t led_choice;
};
struct ldata {
  int count;
  struct Lpacket * pac_head;
  struct Lpacket * pac_tail;

};
struct ldata lpacket_info;
struct eye {
  uint8_t red;
  uint8_t rstate;
  uint8_t green;
  uint8_t gstate;
  uint8_t blue;
  uint8_t bstate;
}
e1, e2;
struct prams {
  uint16_t filenu;
  uint8_t speed;
  int time_stamp;
};

struct readmotorparm {
  uint8_t nread;
  uint8_t nwrite;
  uint8_t baudrate;
  uint8_t commtype;
  char * writebuffer;
  char * readbuffer;
};

struct writei2c {
  uint8_t device_add;
  uint8_t length;
  uint8_t * data;
};
struct readi2c {
  uint8_t device_add;
  uint8_t wlength;
  uint8_t * wdata;
  uint8_t rlength;
  char * rdata;
};
struct motor_value {
  uint8_t error_byte[TOTAL_MOTOR];
  uint8_t voltage_value[TOTAL_MOTOR];
}
nino_value, nino_value1;
float read_motor_voltage(int & error, struct motor_value * nino_value);
float pmbattery();
bool pmbattery_no_action();

queue<int> batt_q ;
queue<int> batt_q_alter ;
queue<int> batt_q_alter_2 ;
int size_of_batt_q=10;
int BATT_CRITICAL_VOLTAGE=114;
int BATT_WARNING_VOLTAGE=115;
int BATT_HAPPY_VOLTAGE=120;
int BATT_WALK_VOLTAGE=130;

float windowBased_battery_check_voltage();
bool windowBased_battery_check_voltage_with_no_actions();
void windowBased_populate_the_values();
bool windowBased_battery_check_voltage_walk();
void print_battery_query();
void stand_to_sit();

struct gpio_bootcamp {
  GPIO * g0[6];

}
ghandler;
enum bot_position {
  neutral = 0,
    sit = 1,
    sitbum = 2,
    fsleep = 3,
    bsleep = 4,
    fsit = 5,
    walka = 6,
    walkb = 7,
    walkstop = 8,
    kick = 9,
};

enum bot_power {
  motoroff = 0,
    motoron = 1,
};

volatile uint8_t touch_control = 0;
int wait_hang = 0;
volatile int cloud_response = 0;
///////////////////////////SD
void poweroff();
void ledgreen();
void ledred();
void ledblue();
void poweron();
void dmrinit();
volatile int i2c_hold = 0;
volatile bot_power power;
bot_position position; //SD
extern volatile int tempwait;
volatile int playingtemp = 0;
volatile int walk_stop = 1;
extern volatile int bot_fall;
volatile int bot_getup = 0;
volatile int bot_fall_det = 0, bot_fall_det1 = 0;
volatile int bot_intentional = 0;
extern volatile bool musicf;
extern volatile bool ispaused;

volatile float speedwalk = 1, sidespeed = 1;
volatile int leg = 0;

volatile int music_play = 2;
inline long myclock1() {
  struct timeval tv;
  gettimeofday( & tv, NULL);
  return (tv.tv_sec * 1000 + tv.tv_usec / 1000);
}

int initial_pose[20];
double tl[5] = {0};
double tr[5] = {0};
double t1[5] = {0};
double t2[5] = {0};
uint16_t pos[12], vel[12], offmotor[12], posup[12];
int direction_left[5] = {1,1,1,-1,1};
int direction_right[5] = {1,1,-1,1,-1};
const int sample = 28;
const int sample1 = 40;

Appcontrol a;
float TL[5]; 
float TR[5];
volatile float OFFSET_ROLL = 0 * PI / 180; //radians 2 degrees
uint16_t motorPositions[12];
uint16_t motorPositions1[20];
uint16_t velocity[12];
uint16_t velocity1[20];

//float timestep = 0.025;
volatile float del_move[3] = { 3 * 2 * PI / 4, 0, 0};
volatile float del_bal[3] = {PI,PI,0};
volatile float bal_offset[3] = {0,0,0};
volatile float DIP = 25, DipChange;
float init_pitch = 0;

// NINO v3
volatile float Ti = 0.6;
volatile float timestep = 0.01;
volatile float A_move[3] = {15,0,50};
volatile float A_bal[3] = {0,10,0};
volatile float r = 0.1; //0.25*Ti/4
volatile float Kp = 0.8, Ki = 0.12, Kd = 0.000; //0.5,0.07,0
volatile float Kp1 = 0.7, Ki1 = 0.12, Kd1 = 0.0;
//volatile float Kp1 = 0,Ki1 = 0,Kd1 =0.0;
volatile int NOSTEPS = 15;
volatile int BOFF = 90; // given interms of motor value //10  orignal- 150

float tyf1[28] = {
  4.4369767,
  -0.84709348,
  -5.587245,
  -9.5457871,
  -12.524222,
  -14.373198,
  -15,
  -14.373198,
  -12.524222,
  -9.5457871,
  -5.587245,
  -0.84709348,
  4.4369767,
  10,
  15.563023,
  20.847093,
  25.587245,
  29.545787,
  32.524222,
  34.373198,
  35,
  34.373198,
  32.524222,
  29.545787,
  25.587245,
  20.847093,
  15.563023,
  10
};
float tzf[28] = {
  -2.2252093,
  -4.3388374,
  -6.234898,
  -7.8183148,
  -9.0096887,
  -9.7492791,
  -10,
  -9.7492791,
  -9.0096887,
  -7.8183148,
  -6.234898,
  -4.3388374,
  -2.2252093,
  0,
  4.0934617,
  12.301004,
  19.798555,
  26.144612,
  30.965228,
  33.976211,
  35,
  33.976211,
  30.965228,
  26.144612,
  19.798555,
  12.301004,
  4.0934617,
  0
};

float txf2[28] = {
  -14.806208,
  -13.682993,
  -11.873657,
  -9.4689252,
  -6.5893823,
  -3.3794203,
  0,
  3.3794203,
  6.5893823,
  9.4689252,
  11.873657,
  13.682993,
  14.806208,
  15,
  14.806208,
  13.682993,
  11.873657,
  9.4689252,
  6.5893823,
  3.3794203,
  0,
  -3.3794203,
  -6.5893823,
  -9.4689252,
  -11.873657,
  -13.682993,
  -14.806208,
  -15
};
float tyf2[28] = {
  -15.563023,
  -20.847093,
  -25.587245,
  -29.545787,
  -32.524222,
  -34.373198,
  -35,
  -34.373198,
  -32.524222,
  -29.545787,
  -25.587245,
  -20.847093,
  -15.563023,
  -10,
  -4.4369767,
  0.84709348,
  5.587245,
  9.5457871,
  12.524222,
  14.373198,
  15,
  14.373198,
  12.524222,
  9.5457871,
  5.587245,
  0.84709348,
  -4.4369767,
  -10
};
float tzf2[28] = {
  4.0934617,
  12.301004,
  19.798555,
  26.144612,
  30.965228,
  33.976211,
  35,
  33.976211,
  30.965228,
  26.144612,
  19.798555,
  12.301004,
  4.0934617,
  0,
  -2.2252093,
  -4.3388374,
  -6.234898,
  -7.8183148,
  -9.0096887,
  -9.7492791,
  -10,
  -9.7492791,
  -9.0096887,
  -7.8183148,
  -6.234898,
  -4.3388374,
  -2.2252093,
  0
};

// side walk //
float tx1[32] = {
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0
};
float ty1[32] = {
  -3.1952633,
  -1.1036198,
  1.1072942,
  3.3525143,
  5.5457581,
  7.6027404,
  9.4444125,
  11,
  12.209723,
  13.027091,
  13.420695,
  13.375408,
  12.89297,
  11.991922,
  10.706889,
  -5,
  7.1952633,
  5.1036198,
  2.8927058,
  0.64748566,
  -1.5457581,
  -3.6027404,
  -5.4444125,
  -7,
  -8.2097226,
  -9.0270912,
  -9.4206949,
  -9.3754077,
  -8.89297,
  -7.9919215,
  -6.7068891,
  -5
};
float tz1[32] = {
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0.43619387,
  2.5881905,
  4.6174861,
  6.4278761,
  7.9335334,
  9.0630779,
  9.7629601,
  10,
  9.7629601,
  9.0630779,
  7.9335334,
  6.4278761,
  4.6174861,
  2.5881905,
  0.43619387,
  0
};

float tx2[32] = {
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0
};
float ty2[32] = {
  3.1952633,
  1.1036198,
  -1.1072942,
  -3.3525143,
  -5.5457581,
  -7.6027404,
  -9.4444125,
  -11,
  -12.209723,
  -13.027091,
  -13.420695,
  -13.375408,
  -12.89297,
  -11.991922,
  -10.706889,
  -9,
  -7.1952633,
  -5.1036198,
  -2.8927058,
  -0.64748566,
  1.5457581,
  3.6027404,
  5.4444125,
  7,
  8.2097226,
  9.0270912,
  9.4206949,
  9.3754077,
  8.89297,
  7.9919215,
  6.7068891,
  -9
};
float tz2[32] = {
  0.43619387,
  2.5881905,
  4.6174861,
  6.4278761,
  7.9335334,
  9.0630779,
  9.7629601,
  10,
  9.7629601,
  9.0630779,
  7.9335334,
  6.4278761,
  4.6174861,
  2.5881905,
  0.43619387,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  0
};

float tx3[40] = {
  15,
  14.443673,
  13.531695,
  12.286522,
  10.738814,
  8.926681,
  6.8947432,
  4.693034,
  2.3757666,
  0,
  -2.3757666,
  -4.693034,
  -6.8947432,
  -8.926681,
  -10.738814,
  -12.286522,
  -13.531695,
  -14.443673,
  -15,
  -15,
  -15,
  -14.443673,
  -13.531695,
  -12.286522,
  -10.738814,
  -8.926681,
  -6.8947432,
  -4.693034,
  -2.3757666,
  0,
  2.3757666,
  4.693034,
  6.8947432,
  8.926681,
  10.738814,
  12.286522,
  13.531695,
  14.443673,
  15,
  15
};
float txb3[40] = {
  -15,
  -14.443673,
  -13.531695,
  -12.286522,
  -10.738814,
  -8.926681,
  -6.8947432,
  -4.693034,
  -2.3757666,
  0,
  2.3757666,
  4.693034,
  6.8947432,
  8.926681,
  10.738814,
  12.286522,
  13.531695,
  14.443673,
  15,
  15,
  15,
  14.443673,
  13.531695,
  12.286522,
  10.738814,
  8.926681,
  6.8947432,
  4.693034,
  2.3757666,
  0,
  -2.3757666,
  -4.693034,
  -6.8947432,
  -8.926681,
  -10.738814,
  -12.286522,
  -13.531695,
  -14.443673,
  -15,
  -15
};
float ty3[40] = {
  5.306966,
  0.72949017,
  -3.619715,
  -7.6335576,
  -11.213203,
  -14.27051,
  -16.730196,
  -18.531695,
  -19.63065,
  -20,
  -19.63065,
  -18.531695,
  -16.730196,
  -14.27051,
  -11.213203,
  -7.6335576,
  -3.619715,
  0.72949017,
  5.306966,
  10,
  14.693034,
  19.27051,
  23.619715,
  27.633558,
  31.213203,
  34.27051,
  36.730196,
  38.531695,
  39.63065,
  40,
  39.63065,
  38.531695,
  36.730196,
  34.27051,
  31.213203,
  27.633558,
  23.619715,
  19.27051,
  14.693034,
  10
};
float tz3[40] = {
  -1.5643447,
  -3.0901699,
  -4.539905,
  -5.8778525,
  -7.0710678,
  -8.0901699,
  -8.9100652,
  -9.5105652,
  -9.8768834,
  -10,
  -9.8768834,
  -9.5105652,
  -8.9100652,
  -8.0901699,
  -7.0710678,
  -5.8778525,
  -4.539905,
  -3.0901699,
  -1.5643447,
  0,
  1.5643447,
  7.4313744,
  13.090409,
  18.377853,
  23.140758,
  27.241281,
  30.5607,
  33.002881,
  34.497077,
  35,
  34.497077,
  33.002881,
  30.5607,
  27.241281,
  23.140758,
  18.377853,
  13.090409,
  7.4313744,
  1.5643447,
  0
};

float tx4[40] = {
  -15,
  -14.443673,
  -13.531695,
  -12.286522,
  -10.738814,
  -8.926681,
  -6.8947432,
  -4.693034,
  -2.3757666,
  0,
  2.3757666,
  4.693034,
  6.8947432,
  8.926681,
  10.738814,
  12.286522,
  13.531695,
  14.443673,
  15,
  15,
  15,
  14.443673,
  13.531695,
  12.286522,
  10.738814,
  8.926681,
  6.8947432,
  4.693034,
  2.3757666,
  0,
  -2.3757666,
  -4.693034,
  -6.8947432,
  -8.926681,
  -10.738814,
  -12.286522,
  -13.531695,
  -14.443673,
  -15,
  -15
};
float txb4[40] = {
  15,
  14.443673,
  13.531695,
  12.286522,
  10.738814,
  8.926681,
  6.8947432,
  4.693034,
  2.3757666,
  0,
  -2.3757666,
  -4.693034,
  -6.8947432,
  -8.926681,
  -10.738814,
  -12.286522,
  -13.531695,
  -14.443673,
  -15,
  -15,
  -15,
  -14.443673,
  -13.531695,
  -12.286522,
  -10.738814,
  -8.926681,
  -6.8947432,
  -4.693034,
  -2.3757666,
  0,
  2.3757666,
  4.693034,
  6.8947432,
  8.926681,
  10.738814,
  12.286522,
  13.531695,
  14.443673,
  15,
  15
};
float ty4[40] = {
  -14.693034,
  -19.27051,
  -23.619715,
  -27.633558,
  -31.213203,
  -34.27051,
  -36.730196,
  -38.531695,
  -39.63065,
  -40,
  -39.63065,
  -38.531695,
  -36.730196,
  -34.27051,
  -31.213203,
  -27.633558,
  -23.619715,
  -19.27051,
  -14.693034,
  -10,
  -5.306966,
  -0.72949017,
  3.619715,
  7.6335576,
  11.213203,
  14.27051,
  16.730196,
  18.531695,
  19.63065,
  20,
  19.63065,
  18.531695,
  16.730196,
  14.27051,
  11.213203,
  7.6335576,
  3.619715,
  -0.72949017,
  -5.306966,
  -10
};
float tz4[40] = {
  1.5643447,
  7.4313744,
  13.090409,
  18.377853,
  23.140758,
  27.241281,
  30.5607,
  33.002881,
  34.497077,
  35,
  34.497077,
  33.002881,
  30.5607,
  27.241281,
  23.140758,
  18.377853,
  13.090409,
  7.4313744,
  1.5643447,
  0,
  -1.5643447,
  -3.0901699,
  -4.539905,
  -5.8778525,
  -7.0710678,
  -8.0901699,
  -8.9100652,
  -9.5105652,
  -9.8768834,
  -10,
  -9.8768834,
  -9.5105652,
  -8.9100652,
  -8.0901699,
  -7.0710678,
  -5.8778525,
  -4.539905,
  -3.0901699,
  -1.5643447,
  0
};

void Tokenize(const string & str,
  vector < string > & tokens,
  const string & delimiters = " ");
void sendBYEBYE();
void sendALIVE();
void dmrinit();
enum actionbot {
  bwalk_s = 0,
    bwalk_f = 1,
    bkick = 2
};
#define NINOV3 

struct battery_management {
  int battery_cricitcal;
  pthread_mutex_t battery_mutex;
  pthread_cond_t cond;
};
struct battery_management battery;

actionbot action_state = bwalk_s;

DmrStart * DmrStart::s_instance = NULL;

DmrStart * DmrStart::getInstance() {
  if (!s_instance) {
    s_instance = new DmrStart();
  }
  return s_instance;
}

void DmrStart::deleteInstance() {
  if (s_instance != NULL) {
    delete s_instance;
    s_instance = NULL;
  }
}



LUCIHelper * DmrStart::getLuciHelperInstance() {

  if (m_luciHelper != NULL)
    return m_luciHelper;

  return NULL;

}

void windowBased_populate_the_values(){
  int motor_error = 0;
  for(int j=0;j<size_of_batt_q;j++){
    int i=read_motor_voltage(motor_error, & nino_value);
      batt_q.push(i);
      ALOGE("******* Battery data added in the queue:%d > %d",j,i);
      usleep(200);
  }
  batt_q_alter_2=batt_q;
  print_battery_query();
}


void * windowBased_battery_check_voltage(void * arg){ 

  sleep(10);
  ALOGE("STARTING BATTERY CHECKS.");
  int aftermeth=0;
  while(1){
    if(Power_status==1){
      if(motion==0){
    int motor_error = 0;
    float avg_batt = 0.0, value = 0.0;
    int runtime_battery_voltage=read_motor_voltage(motor_error, & nino_value);

    ALOGE("------------------ New Added Battery Value is %d ------------------",runtime_battery_voltage);
    batt_q.push(runtime_battery_voltage);
  	batt_q.pop();
    batt_q_alter=batt_q;

    while (!batt_q_alter.empty()) {
        avg_batt = avg_batt + batt_q_alter.front();
        batt_q_alter.pop();
    }
    avg_batt=avg_batt/batt_q.size();
    print_battery_query();
    ALOGE("											");
    ALOGE("											");
    ALOGE("V:Current Battery Value %f with reference of %d", avg_batt, BATT_WARNING_VOLTAGE);
    ALOGE("											");
    ALOGE("											");
    ALOGE("_______________________________________________________________________________________________");

    if(avg_batt > 0 && avg_batt > BATT_HAPPY_VOLTAGE)
    {
      if(aftermeth==1){
        aftermeth=0;
        ALOGE("ENOUGH VOLTAGE GAINED BEFORE SHUTDOWN");
        Imu_status = 1;
        Neutral();
        sit_flag=0;
        a.Movement1("/data/fliptofront.bin");
        a.Movement1("/data/forward_getup.bin");
        
      }
    }
    if (avg_batt > 0 && avg_batt < BATT_WARNING_VOLTAGE) {
      if(sit_flag==0){
        sit_flag=1;
        aftermeth=1;
        ALOGE("SEMI-LOW VOLTAGE DETECTED");
        system("LMPapp play /data/let_me_sit.mp3");
        Imu_status = 0;
        system("LUCI_local 245 Walkstop");
        sleep(2);
        Neutral();
       // a.Movement1("/data/Fall_Safe.bin");
        stand_to_sit();
        sleep(2);
        }
    }

    if (intensional_fall == false) {
      if (avg_batt > 0 && avg_batt < BATT_CRITICAL_VOLTAGE) {
      ALOGE("LOW VOLTAGE DETECTED");
      system("LMPapp play /data/battery.mp3");
      intensional_fall = true;
      Imu_status = 0;
      system("LUCI_local 245 Walkstop");
      sleep(5);
      Neutral();
      // a.Movement1("/data/Fall_Safe.bin");
      sleep(5);
      system("reboot");
      }
      else {
          value = avg_batt + 3;
      }
      }
  }
  else{
    ALOGE("returning valid value because motion in 1");
  }
  sleep(15);
  }
  else{
    ALOGE("POWER STATUS IS FALSE");
    sleep(5);
  }
  }
  return 0;
}

float windowBased_battery_check_voltage(){ 

  if(motion==0){
    int motor_error = 0;
    float avg_batt = 0.0, value = 0.0;
    int runtime_battery_voltage=read_motor_voltage(motor_error, & nino_value);

    ALOGE("------------------ New Added Battery Value is %d ------------------",runtime_battery_voltage);
    batt_q.push(runtime_battery_voltage);
  	batt_q.pop();
    batt_q_alter=batt_q;

    while (!batt_q_alter.empty()) {
        avg_batt = avg_batt + batt_q_alter.front();
        batt_q_alter.pop();
    }
    avg_batt=avg_batt/batt_q.size();
    print_battery_query();
        ALOGE("											");
        ALOGE("											");
        ALOGE("V:Current Battery Value %f with reference of %d", avg_batt, BATT_CRITICAL_VOLTAGE);
        ALOGE("											");
        ALOGE("											");
         ALOGE("_______________________________________________________________________________________________");

    if (intensional_fall == false) {
        if (avg_batt > 0 && avg_batt < BATT_CRITICAL_VOLTAGE) {
        ALOGE("LOW VOLTAGE DETECTED");
        system("LMPapp play /data/battery.mp3");
        intensional_fall = true;
        Imu_status == 0;
        system("LUCI_local 245 Walkstop");
        sleep(5);
        Neutral();
        a.Movement1("/data/Fall_Safe.bin");
        sleep(5);
        system("reboot");

        }
        else {
            value = avg_batt + 3;
        }
  }
    return value;
  }
  else{
    ALOGE("returning valid value because motion in 1");
    return 145;
  }
}

bool windowBased_battery_check_voltage_walk(){ 
    int motor_error = 0;
    float avg_batt = 0.0, value = 0.0;
    int runtime_battery_voltage=read_motor_voltage(motor_error, & nino_value);

    ALOGE("------------------ New Added Battery Value is %d ------------------",runtime_battery_voltage);
    batt_q.push(runtime_battery_voltage);
  	batt_q.pop();
    batt_q_alter=batt_q;

    while (!batt_q_alter.empty()) {
        avg_batt = avg_batt + batt_q_alter.front();
        batt_q_alter.pop();
    }
    avg_batt=avg_batt/batt_q.size();
    print_battery_query();
    ALOGE("											");
    ALOGE("											");
    ALOGE("V:Current Battery Value %f with reference of %d", avg_batt, BATT_WALK_VOLTAGE);
    ALOGE("											");
    ALOGE("											");
      ALOGE("_______________________________________________________________________________________________");

    if (avg_batt > 0 && avg_batt < BATT_WALK_VOLTAGE) {
      ALOGE("LOW VOLTAGE DETECTED FOR WALK");
      //system("LMPapp play /data/low_battery_for_walk.mp3");
      return false;
    }
  ALOGE("WALKA MOTION SEEMS TO BE 1,RETURNING TRUE");
  return true;
}

void print_battery_query(){
  batt_q_alter_2=batt_q;
  ALOGE("__________________BATTERY QUEUE__________________");
  while (!batt_q_alter_2.empty()) {
    ALOGE(">%d",batt_q_alter_2.front());
    batt_q_alter_2.pop();
    }
  ALOGE("__________________BATTERY QUEUE__________________");
}

bool windowBased_battery_check_voltage_with_no_actions(){
    int motor_error = 0;
    int runtime_battery_voltage=read_motor_voltage(motor_error, & nino_value);
    float avg_batt = 0.0;
    bool value = false;

    batt_q.push(runtime_battery_voltage);
	  batt_q.pop();
    batt_q_alter=batt_q;
    ALOGE("------------------ New Added Battery Value is %d ------------------",runtime_battery_voltage);

    while (!batt_q_alter.empty()) {
        avg_batt = avg_batt + batt_q_alter.front();
        batt_q_alter.pop();
    }
    avg_batt=avg_batt/size_of_batt_q;
    print_battery_query();

    ALOGE("											");
    ALOGE("											");
    ALOGE("average voltage=%f and BATT_HAPPY_VOLTAGE to be gained is %d ", avg_batt, BATT_HAPPY_VOLTAGE);
    ALOGE("											");
    ALOGE("											");

    if (avg_batt > 0 && avg_batt < BATT_HAPPY_VOLTAGE) {
        ALOGE("#####################		LOW VOLTAGE DETECTED		##################");
        value = false;
        Imu_status == 0;
    } else {
        ALOGE("@@@@@@@@@@@@@@@@@@@@@@@		ENOUGH VOLTAGE GAINED		@@@@@@@@@@@@@@@@@@@@@@@@");
        value = true;
    }

    sleep(5);
    return value;

}

DmrStart::DmrStart(): Thread(false),
  m_luciHelper(NULL)

{
  m_luciHelper = new android::LUCIHelper();
  sleep(2);

  while (!m_luciHelper -> initCheck())
    sleep(5);
  sleep(2);

  char * dataM = (char * ) malloc(sizeof(char) * 20);
  int datalenM;
  m_luciHelper -> readRemoteMessage(LUCI_MESSAGEBOX_NETWORKSTATUS, dataM, datalenM);

  if (memcmp(dataM, "3#1,0#2,0#3,1#4,0", 17) == 0) //To disable Mic (mic_status is the global variable) in SA mode.
  {
    Net_status = 0;
  } else if ((memcmp(dataM, "3#1,1#2,0#3,1#4,0", 17) == 0) || (memcmp(dataM, "1#1,1#2,0#3,0#4,0", 17) == 0)) {
    Net_status = 1;
  }
  ALOGE("Net_status : %d", Net_status);
  free(dataM);

  messageBoxes.add(LUCI_MESSAGEBOX_DMR_RESTART);
  messageBoxes.add(LUCI_MESSAGEBOX_WAC_START);
  messageBoxes.add(LUCI_MESSAGEBOX_BOT);
  messageBoxes.add(LUCI_MESSAGEBOX_APP);
  messageBoxes.add(LUCI_MESSAGEBOX_SIT);
  messageBoxes.add(LUCI_MESSAGEBOX_CONFIG);
  messageBoxes.add(LUCI_MESSAGEBOX_POWER);
  messageBoxes.add(LUCI_MESSAGEBOX_BATTERYSTATUS);
  messageBoxes.add(LUCI_MESSAGEBOX_UART_WRITE);
  messageBoxes.add(LUCI_MESSAGEBOX_TEMPERATURE);
  messageBoxes.add(LUCI_MESSAGEBOX_ABOUTME);
  messageBoxes.add(LUCI_MESSAGEBOX_WAKEUP);
  messageBoxes.add(LUCI_MESSAGEBOX_CLOUD_FETCH);
  messageBoxes.add(LUCI_MESSAGEBOX_PLAYSTATE);
  messageBoxes.add(LUCI_MESSAGEBOX_TOUCH);
  messageBoxes.add(LUCI_MESSAGEBOX_FNAME);
  messageBoxes.add(LUCI_MESSAGEBOX_WINDOWS_TOOL);
  messageBoxes.add(LUCI_MESSAGEBOX_LED);
  messageBoxes.add(LUCI_MESSAGEBOX_TOUCH_CONTROL);
  messageBoxes.add(LUCI_MESSAGEBOX_WALKPARAMETER);
  messageBoxes.add(LUCI_MESSAGEBOX_WALKPARAMETER_ANDROID);
  messageBoxes.add(LUCI_MESSAGEBOX_TURN);
  messageBoxes.add(LUCI_MESSAGEBOX_DEBUG);

  #if 0
  messageBoxes.add(LUCI_MESSAGEBOX_DDMS_OOH_MASTER);
  #endif
  m_luciHelper -> registerListener(this, messageBoxes);

  #ifdef NINOV3
    system("LMPapp play /data/booting_upv3.mp3");
  #else
    system("LMPapp play /data/booting_up_nina.mp3");
  #endif
  battery.battery_cricitcal = 0;
  sleep(1);

  //position= a.PositionCheck();
  //check this code afterward foir program
  ALOGE("Position is: %d", position);
  if (position == 1) {
    poweroff();
    ledred();
    power = motoroff;
  } else {
    power = motoron;
    ledgreen();

  }
  ghandler.g0[0] = new GPIO(GPIO0);
  ghandler.g0[1] = new GPIO(GPIO1);
  ghandler.g0[2] = new GPIO(GPIO2);
  ghandler.g0[3] = new GPIO(GPIO3);
  ghandler.g0[4] = new GPIO(29);
  ghandler.g0[5] = new GPIO(28);

  position = neutral;
  bool value5 = false;
  bool forsomething = false;

  windowBased_populate_the_values();

  while (value5 == false) {
    ALOGE("V:CHECKING FOR VOLTAGE");
    value5 = windowBased_battery_check_voltage_with_no_actions();
    if (value5 == false) {
      ALOGE("THE VALUE IS FALSE");
      system("LUCI_local 20 1");
      system("LMPapp play /data/tired.mp3");
      forsomething = true;
      sleep(5);
      //system("reboot");
    }
  }
  if (forsomething == true) {
     ALOGE("THE VALUE IS TRUE");
    system("LUCI_local 21 1");
  }

  #ifdef NINOV3
  system("LMPapp play /data/hello_therev3.mp3");
  Neutral();
  #else
  system("LMPapp play /data/hello_there_nina.mp3");
  Neutral();

  #endif
  Neutral();
  position = neutral;
}

DmrStart::~DmrStart() {

  ALOGE("------------------------inside destructor DMRSTART----------------------called");
  if (m_luciHelper) {
    m_luciHelper -> unregisterListener(this, messageBoxes);
    delete m_luciHelper;
    m_luciHelper = NULL;
  }
}

bool DmrStart::threadLoop() {
  dmrinit();
  return 0;
}

void sw(uint16_t * pos, uint16_t * vel) {
  uint16_t i, k;
  dxl_set_txpacket_id(BROADCAST_ID);
  dxl_set_txpacket_instruction(INST_SYNC_WRITE);
  dxl_set_txpacket_parameter(0, 30);
  dxl_set_txpacket_parameter(1, 4); {
    k = * pos + a.motor[i]; //allen
    dxl_set_txpacket_parameter(2 + 5 * i, i + 1);
    dxl_set_txpacket_parameter(2 + 5 * i + 1, * pos & 0xff);
    dxl_set_txpacket_parameter(2 + 5 * i + 2, ( * pos >> 8) & 0xff);
    //ALOGE("motor1 [%d]=%d\n",i,a.motor[i]);
    dxl_set_txpacket_parameter(2 + 5 * i + 3, * vel & 0xff);
    dxl_set_txpacket_parameter(2 + 5 * i + 4, ( * vel >> 8) & 0xff);
    vel++, pos++;
  }

  dxl_set_txpacket_length((4 + 1) * NUM_ACTUATOR_WALK + 4);
  if (dx_set_baud_230400())
    dxl_txrx_packet();
  // usleep(5000);

  now_walk = myclock1();
  unsigned long time_walk = (now_walk - last_walk);
  //ALOGE("beforeif timewalk = %d\n",time_walk );
  if ((time_walk < 15) && (time_walk > 0)) {
    time_walk = (15 - time_walk);
    //ALOGE("timewalk = %d\n",time_walk );
    unsigned long time_before = myclock1();
    usleep((time_walk) * 1000);
    //ALOGE("time after sleep = %d\n",myclock1()-time_before);
  }
  last_walk = now_walk;
}

void sw4(uint16_t * pos, uint16_t * vel) {
  uint16_t i, k;
  dxl_set_txpacket_id(BROADCAST_ID);
  dxl_set_txpacket_instruction(INST_SYNC_WRITE);
  dxl_set_txpacket_parameter(0, 30);
  dxl_set_txpacket_parameter(1, 4);
  for (i = 0; i < NUM_ACTUATOR_WALK; i++) //need to change
  {
    k = * pos + a.motor[i];
    dxl_set_txpacket_parameter(2 + 5 * i, i + 1);
    dxl_set_txpacket_parameter(2 + 5 * i + 1, k & 0xff);
    dxl_set_txpacket_parameter(2 + 5 * i + 2, (k >> 8) & 0xff);
    //ALOGE("motor1 [%d]=%d\n",i,a.motor[i]);
    dxl_set_txpacket_parameter(2 + 5 * i + 3, * vel & 0xff);
    dxl_set_txpacket_parameter(2 + 5 * i + 4, ( * vel >> 8) & 0xff);
    vel++, pos++;
  }

  dxl_set_txpacket_length((4 + 1) * NUM_ACTUATOR_WALK + 4);
  if (dx_set_baud_230400())
    dxl_txrx_packet();
  // usleep(5000);

  now_walk = myclock1();
  unsigned long time_walk = (now_walk - last_walk);
  //ALOGE("beforeif timewalk = %d\n",time_walk );
  if ((time_walk < 15) && (time_walk > 0)) {
    time_walk = (15 - time_walk);
    //ALOGE("timewalk = %d\n",time_walk );
    unsigned long time_before = myclock1();
    usleep((time_walk) * 1000);
    //ALOGE("time after sleep = %d\n",myclock1()-time_before);
  }
  last_walk = now_walk;
}

void float_to_bytes(float x, uint8_t * bytes) {
  size_t siz = sizeof(float);
  memcpy(bytes, & x, siz);
}

float bytes_to_float(uint8_t * bytes) {
  float my_float = * ((float * )(bytes)); // from array to float
  return my_float;
}

void sw2(uint16_t * pos1, uint16_t * vel1) {
  uint16_t i, k;

  dxl_set_txpacket_id(BROADCAST_ID);
  dxl_set_txpacket_instruction(INST_SYNC_WRITE);
  dxl_set_txpacket_parameter(0, 30);
  dxl_set_txpacket_parameter(1, 4);
  for (i = 0; i < 12; i++) //need to change
  {
    k = * pos1;
    k = (uint16_t)(k + a.motor[i]); //allen
    dxl_set_txpacket_parameter(2 + 5 * i, i + 1);
    dxl_set_txpacket_parameter(2 + 5 * i + 1, * pos1 & 0xff);
    dxl_set_txpacket_parameter(2 + 5 * i + 2, ( * pos1 >> 8) & 0xff);
    //ALOGE("motor [%d]=%d, val = %d \n",i,a.motor[i],k);
    dxl_set_txpacket_parameter(2 + 5 * i + 3, * vel1 & 0xff);
    dxl_set_txpacket_parameter(2 + 5 * i + 4, ( * vel1 >> 8) & 0xff);
    vel1++, pos1++;
  }

  dxl_set_txpacket_length((4 + 1) * 20 + 4);
  if (dx_set_baud_230400())
    dxl_txrx_packet();
  usleep(5000);
}

void sw3(uint16_t * pos1, uint16_t * vel1) {
  uint16_t i, k;

  dxl_set_txpacket_id(BROADCAST_ID);
  dxl_set_txpacket_instruction(INST_SYNC_WRITE);
  dxl_set_txpacket_parameter(0, 30);
  dxl_set_txpacket_parameter(1, 4);
  for (i = 0; i < 20; i++) //need to change
  {
    k = * pos1;
    k = (uint16_t)(k + a.motor[i]);
    dxl_set_txpacket_parameter(2 + 5 * i, i + 1);
    dxl_set_txpacket_parameter(2 + 5 * i + 1, k & 0xff);
    dxl_set_txpacket_parameter(2 + 5 * i + 2, (k >> 8) & 0xff);
    //ALOGE("motor [%d]=%d, val = %d \n",i,a.motor[i],k);
    dxl_set_txpacket_parameter(2 + 5 * i + 3, * vel1 & 0xff);
    dxl_set_txpacket_parameter(2 + 5 * i + 4, ( * vel1 >> 8) & 0xff);
    vel1++, pos1++;
  }

  dxl_set_txpacket_length((4 + 1) * 20 + 4);
  if (dx_set_baud_230400())
    dxl_txrx_packet();
  usleep(5000);
}
/*
   void ik(double *ptr,double x,double y,double z,double phi,double sig,double dip)
   {
   double l1 = 95;     // previous 75
   double l2 = 95;
   double l3 = 47.30;
   z = (289-dip)-38-z;
   x *= -1;
   double t1 = atan2(y,z);
   double t5 = -t1;

   z = z + (sqrt((z*z)+(y*y))-(z)-64);

   double x1 = x-l3*cos((phi*pi)/180);
   double z1 = z-l3*sin((phi*pi)/180);

   double z2 =  -(z1)/sqrt((x1*x1)+(z1*z1));
   double x2 =  -(x1)/sqrt((x1*x1)+(z1*z1));

   double t2 = (atan2(z2,x2)+ sig*acos(-((x1*x1)+(z1*z1)+(l1*l1)-(l2*l2))/((2*l1)*(sqrt((x1*x1)+(z1*z1))))));

   double z3 = (z1-l1*sin(t2))/l2;
   double x3 = (x1-l1*cos(t2))/l2;

   double t3 = fmod(atan2(z3,x3),(2*pi))-t2;
   double t4 =((phi*(pi/180))-(t2+t3));

 *ptr = t1;
 *(++ptr) = t2-(phi*(pi/180));
 *(++ptr) = t3;
 *(++ptr) = t4;
 *(++ptr) = t5;
 }
 */

void getelement(double * ptr, double * element, int no) {
  * element = * (ptr + no);
}

void setelement(double * ptr, double element, int no) {
  *(ptr + no) = element;
}

void motor(uint16_t * pos, uint16_t * vel, double * tl, double * tr) {
  float diff = 1.5708;
  int i;
  double temp, temp1;
  getelement(tr, & temp, 0);
  setelement(tr, 7 * temp, 0);
  setelement(tr, 7 * temp, 4);
  getelement(tl, & temp, 0);
  setelement(tl, 7 * temp, 0);
  setelement(tl, 7 * temp, 4);
  for (i = 0; i < 10; i++) {
    if (i % 2 == 0) {
      getelement(tl, & temp, i / 2);
      //setelement(tl,direction_left[i/2]*temp,i/2);
      * pos = (uint16_t)((direction_left[i / 2] * temp + pi) * converttopos);
    } else {
      getelement(tr, & temp, i / 2);
      //setelement(tr,direction_right[i/2]*temp,i/2);
      * pos = (uint16_t)((direction_right[i / 2] * temp + pi) * converttopos);
    }
    * vel = 512;
    vel++;
    pos++;
  }
}


float pmbattery() {
  LUCIHelper * pm_luciHelper;
  int motor_error = 0;
  float avg_batt = 0.0, value = 0.0;
  char buffer[50];
  for (int h = 0; h < 5; h++) {
    avg_batt = avg_batt + read_motor_voltage(motor_error, & nino_value);
  }
  avg_batt = (avg_batt / 5.0) + 5.0;
  ALOGE("											");
  ALOGE("											");
  ALOGE("V:Current Battery Value %f with reference of %d", avg_batt, 135);
  ALOGE("											");
  ALOGE("											");

  //ALOGE("average voltage=%f",avg_batt);
  //ALOGE("motor error=%d",motor_error);
  if (intensional_fall == false) {
    /*
    		if(avg_batt<0)
    		{
    			sprintf(buffer, "Error in %dth motor reading, please reboot", (int)(-1*avg_batt));
    			pm_luciHelper->writeRemoteMessage(LUCI_MESSAGEBOX_BOT,buffer);
    			sleep(1);
    			if(cloud_response == 0)
    				system( "LMPapp play /data/i_can_not_detect.mp3");
    			sleep(2);
    			
    		}
    */
    if (avg_batt > 0 && avg_batt < 135) {
      ALOGE("LOW VOLTAGE DETECTED");
      system("LMPapp play /data/battery.mp3");
      intensional_fall = true;
      Imu_status == 0;
      system("LUCI_local 245 Walkstop");
      sleep(5);
      Neutral();
      a.Movement1("/data/Fall_Safe.bin");
      sleep(5);
      system("reboot");

    }
    /*
    		else if(motor_error)
    		{
    			pm_luciHelper->writeRemoteMessage(LUCI_MESSAGEBOX_BOT,"Error in the motor, please reboot");
    			sleep(1);
    			if(cloud_response == 0)
    				//system( "LMPapp play /data/i_have_an_error.mp3");
    			ALOGE("error in motor");
    			
    		}
    */
    else {
      value = avg_batt + 3;
    }
  }

  delete pm_luciHelper;
  return value;
}

uint8_t walkcheck = 0;

void MotorData(float TL[5], float TR[5], uint16_t * POS) {
  int i;
  float T1[12] = {
    TL[4] + PI + OFFSET_ROLL,
    -TR[4] + PI - OFFSET_ROLL,
    -TL[3] + PI,
    TR[3] + PI,
    TL[2] + PI + (4 * PI / 180),
    -TR[2] + PI - (4 * PI / 180),
    +TL[1] + PI,
    -TR[1] + PI, //changed flipped signs
    +TL[0] + PI + OFFSET_ROLL,
    TR[0] + PI - OFFSET_ROLL,
    PI,
    PI
  };
  for (i = 0; i < 12; i++)
    *
    (POS + i) = (uint16_t)(T1[i] * 11.3777 * 180 / PI);

}

bool pmbattery_no_action() {
  ALOGE("pmbattery_no_action");
  LUCIHelper * pm_luciHelper;
  int motor_error = 0;
  float avg_batt = 0.0;
  bool value = false;
  char buffer[50];
  for (int h = 0; h < 5; h++) {
    avg_batt = avg_batt + read_motor_voltage(motor_error, & nino_value);
  }
  avg_batt = (avg_batt / 5.0) + 5.0;
  ALOGE("											");
  ALOGE("											");
  ALOGE("average voltage=%f and battery_critical_voltage to be gained is %d ", avg_batt, 120);
  ALOGE("											");
  ALOGE("											");
  //ALOGE("motor error=%d",motor_error);

  if (avg_batt > 0 && avg_batt < 135) {
    ALOGE("#####################		LOW VOLTAGE DETECTED		##################");
    value = false;
    sprintf(buffer, "Error in %dth motor reading, please check wire", (int)(-1 * avg_batt));
    Imu_status == 0;
  } else {
    ALOGE("@@@@@@@@@@@@@@@@@@@@@@@		ENOUGH VOLTAGE GAINED		@@@@@@@@@@@@@@@@@@@@@@@@");
    value = true;
  }

  sleep(5);
  delete pm_luciHelper;
  return value;
}

void AIK(float x, float y, float z, float phi, float sig, float DIP, float T[5]) {
  float x1, x2, x3, z1, z2, z3;
  z = (l0 + l1 + l2 + l3 + l4 - DIP) - l4 - z;
  T[0] = atan2(y, z);
  T[4] = -T[0];

  z = z + (sqrt(z * z + y * y) - z - l0);
  x1 = x - l3 * cos(phi);
  z1 = z - l3 * sin(phi);
  z2 = -(z1) / sqrt(x1 * x1 + z1 * z1);
  x2 = -(x1) / sqrt(x1 * x1 + z1 * z1);

  T[1] = atan2(z2, x2) + sig * acos(-((x1 * x1) + (z1 * z1) + (l1 * l1) - (l2 * l2)) / ((2 * l1) * (sqrt((x1 * x1) + (z1 * z1)))));

  z3 = (z1 - l1 * sin(T[1])) / l2;
  x3 = (x1 - l1 * cos(T[1])) / l2;

  T[2] = fmod(atan2(z3, x3), (2 * PI)) - T[1];

  T[3] = (phi) - (T[1] + T[2]);

  T[1] = T[1] - (PI / 2);
}

float mapfn(float x, float in_min, float in_max, float out_min, float out_max) {
  return (((x - in_min) * (out_max - out_min)) / (in_max - in_min) + out_min);
}

void osc(float Ti, float timestep, float r, float * A_move, float * del_move, float * A_bal, float * del_bal, float * bal_offset, float * trajX, float * trajY, float * trajZ, float * trajX2, float * trajY2, float * trajZ2) {
  float osc_bal[3], osc_move[3], osc_bal2[3], osc_move2[3];

  float w_bal = 2 * PI / Ti;
  float w_move = 2 * PI / Ti;
  float t;
  int tt = 0;

  for (t = 0; t < Ti; t = t + timestep) {
    if ((t >= 0) && (t < r * (Ti / 4))) {
      osc_move[0] = * (A_move + 0) * sin(w_move * 0 + * (del_move + 0));
      osc_move[1] = * (A_move + 1) * sin(w_move * 0 + * (del_move + 1));
      osc_move[2] = * (A_move + 2) * sin(w_move * 0 + * (del_move + 2));

      osc_move2[0] = * (A_move + 0) * sin(w_move * 0 + * (del_move + 0) + PI);
      osc_move2[1] = * (A_move + 1) * sin(w_move * 0 + * (del_move + 1) + PI);
      osc_move2[2] = * (A_move + 2) * sin(w_move * 0 + * (del_move + 2) + PI);
    } else if ((t >= r * (Ti / 4)) && (t < (Ti / 2) - (r * Ti / 4))) {
      osc_move[0] = * (A_move + 0) * sin(w_move * mapfn(t, r * (Ti / 4), (Ti / 2) - (r * Ti / 4), 0, Ti / 2) + * (del_move + 0));
      osc_move[1] = * (A_move + 1) * sin(w_move * mapfn(t, r * (Ti / 4), (Ti / 2) - (r * Ti / 4), 0, Ti / 2) + * (del_move + 1));
      osc_move[2] = * (A_move + 2) * sin(w_move * mapfn(t, r * (Ti / 4), (Ti / 2) - (r * Ti / 4), 0, Ti / 2) + * (del_move + 2));

      osc_move2[0] = * (A_move + 0) * sin(w_move * mapfn(t, r * (Ti / 4), (Ti / 2) - (r * Ti / 4), 0, Ti / 2) + * (del_move + 0) + PI);
      osc_move2[1] = * (A_move + 1) * sin(w_move * mapfn(t, r * (Ti / 4), (Ti / 2) - (r * Ti / 4), 0, Ti / 2) + * (del_move + 1) + PI);
      osc_move2[2] = * (A_move + 2) * sin(w_move * mapfn(t, r * (Ti / 4), (Ti / 2) - (r * Ti / 4), 0, Ti / 2) + * (del_move + 2) + PI);
    } else if ((t >= ((Ti / 2) - (r * Ti / 4))) && (t < ((Ti / 2) + (r * Ti / 4)))) {
      osc_move[0] = * (A_move + 0) * sin(w_move * Ti / 2 + * (del_move + 0));
      osc_move[1] = * (A_move + 1) * sin(w_move * Ti / 2 + * (del_move + 1));
      osc_move[2] = * (A_move + 2) * sin(w_move * Ti / 2 + * (del_move + 2));

      osc_move2[0] = * (A_move + 0) * sin(w_move * Ti / 2 + * (del_move + 0) + PI);
      osc_move2[1] = * (A_move + 1) * sin(w_move * Ti / 2 + * (del_move + 1) + PI);
      osc_move2[2] = * (A_move + 2) * sin(w_move * Ti / 2 + * (del_move + 2) + PI);
    } else if ((t >= ((Ti / 2) + (r * Ti / 4))) && (t < (Ti - (r * Ti / 4)))) {
      osc_move[0] = * (A_move + 0) * sin(w_move * mapfn(t, ((Ti / 2) + (r * Ti / 4)), (Ti - (r * Ti / 4)), Ti / 2, Ti) + * (del_move + 0));
      osc_move[1] = * (A_move + 1) * sin(w_move * mapfn(t, ((Ti / 2) + (r * Ti / 4)), (Ti - (r * Ti / 4)), Ti / 2, Ti) + * (del_move + 1));
      osc_move[2] = * (A_move + 2) * sin(w_move * mapfn(t, ((Ti / 2) + (r * Ti / 4)), (Ti - (r * Ti / 4)), Ti / 2, Ti) + * (del_move + 2));

      osc_move2[0] = * (A_move + 0) * sin(w_move * mapfn(t, ((Ti / 2) + (r * Ti / 4)), (Ti - (r * Ti / 4)), Ti / 2, Ti) + * (del_move + 0) + PI);
      osc_move2[1] = * (A_move + 1) * sin(w_move * mapfn(t, ((Ti / 2) + (r * Ti / 4)), (Ti - (r * Ti / 4)), Ti / 2, Ti) + * (del_move + 1) + PI);
      osc_move2[2] = * (A_move + 2) * sin(w_move * mapfn(t, ((Ti / 2) + (r * Ti / 4)), (Ti - (r * Ti / 4)), Ti / 2, Ti) + * (del_move + 2) + PI);
    } else {
      osc_move[0] = * (A_move + 0) * sin(w_move * Ti + * (del_move + 0));
      osc_move[1] = * (A_move + 1) * sin(w_move * Ti + * (del_move + 1));
      osc_move[2] = * (A_move + 2) * sin(w_move * Ti + * (del_move + 2));

      osc_move2[0] = * (A_move + 0) * sin(w_move * Ti + * (del_move + 0) + PI);
      osc_move2[1] = * (A_move + 1) * sin(w_move * Ti + * (del_move + 1) + PI);
      osc_move2[2] = * (A_move + 2) * sin(w_move * Ti + * (del_move + 2) + PI);
    }

    osc_bal[0] = * (A_bal + 0) * sin(w_bal * t + * (del_bal + 0)) + * (bal_offset + 0);
    osc_bal[1] = * (A_bal + 1) * sin(w_bal * t + * (del_bal + 1)) + * (bal_offset + 1);
    osc_bal[2] = * (A_bal + 2) * sin(w_bal * t + * (del_bal + 2)) + * (bal_offset + 2);

    osc_bal2[0] = * (A_bal + 0) * sin(w_bal * t + * (del_bal + 0) + PI) + * (bal_offset + 0);
    osc_bal2[1] = * (A_bal + 1) * sin(w_bal * t + * (del_bal + 1) + PI) + * (bal_offset + 1);
    osc_bal2[2] = * (A_bal + 2) * sin(w_bal * t + * (del_bal + 2) + PI) + * (bal_offset + 2);

    if (osc_move[2] < 0)
      osc_move[2] = 0;
    if (osc_move2[2] < 0)
      osc_move2[2] = 0;

    float aa = 0;
    *(trajX + tt) = (osc_move[0] + osc_bal[0]);
    *(trajY + tt) = (osc_move[1] + osc_bal[1]);
    *(trajZ + tt) = (osc_move[2] + osc_bal[2]);

    *(trajX2 + tt) = (osc_move2[0] + osc_bal2[0]);
    *(trajY2 + tt) = (osc_move2[1] + osc_bal2[1]);
    *(trajZ2 + tt) = * (osc_move2 + 2) + * (osc_bal2 + 2);
    tt++;
  }
}

float PIDcal(float setpoint, float actual_position, int value) {
  static float pre_error1 = 0;
  static float integral1 = 0;
  float error1;
  float derivative1;
  float output1;
  if (value == 1) {
    //Caculate P,I,D
    error1 = setpoint - actual_position;
    printf("position: %f", actual_position);

    //In case of error too small then stop integration
    if (abs(error1) > 0.01) {
      integral1 = integral1 + error1 * 0.01;
    }

    derivative1 = (error1 - pre_error1) / 0.01;
    output1 = Kp * error1 + Ki * integral1 + Kd * derivative1;

    //Saturation Filter
    /*if(output > MAX)
      {
      output = MAX;
      } 
      else if(output < MIN)
      {
      output = MIN;
      }*/

    //Update error
    pre_error1 = error1;
  }
  return output1;
}

float PIDcal2(float setpoint, float actual_position, int value) {
  static float pre_error2 = 0;
  static float integral2 = 0;
  float error2;
  float derivative2;
  float output2;
  if (value == 1) {
    //Caculate P,I,D
    error2 = setpoint - actual_position;
    printf("position: %f", actual_position);

    //In case of error too small then stop integration
    if (abs(error2) > 0.01) {
      integral2 = integral2 + error2 * 0.01;
    }

    derivative2 = (error2 - pre_error2) / 0.01;
    output2 = Kp * error2 + Ki * integral2 + Kd * derivative2;

    //Saturation Filter
    /*if(output > MAX)
      {
      output = MAX;
      } 
      else if(output < MIN)
      {
      output = MIN;
      }*/

    //Update error
    pre_error2 = error2;
  }
  return output2;
}

void Neutral(void) {
  #ifdef NINOV3
  //position=neutral;
  ALOGE("\nNino Neutral executed\n");
  uint16_t motorpos[20] = {
    2048,
    2048,
    1991,
    2103,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    820,
    204,
    820,
    204,
    512,
    512,
    512,
    512
  };
  uint16_t velocityn[20];

  for (int ij = 0; ij < 20; ij++)
    *
    (velocityn + ij) = 30;
  sw3(motorpos, velocityn);
  usleep(1000000);

  #else
  ALOGE("\nNina Neutral executed\n");
  uint16_t motorpos[11] = {
    2162,
    1934,
    2162,
    1934,
    2162,
    1934,
    2162,
    1934,
    2048,
    2048,
    2068
  };
  uint16_t velocityn[11];

  for (int ij = 0; ij < 11; ij++)
    *
    (velocityn + ij) = 60;
  sw3(motorpos, velocityn);
  usleep(1000000);
  #endif

}

void nina_namastes(void) {
  
  ALOGE("\n nina_namastes\n");
  uint16_t motorpos[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048
  };
  uint16_t velocityn[11];

  for (int ij = 0; ij < 12; ij++)
    *
    (velocityn + ij) = 60;

  sw3(motorpos, velocityn);
  usleep(500000);

  uint16_t motorpos1[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    1700,
    2380,
    2048,
    2048,
    2048
  };

  sw3(motorpos1, velocityn);
  usleep(1500000);

  uint16_t motorpos2[11] = {
    2400,
    1696,
    1247,
    1133,
    1247,
    2833,
    2153,
    2040,
    2833,
    1247,
    2040
  };
  system("LMPapp play /data/nina_namaste.mp3");

  sw3(motorpos2, velocityn);
  usleep(1500000);

  uint16_t motorpos3[11] = {
    2200,
    1896,
    1247,
    1133,
    1247,
    2833,
    2153,
    2040,
    2833,
    1247,
    2266

  };

  sw3(motorpos3, velocityn);
  usleep(500000);

  uint16_t motorpos4[11] = {
    2400,
    1696,
    1247,
    1133,
    1247,
    2833,
    2153,
    2040,
    2833,
    1247,
    2040
  };

  sw3(motorpos4, velocityn);
  usleep(1500000);

  uint16_t motorpos5[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    1700,
    2380,
    2048,
    2048,
    2048
  };

  sw3(motorpos5, velocityn);
  usleep(1500000);

  uint16_t motorpos6[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048
  };

  sw3(motorpos6, velocityn);
  usleep(1500000);
}


void nina_namastes_1(void) {
  
  ALOGE("\n nina_namastes\n");
  uint16_t motorpos[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048
  };
  uint16_t velocityn[11];

  for (int ij = 0; ij < 12; ij++)
    *
    (velocityn + ij) = 60;

  sw3(motorpos, velocityn);
  usleep(500000);

  uint16_t motorpos1[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    1600,
    2480,
    2048,
    2048,
    2048
  };

  sw3(motorpos1, velocityn);
  usleep(1500000);

  uint16_t motorpos2[11] = {
    2300,
    1496,
    1247,
    1133,
    1247,
    1850,
    2153,
    2250,
    2833,
    1247,
    2040
  };
  system("LMPapp play /data/nina_namaste.mp3");

  sw3(motorpos2, velocityn);
  usleep(1500000);

  uint16_t motorpos3[11] = {
    2150,
    1946,
    1247,
    1133,
    1247,
    2833,
    2153,
    2040,
    2833,
    1247,
    2266

  };

  sw3(motorpos3, velocityn);
  usleep(500000);

  uint16_t motorpos4[11] = {
    2300,
    1796,
    1247,
    1133,
    1247,
    2833,
    1850,
    2250,
    2833,
    1247,
    2040
  };

  sw3(motorpos4, velocityn);
  usleep(1500000);

  uint16_t motorpos5[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    1700,
    2380,
    2048,
    2048,
    2048
  };

  sw3(motorpos5, velocityn);
  usleep(1500000);

  uint16_t motorpos6[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048
  };

  sw3(motorpos6, velocityn);
  usleep(1500000);
}

void nina_hello(void) {

  uint16_t motorpos[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048
  };
  uint16_t velocityn[11] = {
    60,
    60,
    60,
    60,
    60,
    60,
    60,
    60,
    60,
    60,
    60
  };

  sw3(motorpos, velocityn);
  usleep(1000000);

  uint16_t motorpos1[11] = {
    2048,
    2048,
    1020,
    2048,
    1926,
    2048,
    1246,
    2048,
    3059,
    2048,
    2048
  };
  system("LMPapp play /data/nina_hello_there.mp3");

  sw3(motorpos1, velocityn);
  usleep(1000000);

  uint16_t motorpos2[11] = {
    2048,
    2048,
    3160,
    2048,
    1926,
    2048,
    1246,
    2048,
    3059,
    2048,
    2048
  };

  sw3(motorpos2, velocityn);
  usleep(800000);

  uint16_t motorpos3[11] = {
    2048,
    2048,
    1020,
    2048,
    1926,
    2048,
    1246,
    2048,
    3059,
    2048,
    2048
  };

  sw3(motorpos3, velocityn);
  usleep(800000);

  uint16_t motorpos4[11] = {
    2048,
    2048,
    3160,
    2048,
    1926,
    2048,
    1246,
    2048,
    3059,
    2048,
    2048
  };

  sw3(motorpos4, velocityn);
  usleep(800000);

  uint16_t motorpos7[11] = {
    2048,
    2048,
    1020,
    2048,
    1926,
    2048,
    1246,
    2048,
    3059,
    2048,
    2048
  };

  sw3(motorpos7, velocityn);
  usleep(1200000);

  uint16_t motorpos5[11] = {
    2048,
    2048,
    3160,
    2048,
    1926,
    2048,
    1246,
    2048,
    3059,
    2048,
    2048
  };

  sw3(motorpos5, velocityn);
  usleep(2000000);

  uint16_t motorpos6[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048
  };

  sw3(motorpos6, velocityn);
  usleep(2000000);
}
void nina_point_right(void) {
  uint16_t motorpos[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048
  };
  uint16_t velocityn[11];

  for (int ij = 0; ij < 11; ij++)
    *
    (velocityn + ij) = 60;
  sw3(motorpos, velocityn);
  usleep(1000000);

  uint16_t motorpos1[11] = {
    2048,
    2048,
    2048,
    2048,
    2833,
    2048,
    1020,
    2048,
    2048,
    2048,
    2048
  };

  sw3(motorpos1, velocityn);
  usleep(3000000);

  uint16_t motorpos2[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048
  };

  sw3(motorpos2, velocityn);
  usleep(1000000);
}
void nina_point_left(void) {
  uint16_t motorpos[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048
  };
  uint16_t velocityn[11];

  for (int ij = 0; ij < 11; ij++)
    *
    (velocityn + ij) = 60;
  sw3(motorpos, velocityn);
  usleep(1000000);

  uint16_t motorpos1[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    3059,
    2048,
    1020,
    2048
  };

  sw3(motorpos1, velocityn);
  usleep(3000000);

  uint16_t motorpos2[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048
  };

  sw3(motorpos2, velocityn);
  usleep(1000000);
}
void nina_relax(void) {
  uint16_t motorpos[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048
  };
  uint16_t velocityn[11];

  for (int ij = 0; ij < 11; ij++)
    *
    (velocityn + ij) = 60;
  sw3(motorpos, velocityn);
  usleep(1000000);

  uint16_t motorpos1[11] = {
    2048,
    2048,
    1586,
    1586,
    2048,
    2048,
    2048,
    2048,
    1813,
    2153,
    2048
  };
  uint16_t velocityn1[11];

  for (int ij = 0; ij < 11; ij++)
    *
    (velocityn1 + ij) = 60;
  sw3(motorpos1, velocityn1);
  usleep(1000000);

  uint16_t motorpos2[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048
  };
  uint16_t velocityn2[11];

  for (int ij = 0; ij < 11; ij++)
    *
    (velocityn2 + ij) = 60;
  sw3(motorpos2, velocityn2);
  usleep(1000000);

}
void nina_head_node(void) {

  uint16_t motorpos[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048
  };
  uint16_t velocityn[11];

  for (int ij = 0; ij < 11; ij++)
    *
    (velocityn + ij) = 60;
  sw3(motorpos, velocityn);
  usleep(1000000);
  uint16_t motorpos1[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2153
  };

  sw3(motorpos1, velocityn);
  usleep(500000);
  uint16_t motorpos2[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    1926
  };

  sw3(motorpos2, velocityn);
  usleep(500000);
  uint16_t motorpos3[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2153
  };

  sw3(motorpos3, velocityn);
  usleep(500000);

  uint16_t motorpos4[11] = {
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048
  };

  sw3(motorpos4, velocityn);
  usleep(1000000);
}

// Mapping function to call nina functions based on bot_position enum values
void execute_nina_action(bot_position pos) {
  switch(pos) {
    case neutral:
      // Neutral() already has nina section, so it will execute nina code when NINOV3 is not defined
      Neutral();
      break;
    case sit:
      // Commented out existing code - now using nina function
      // Original sit action code would go here
      nina_relax();
      break;
    case sitbum:
      // Commented out existing code - now using nina function
      // Original sitbum action code would go here
      nina_namastes();
      break;
    case fsleep:
      // Commented out existing code - now using nina function
      // Original fsleep action code would go here
      nina_relax();
      break;
    case bsleep:
      // Commented out existing code - now using nina function
      // Original bsleep action code would go here
      nina_relax();
      break;
    case fsit:
      // Commented out existing code - now using nina function
      // Original fsit action code would go here
      nina_namastes_1();
      break;
    case walka:
      // Commented out existing code - now using nina function
      // Original walka action code would go here
      nina_point_right();
      break;
    case walkb:
      // Commented out existing code - now using nina function
      // Original walkb action code would go here
      nina_point_left();
      break;
    case walkstop:
      // Commented out existing code - now using nina function
      // Original walkstop action code would go here
      Neutral();
      break;
    case kick:
      // Commented out existing code - now using nina function
      // Original kick action code would go here
      nina_hello();
      break;
    default:
      Neutral();
      break;
  }
}

int walkfn(int steps, float Ti, float timestep, float r, float DIP, float A_move[3], float del_move[3], float A_bal[3], float del_bal[3], float bal_offset[3]) {
  int i, j, k, ij;
  int nsample = (int)(Ti / timestep);
  float trajX[nsample], trajY[nsample], trajZ[nsample], trajX2[nsample], trajY2[nsample], trajZ2[nsample];
  osc(Ti, timestep, r, A_move, del_move, A_bal, del_bal, bal_offset, trajX, trajY, trajZ, trajX2, trajY2, trajZ2);
  WALKA=1;
  sleep(1);
  Neutral();
  for (ij = 0; ij < 12; ij++)
    *
    (velocity + ij) = 512; //512

  for (ij = 0; ij < 20; ij++)
    *
    (velocity1 + ij) = 512; //512

  // Dynamixel Initialize //

  if (dxl_initialize() == 0) {
    ALOGE("Failed to open USB2Dynamixel!\n");
    return 0;
  } else
    ALOGE("Succeed to open USB2Dynamixel!\n");
  motion = 1;

  //DIP for walk

  int dipIterations = (int)(Ti / timestep);
  ALOGE("####################################################nNsample %d", nsample);
  ALOGE("####################################################dipIterations %d", dipIterations);
  float dipa = 0;

  for (i = 0; i < dipIterations; i++) {
    //ALOGE("TAG DIP %d", dipIterations);
    if (bot_fall || bot_fall_det) {
      ALOGE("bot fall");
      motion = 0;
    }
    dipa = DIP * i / dipIterations;
    AIK(0, 0, 0, PI / 2, 1, dipa, TL);
    AIK(0, 0, 0, PI / 2, 1, dipa, TR);
    MotorData(TL, TR, motorPositions);
   // ALOGE("####################################################inside dipIteration %d", i);
    sw2(motorPositions, velocity);
    usleep(10000); //10000
  }

  // Adding boffset

  for (i = 0; i < nsample; i++) {

    //ALOGE("TAG boffset %d", nsample);
    if (bot_fall || bot_fall_det) {
      ALOGE("bot fall");
      motion = 0;
      break;
    }

    AIK(0, 0, 0, PI / 2, 1, DIP, TL);
    AIK(0, 0, 0, PI / 2, 1, DIP, TR);
    MotorData(TL, TR, motorPositions);
    motorPositions[6] = motorPositions[6] - (i * (BOFF / ((float) nsample))); //sign change
    motorPositions[7] = motorPositions[7] + (i * (BOFF / ((float) nsample)));
    sw2(motorPositions, velocity);
    //ALOGE("####################################################inside boffset %d", i);
    usleep(10000); //10000
  }
  //sleep(2);

  //First step

  start_time = myclock1();

  for (k = 0; k < 1; k++) {
    last_walk1 = 0;
    if (bot_fall || bot_fall_det) {
      ALOGE("bot fall");
      motion = 0;
      break;
    }
    float errorIMU = 0;
    start_time = myclock1();

    while ((myclock1() - start_time) < (Ti * 1000)) {
      elapsed_time = myclock1() - start_time;
      i = (int)((nsample * elapsed_time) / (Ti * 1000));
      AIK(0, 0.5 * trajY[i], 0.75 * trajZ[i], PI / 2, 1, DIP, TL);
      AIK(0, 0.5 * trajY2[i], 0.75 * trajZ2[i], PI / 2, 1, DIP, TR);
      MotorData(TL, TR, motorPositions1);
      motorPositions1[6] = motorPositions1[6] - (BOFF);
      motorPositions1[7] = motorPositions1[7] + (BOFF);
      motorPositions1[10] = 2047;
      motorPositions1[11] = 2047;
      motorPositions1[12] = 818 + 5 * sinf((i * (2 * PI) / nsample) + PI) * 3.413;
      motorPositions1[13] = 205 + 5 * sinf((i * (2 * PI) / nsample) + PI) * 3.413;
      motorPositions1[14] = 818;
      motorPositions1[15] = 205;
      motorPositions1[16] = 512;
      motorPositions1[17] = 512;
      motorPositions1[18] = 512;
      motorPositions1[19] = 512;

      for (ij = 0; ij < 20; ij++)
        *(velocity1 + ij) = 200;
      sw2(motorPositions1, velocity1);

    }
    ALOGE("CYCLE STOP\n");
  }

  for (k = 0; walk_stop != 0; k++) {
    last_walk1 = 0;
    if (bot_fall || bot_fall_det) {
      ALOGE("bot fall");
      motion = 0;
      break;
    }
    float errorIMU = 0;
    start_time = myclock1();
    while ((myclock1() - start_time) < (Ti * 1000)) {
      elapsed_time = myclock1() - start_time;
      i = (int)((nsample * elapsed_time) / (Ti * 1000));
      //errorIMU = errorIMU*0.1 + 0.9*(gyr_angle[1]-init_pitch);
      //errorIMU = reftraj[i]-gyr_angle[1];
      //if(abs(errorIMU) < 3.0)
      //errorIMU = 0;
      //float pidvalue1 = -PIDcal2(init_pitch, gyr_angle[1], 1);
      //errorIMU = errorIMU*0.1 + 0.9*(gyr_angle[1]-10.0);
      //ALOGE("i = %d reftraj = %f , gyroangle= %f error = %f \n",i, reftraj[i],gyr_angle[1],errorIMU);
      bool RIGHT = 0;
      if (RIGHT == 1) {
        i = i + nsample / 2;
      }

      if (i > nsample)
        i = (i % nsample);

      AIK(trajX[i], trajY[i], trajZ[i], PI / 2, 1, DIP, TL);
      AIK(trajX2[i], trajY2[i], trajZ2[i], PI / 2, 1, DIP, TR);
      MotorData(TL, TR, motorPositions1);
      //ALOGE("PIDVALUE1 %f\n\n", pidvalue1 * 11.377);
      motorPositions1[6] = motorPositions1[6] - (BOFF);
      motorPositions1[7] = motorPositions1[7] + (BOFF);
      motorPositions1[10] = 2047 - (0) * (!RIGHT) * (uint16_t)(10.0 * sin((i * (2 * PI) / nsample) + PI) * 11.377);
      motorPositions1[11] = 2047 - (0) * (RIGHT) * (uint16_t)(10.0 * sin((i * (2 * PI) / nsample) + PI) * 11.377);
      motorPositions1[12] = 818 + 5 * sinf((i * (2 * PI) / nsample) + PI) * 3.413;
      motorPositions1[13] = 205 + 5 * sinf((i * (2 * PI) / nsample) + PI) * 3.413;
      motorPositions1[14] = 818;
      motorPositions1[15] = 205;
      motorPositions1[16] = 512;
      motorPositions1[17] = 512;
      motorPositions1[18] = 512;
      motorPositions1[19] = 512;
      sw2(motorPositions1, velocity1);
    }
    ALOGE("CYCLE STOP\n");
  }

  for (i = 0; i < nsample / 2; i++) {
    if (bot_fall || bot_fall_det) {
      ALOGE("bot fall");
      motion = 0;
      break;
    }

    if (i < nsample / 4) {
      AIK(trajX[i], trajY[i], trajZ[i], PI / 2, 1, DIP, TL);
      AIK(trajX2[i], trajY2[i], trajZ2[i], PI / 2, 1, DIP, TR);
    } else {
      AIK(0, trajY[i], trajZ[i], PI / 2, 1, DIP, TL);
      AIK(0, trajY2[i], trajZ2[i], PI / 2, 1, DIP, TR);
    }
    MotorData(TL, TR, motorPositions);
    motorPositions[6] = motorPositions[6] - (BOFF);
    motorPositions[7] = motorPositions[7] + (BOFF);
    sw(motorPositions, velocity);
  }

  // Removing boffset

  for (i = nsample; i > 0; i--) {
    if (bot_fall || bot_fall_det) {
      ALOGE("bot fall");
      motion = 0;
      break;
    }
    AIK(0, 0, 0, PI / 2, 1, DIP, TL);
    AIK(0, 0, 0, PI / 2, 1, DIP, TR);
    MotorData(TL, TR, motorPositions);
    motorPositions[6] = motorPositions[6] - (i * (BOFF / ((float) nsample)));
    motorPositions[7] = motorPositions[7] + (i * (BOFF / ((float) nsample)));
    sw(motorPositions, velocity);
    usleep(10000);
  }

  //Back to Normal Position

  for (i = dipIterations; i > 0; i--) {
    if (bot_fall || bot_fall_det) {
      ALOGE("bot fall");
      motion = 0;
      break;
    }
    dipa = DIP * i / dipIterations;
    AIK(0, 0, 0, PI / 2, 1, dipa, TL);
    AIK(0, 0, 0, PI / 2, 1, dipa, TR);
    MotorData(TL, TR, motorPositions1);
    motorPositions1[10] = 2047;
    motorPositions1[11] = 2047;
    motorPositions1[12] = 818;
    motorPositions1[13] = 205;
    motorPositions1[14] = 818;
    motorPositions1[15] = 205;
    motorPositions1[16] = 512;
    motorPositions1[17] = 512;
    motorPositions1[18] = 512;
    motorPositions1[19] = 512;
    sw2(motorPositions1, velocity1);
    usleep(10000);
  }

  // Dynamixel Teriminate
  Neutral();
    
  ALOGE("bot stopped walking");
  return 0;
}

//////////////////////////////////// nino kick ///////////////////////////////////////////

////////////////////////////////////////////////////////////////////////////////////////

int walkfn_check(int steps, float Ti, float timestep, float r, float DIP, float A_move[3], float del_move[3], float A_bal[3], float del_bal[3], float bal_offset[3]) {
  int i, j, k, ij;
  int nsample = (int)(Ti / timestep);
  float trajX[nsample], trajY[nsample], trajZ[nsample], trajX2[nsample], trajY2[nsample], trajZ2[nsample];
  now = myclock1();
  osc(Ti, timestep, r, A_move, del_move, A_bal, del_bal, bal_offset, trajX, trajY, trajZ, trajX2, trajY2, trajZ2);
  last = myclock1();
  ALOGE("osc computation %d", last - now);
  sleep(1);
  for (ij = 0; ij < 12; ij++)
    *
    (velocity + ij) = 350;

  for (ij = 0; ij < 20; ij++)
    *
    (velocity1 + ij) = 350;

  // Dynamixel Initialize //

  if (dxl_initialize() == 0) {
    ALOGE("Failed to open USB2Dynamixel!\n");
    return 0;
  } else
    ALOGE("Succeed to open USB2Dynamixel!\n");
  motion = 1;
  //Replaced with function a.Movement1("/data/Neutral.bin");
  Neutral();
  //Neutral();

  //DIP for walk
  int dip1, dip2;
  int dipIterations = (int)(Ti / timestep);
  float dipa = 0;
  for (i = 0; i < dipIterations; i++) {
    if (bot_fall || bot_fall_det) {
      ALOGE("bot fall");
      motion = 0;
      break;
    }
    dip1 = (DIP - DipChange) * i / dipIterations;
    dip2 = (DIP + DipChange) * i / dipIterations;
    //dipa = DIP * i / dipIterations;
    AIK(0, 0, 0, PI / 2, 1, dip1, TL);
    AIK(0, 0, 0, PI / 2, 1, dip2, TR);
    MotorData(TL, TR, motorPositions);

    sw(motorPositions, velocity);
    usleep(10000);
  }

  // Adding boffset

  for (i = 0; i < nsample; i++) {
    if (bot_fall || bot_fall_det) {
      ALOGE("bot fall");
      motion = 0;
      break;
    }

    AIK(0, 0, 0, PI / 2, 1, DIP - DipChange, TL);
    AIK(0, 0, 0, PI / 2, 1, DIP + DipChange, TR);
    MotorData(TL, TR, motorPositions);
    motorPositions[6] = motorPositions[6] - (uint16_t)(i * (BOFF / ((float) nsample))); //sign change
    motorPositions[7] = motorPositions[7] + (uint16_t)(i * (BOFF / ((float) nsample)));
    sw(motorPositions, velocity);
    usleep(10000);
  }

  //   while(walk_stop!=0)
  //     sleep(1);  

  for (k = 0; walk_stop != 0; k++) {
    last_walk1 = 0;
    if (bot_fall || bot_fall_det) {
      ALOGE("bot fall");
      motion = 0;
      break;
    }
    float errorIMU = 0;
    start_time = myclock1();
    while ((myclock1() - start_time) < (Ti * 1000)) {
      elapsed_time = myclock1() - start_time;
      i = (int)((nsample * elapsed_time) / (Ti * 1000));
      float pidvalue1 = -PIDcal2(init_pitch, gyr_angle[1], 1);

      if (DIRECTION == 1) {
        i = i + nsample / 2;
      }

      if (i > nsample)
        i = (i % nsample);

      AIK(0, 0, 0, PI / 2, 1, DIP, TL);
      AIK(0, 0, 0, PI / 2, 1, DIP, TR); //change y direction and see
      MotorData(TL, TR, motorPositions1);
      ALOGE("PIDVALUE1 %f\n\n", pidvalue1);
      motorPositions1[6] = motorPositions1[6] - (uint16_t)(BOFF) + (1 * pidvalue1 * 11.377); // sign change
      motorPositions1[7] = motorPositions1[7] + (uint16_t)(BOFF) - (1 * pidvalue1 * 11.377);
      // if(i>=nsample/2){
      motorPositions1[10] = 2048; ///- (uint16_t)((DIRECTION)*(1)*MAGNITUDE*sin((i*(PI)/(nsample/2))+PI)*11.377);     // -1 for left        //-1 for right side +1 for left
      motorPositions1[11] = 2048; // -  (uint16_t)((!DIRECTION)*(1)*MAGNITUDE*sin((i*(PI)/(nsample/2))+PI)*11.377);    //  -1 forleft
      /* }else if(i<nsample/2){
			motorPositions1[10]= 2048- (uint16_t)((!DIRECTION)*(-1)*MAGNITUDE*sin((i*(PI)/(nsample/2))+PI)*11.377);     // -1 for left        //-1 for right side +1 for left
			motorPositions1[11]= 2048-  (uint16_t)((DIRECTION)*(-1)*MAGNITUDE*sin((i*(PI)/(nsample/2))+PI)*11.377);    //  -1 forleft
                        }
		       */
      if (DIRECTION) {
        motorPositions1[12] = 818; //+20*sin((i*(2*PI)/nsample)+PI)*3.413;
        motorPositions1[13] = 205; //+20*sin((i*(2*PI)/nsample)+PI)*3.413;
      } else {
        motorPositions1[12] = 818; //-20*sin((i*(2*PI)/nsample)+PI)*3.413;
        motorPositions1[13] = 205; //-20*sin((i*(2*PI)/nsample)+PI)*3.413;
      }
      motorPositions1[14] = 818;
      motorPositions1[15] = 205;
      motorPositions1[16] = 512;
      motorPositions1[17] = 512;
      motorPositions1[18] = 512;
      motorPositions1[19] = 512;
      sw2(motorPositions1, velocity1);
    }
    ALOGE("CYCLE STOP\n");
  }

  // Removing boffset

  for (i = nsample; i > 0; i--) {
    if (bot_fall || bot_fall_det) {
      ALOGE("bot fall");
      motion = 0;
      break;
    }
    AIK(0, 0, 0, PI / 2, 1, DIP - DipChange, TL);
    AIK(0, 0, 0, PI / 2, 1, DIP + DipChange, TR);
    MotorData(TL, TR, motorPositions);
    motorPositions[6] = motorPositions[6] - (uint16_t)(i * (BOFF / ((float) nsample)));
    motorPositions[7] = motorPositions[7] + (uint16_t)(i * (BOFF / ((float) nsample)));
    sw(motorPositions, velocity);
    usleep(10000);
  }

  //Back to Normal Position

  for (i = dipIterations; i > 0; i--) {
    if (bot_fall || bot_fall_det) {
      ALOGE("bot fall");
      motion = 0;
      break;
    }

    dip1 = (DIP - DipChange) * i / dipIterations;
    dip2 = (DIP + DipChange) * i / dipIterations;
    //dipa =  DIP *i/dipIterations ;
    AIK(0, 0, 0, PI / 2, 1, dip1, TL);
    AIK(0, 0, 0, PI / 2, 1, dip2, TR);
    MotorData(TL, TR, motorPositions1);
    motorPositions1[10] = 2048;
    motorPositions1[11] = 2048;
    motorPositions1[12] = 818;
    motorPositions1[13] = 205;
    motorPositions1[14] = 818;
    motorPositions1[15] = 205;
    motorPositions1[16] = 512;
    motorPositions1[17] = 512;
    motorPositions1[18] = 512;
    motorPositions1[19] = 512;
    sw2(motorPositions1, velocity1);
    usleep(10000);
  }

  // Dynamixel Teriminate
  //Replaced with function a.Movement1("/data/Neutral.bin");
  Neutral();
  //Neutral();

  ALOGE("bot stopped walking");
  return 0;
}

//////////////////////////////////// nino kick ///////////////////////////////////////////

int nino_kickfn(void)

{
  int i, j, k, ij;
  int nsample = 28;
  DIP = 25;
  //BOFF = 80;
  for (ij = 0; ij < 12; ij++)
    *
    (velocity + ij) = 512;

  for (ij = 0; ij < 20; ij++)
    *
    (velocity1 + ij) = 512;

  // Dynamixel Initialize //

  if (dxl_initialize() == 0) {
    ALOGE("Failed to open USB2Dynamixel!\n");
    return 0;
  } else
    ALOGE("Succeed to open USB2Dynamixel!\n");
  motion = 1;
  //Replaced with function a.Movement1("/data/Neutral.bin");
  Neutral();
  //Neutral();
  //DIP for walk

  int dipIterations = 28;
  float dipa = 0;
  for (i = 0; i < dipIterations; i++) {
    if (bot_fall || bot_fall_det) {
      ALOGE("bot fall");
      motion = 0;
      break;
    }
    dipa = DIP * i / dipIterations;
    AIK(0, 0, 0, PI / 2, 1, dipa, TL);
    AIK(0, 0, 0, PI / 2, 1, dipa, TR);
    MotorData(TL, TR, motorPositions);

    sw(motorPositions, velocity);
    usleep(10000);
  }

  // Adding boffset

  for (i = 0; i < nsample; i++) {
    if (bot_fall || bot_fall_det) {
      ALOGE("bot fall");
      motion = 0;
      break;
    }
    AIK(0, 0, 0, PI / 2, 1, DIP, TL);
    AIK(0, 0, 0, PI / 2, 1, DIP, TR);
    MotorData(TL, TR, motorPositions);
    motorPositions[6] = motorPositions[6] - (uint16_t)(i * (BOFF / ((float) nsample))); //sign change
    motorPositions[7] = motorPositions[7] + (uint16_t)(i * (BOFF / ((float) nsample)));
    sw(motorPositions, velocity);
    usleep(10000);
  }

  for (i = 0; i < nsample; i++) {
    if (bot_fall || bot_fall_det) {
      ALOGE("bot fall");
      motion = 0;
      break;
    }
    AIK(0, (-85 * i) / (2 * nsample), 0, PI / 2, 1, DIP, TL);
    AIK(0, (-75 * i) / (4 * nsample), 0, PI / 2, 1, DIP, TR);
    MotorData(TL, TR, motorPositions);
    motorPositions[6] = motorPositions[6] - (uint16_t)(BOFF); //sign change
    motorPositions[7] = motorPositions[7] + (uint16_t)(BOFF);
    sw(motorPositions, velocity);
    usleep(10000);
  }

  for (i = 0; i < nsample; i++) {
    if (bot_fall || bot_fall_det) {
      ALOGE("bot fall");
      motion = 0;
      break;
    }

    AIK(0, (-85) / (2), 0, PI / 2, 1, DIP, TL);
    AIK((-45 * i) / nsample, -85 / 4, (45 * i) / nsample, PI / 2, 1, DIP, TR);
    MotorData(TL, TR, motorPositions);
    motorPositions[6] = motorPositions[6] - (uint16_t)(BOFF); //sign change
    motorPositions[7] = motorPositions[7] + (uint16_t)(BOFF);
    sw(motorPositions, velocity);
    usleep(10000);
  }

  for (i = 0; i < nsample / 10; i++) {
    if (bot_fall || bot_fall_det) {
      ALOGE("bot fall");
      motion = 0;
      break;
    }

    AIK(0, (-85) / (2), 0, PI / 2, 1, DIP, TL);
    AIK(-45 + 70 * 10 * i / nsample, -85 / 4, 45, PI / 2, 1, DIP, TR);
    MotorData(TL, TR, motorPositions);
    motorPositions[6] = motorPositions[6] - (uint16_t)(BOFF); //sign change
    motorPositions[7] = motorPositions[7] + (uint16_t)(BOFF);
    sw(motorPositions, velocity);
    usleep(10000);
  }

  for (i = 0; i < nsample; i++) {
    if (bot_fall || bot_fall_det) {
      ALOGE("bot fall");
      motion = 0;
      break;
    }
    AIK(0, (-85) / (2), 0, PI / 2, 1, DIP, TL);
    AIK(25 - 25 * (i / nsample), -85 / 4, 45 - 45 * (i / nsample), PI / 2, 1, DIP, TR);
    MotorData(TL, TR, motorPositions);
    motorPositions[6] = motorPositions[6] - (uint16_t)(BOFF); //sign change
    motorPositions[7] = motorPositions[7] + (uint16_t)(BOFF);
    sw(motorPositions, velocity);
    usleep(10000);
  }

  for (i = 0; i < nsample; i++) {
    if (bot_fall || bot_fall_det) {
      ALOGE("bot fall");
      motion = 0;
      break;
    }
    AIK(0, (-85) / (2) + (85 * i / (nsample * 2)), 0, PI / 2, 1, DIP, TL);
    AIK(0, -85 / 4 + (85 * i / (nsample * 4)), 0, PI / 2, 1, DIP, TR);
    MotorData(TL, TR, motorPositions);
    motorPositions[6] = motorPositions[6] - (uint16_t)(BOFF); //sign change
    motorPositions[7] = motorPositions[7] + (uint16_t)(BOFF);
    sw(motorPositions, velocity);
    usleep(10000);
  }

  // Removing boffset

  for (i = nsample; i > 0; i--) {
    if (bot_fall || bot_fall_det) {
      ALOGE("bot fall");
      motion = 0;

      break;
    }
    AIK(0, 0, 0, PI / 2, 1, DIP, TL);
    AIK(0, 0, 0, PI / 2, 1, DIP, TR);
    MotorData(TL, TR, motorPositions);
    motorPositions[6] = motorPositions[6] - (uint16_t)(i * (BOFF / ((float) nsample)));
    motorPositions[7] = motorPositions[7] + (uint16_t)(i * (BOFF / ((float) nsample)));
    sw(motorPositions, velocity);
    usleep(10000);
  }

  //Back to Normal Position

  for (i = dipIterations; i > 0; i--) {
    if (bot_fall || bot_fall_det) {
      ALOGE("bot fall");
      motion = 0;
      break;
    }
    dipa = DIP * i / dipIterations;
    AIK(0, 0, 0, PI / 2, 1, dipa, TL);
    AIK(0, 0, 0, PI / 2, 1, dipa, TR);
    MotorData(TL, TR, motorPositions1);
    motorPositions1[10] = 2048;
    motorPositions1[11] = 2048;
    motorPositions1[12] = 818;
    motorPositions1[13] = 205;
    motorPositions1[14] = 818;
    motorPositions1[15] = 205;
    motorPositions1[16] = 512;
    motorPositions1[17] = 512;
    motorPositions1[18] = 512;
    motorPositions1[19] = 512;
    sw2(motorPositions1, velocity1);
    usleep(10000);
  }
  // Dynamixel Teriminate
  //Replaced with function a.Movement1("/data/Neutral.bin");
  Neutral();
  //Neutral();
  ALOGE("bot stopped walking");
  motion = 0;
  walk_stop = 1;
  dxl_terminate();
  action_state = bwalk_s;
  position = neutral;
  return 0;
}

/////////////////////////////////// nino kick //////////////////////////////////////////////

void set_torque_hand(uint8_t a) {
  int CommStatus;
  int i = 0;

  dxl_set_txpacket_id(BROADCAST_ID);
  dxl_set_txpacket_instruction(INST_SYNC_WRITE);
  dxl_set_txpacket_parameter(0, 24);
  dxl_set_txpacket_parameter(1, 1);
  for (i = 0; i < Hand; i++) {
    dxl_set_txpacket_parameter(2 + 2 * (i), i + 13); ///need to change 11
    dxl_set_txpacket_parameter(2 + 2 * (i) + 1, a);
  }
  dxl_set_txpacket_length((1 + 1) * Hand + 4);
  dxl_txrx_packet();
  CommStatus = dxl_get_result();
}

void set_toruqe_head(uint8_t a) {
  int CommStatus;
  int i = 0;
  dxl_set_txpacket_id(BROADCAST_ID);
  dxl_set_txpacket_instruction(INST_SYNC_WRITE);
  dxl_set_txpacket_parameter(0, 24);
  dxl_set_txpacket_parameter(1, 1);
  for (i = 0; i < 2; i++) {
    dxl_set_txpacket_parameter(2 + 2 * (i), i + 19); ///need to change 11
    dxl_set_txpacket_parameter(2 + 2 * (i) + 1, a);

  }
  dxl_set_txpacket_length((1 + 1) * 2 + 4);
  printf("//////////////////\n");

  dxl_txrx_packet();
  CommStatus = dxl_get_result();
}

///////////////////////////ninov3 -code /////////////////////////////////////////

void * Walk1(void * arg) {
  ALOGE("INSIDE WALK1*************************************************************************************************************");
  bool batter_status= windowBased_battery_check_voltage_walk();
  if(batter_status ==true)
    ALOGE("CHECKING FOR BATTERY BEFORE WALK is true");
  else
  {
    ALOGE("CHECKING FOR BATTERY BEFORE WALK is false");
  }
  
  if(batter_status==true){
  int check = 1;
  if (Power_status) {
    check = 1;
  }
  if (check == 1) {
    WALKA = 1;
    set_compliance_hand(32);
    usleep(10000);
    //a.getoffset();

    Imu_status = 9;
    int i, dip = 25, boffset = BOFF, side_off = 20;  

    A_bal[0] = 0;
    A_bal[1] = 10; //10
    A_bal[2] = 0;
    A_move[0] = 15;
    A_move[1] = 0;
    A_move[2] = 50;

    walkfn(15, (float) Ti, (float) timestep, (float) r, (float) DIP, (float * ) A_move, (float * ) del_move, (float * ) A_bal, (float * ) del_bal, (float * ) bal_offset);

    ALOGE("bot stopped walking outside");
    motion = 0;
    power = motoron;
    walk_stop = 1;
    WALKA = 0;
    if (bot_fall)
      ALOGE("bot stopped because it fell");
    ALOGE("Here6");
    dxl_terminate();
    action_state = bwalk_s;
    set_compliance_hand(32);
    usleep(10000);

    if (bot_fall) {
      ALOGE("WALKA CLEAR IN IMU THREAD");
      walkcheck = 1;
    } else {
      system("LUCI_local 303 MICON");
      usleep(750000);
    }

  }
  walk_stop = 1;
  motion = 0;
  position = neutral;
  }
  else{
    walk_stop = 1;
    motion = 0;
    position = neutral;
    #ifdef NINOV3
      ALOGE("NOT ENOUGH CHARGE");
      system("LMPapp play /data/ENOUGH_CHARGE.mp3");
    #endif
  }
  ALOGE("OUTSIDE WALK1*************************************************************************************************************");
  return 0;
}

void * Walkcheck(void * arg) {
  ALOGE("INSIDE WALKCHECK");
  int check = 1;

  if (Power_status) {
    check = 1;
  }
  if (check == 1) {

    system("LUCI_local 303 MICOFF");
    usleep(750000);
    WALKA = 1;

    set_compliance_hand(32);
    usleep(10000);
    //a.getoffset();
    int imu_value = Imu_status;

    int i, dip = 25, boffset = 100, side_off = 20;
    boffset = pitchoffa;
    for (i = 0; i < 10; i++) {
      init_pitch = init_pitch + gyr_angle[1];
      usleep(5000);
      ALOGE("i = %d, gyr_angle[1] =%f \n", i, gyr_angle[1]);
    }

    init_pitch = init_pitch / 10.0;
    ALOGE("init_pitch =%f \n", init_pitch);

    /*              A_bal[0] = 0;
                  A_bal[1] = 0 ; //10
                  A_bal[2] = 0;
                  A_move[0] = 15;
                  A_move[1] = 0 ;
                  A_move[2] = 35;
                  BOFF = pitchoffa*11.3777;   */
    init_pitch = pitchoffa;

    walkfn(15, (float) Ti, (float) timestep, (float) r, (float) DIP, (float * ) A_move, (float * ) del_move, (float * ) A_bal, (float * ) del_bal, (float * ) bal_offset);

    ALOGE("bot stopped walking");
    motion = 0;
    walk_stop = 1;
    WALKA = 0;
    if (bot_fall)
      ALOGE("bot stopped because it fell");
    ALOGE("Here6");
    dxl_terminate();
    action_state = bwalk_s;
    set_compliance_hand(32);
    usleep(10000);

    if (bot_fall) {
      ALOGE("WALKA CLEAR IN IMU THREAD");
      walkcheck = 1;
    } else {
      system("LUCI_local 303 MICON");
      usleep(750000);
    }

  }
  walk_stop = 1;
  motion = 0;
  position = neutral;
  return 0;
}

void * Kick(void * arg) {
  int check = 1;
  if (Power_status) {
    check = 1;
  }
  if (check == 1) {
    system("LUCI_local 303 MICOFF");
    usleep(750000);
    set_compliance_hand(32);
    //BOFF = pitchoffa * 11.3777;

    nino_kickfn();
  }

  system("LUCI_local 303 MICON");
  usleep(750000);

  walk_stop = 1;
  position = neutral;
  usleep(500000);
  return (0);
}

static inline long gettime() {
  struct timeval tv;
  gettimeofday( & tv, NULL);
  return (tv.tv_sec * 1000000.0 + tv.tv_usec);
}

void wait_till(long wait_time) {
  long now = gettime();

  while ((gettime() - now) < wait_time)
    usleep(250);
}

void write_i2c(struct writei2c * i2cwrite) {
  int file;
  if ((file = open("/dev/i2c-0", O_RDWR)) < 0) {
    printf("I2C bus not connected");
    return;
  }
  if (ioctl(file, I2C_SLAVE_FORCE, i2cwrite -> device_add) < 0) {
    return;
  }
  if (write(file, i2cwrite -> data, i2cwrite -> length) != i2cwrite -> length) {
    return;
  }
  close(file);

}

void gpio_handle(char * message, uint8_t length, uint8_t nu_of_motor, uint8_t mode) {
  int i;
  ALOGE("mode=%d", mode);
  switch (mode) {
  case 0: {
    for (i = 0; i < nu_of_motor; i++) {
      if (message[i * 2] >= 0 && message[i * 2] < 4) {
        ALOGE("value of i=%d", i * 2);
        ALOGE("gpio=%d and direction=%d", message[i * 2], message[i * 2 + 1]);
        ghandler.g0[message[i * 2]] -> gpio_set_dir((message[i * 2 + 1] == 0) ? INPUT_PIN : OUTPUT_PIN);
      }

    }

  }
  break;
  case 1: {
    for (i = 0; i < nu_of_motor; i++) {
      if (message[i * 2] >= 0 && message[i * 2] < 4) {
        ALOGE("gpio=%d and value=%d", message[i * 2], message[i * 2 + 1]);
        ghandler.g0[message[i * 2]] -> gpio_set_value((message[i * 2 + 1] == 0) ? LOW : HIGH);
      }

    }
  }
  break;
  }
}

int readparam(struct readmotorparm * motordata) {
  int nbyte, i, yet_read;
  char new_buffer[250];
  int status_uart = dxl_hal_open();
  float byte_transfer_time;
  uint8_t status_set_baudrate;
  switch (motordata -> baudrate) {
  case 3:
    status_set_baudrate = dx_set_baud_230400();
    byte_transfer_time = (float)((1000000.0f / 230400) * 12.0f);
    break;
  case 6:
    status_set_baudrate = dx_set_baud_57600();
    byte_transfer_time = (float)((1000000.0f / 57600) * 12.0f);
    break;
  case 7:
    status_set_baudrate = dx_set_baud_9600();
    byte_transfer_time = (float)((1000000.0f / 9600) * 12.0f);
    break;

  }
  if (status_set_baudrate && status_uart) {
    //char *buffer=new char[motordata->nread+1];
    //memset(new_buffer,0,motordata->nread+1);
    //char *ip=buffer;

    dxl_hal_clear();
    dxl_hal_txpacket(motordata -> writebuffer, motordata -> nwrite);
    nbyte = 0;
    ALOGE("data to be read from motor=%d", motordata -> nread);
    usleep((motordata -> nread) * byte_transfer_time);
    long endtimeloop;
    long nowdowhile = gettime();
    yet_read = 0;
    do {
      int movebyte = 0;
      if (nbyte < motordata -> nread) {
        yet_read = motordata -> nread - nbyte;
        //ALOGE("nbyte=%d,yet to read=%d",nbyte,yet_read);
        int k = dxl_hal_rx((uint8_t * ) & new_buffer[nbyte], yet_read);
        //ALOGE("recived new bytes=%d",k);
        nbyte += k;
      }
      //  ALOGE("nbytes recived=%d",nbyte);
      //for(i=0;i<nbyte;i++)
      //{
      //ALOGE("read data before correction [%d]=%x",i,new_buffer[i]);
      //}
      if (nbyte == 1) {
        if (new_buffer[0] != 0xff)
          movebyte = 1;
        //	ALOGE("recived only one byte");
      } else {
        for (i = 0; i < (nbyte - 1); i++) {
          uint8_t a = (uint8_t) new_buffer[i], b = (uint8_t) new_buffer[i + 1];
          if (a == 0xff && b == 0xff) {
            movebyte = i;
            break;
          }
          /*else if( i == nbyte-2 && buffer[nbyte-1] == 0xff )
            {
            movebyte=nbyte-1;
            break;
            }
            else if( i == nbyte-2 && buffer[nbyte-1] != 0xff )
            {
            yet_read=nbyte;
            break;
            }*/
        }
      }
      //ALOGE("move byte=%d",movebyte);
      if (movebyte > 0 && nbyte > 0) {
        int j;
        for (j = 0; j < (nbyte - movebyte); j++)
          new_buffer[j] = new_buffer[j + movebyte];
        //for(i=0;i<nbyte;i++)
        //{
        //ALOGE("after correction of data[%d]=%x",i,new_buffer[i]);
        //}

        nbyte = nbyte - movebyte;
      }
      //ALOGE("end of loop nbyte count=%d",nbyte);
      usleep((motordata -> nread - nbyte) * byte_transfer_time);
      endtimeloop = gettime();
    } while (nbyte != motordata -> nread && (endtimeloop - nowdowhile) < 5000);
    //for(i=0;i<nbyte;i++)
    //{
    //ALOGE("total byte after timeout data[%d]=%x",i,new_buffer[i]);
    //}
    if (motordata -> nread == nbyte && motordata -> commtype == 0) {
      motordata -> readbuffer[0] = 0;
      motordata -> readbuffer[1] = nbyte;
      for (i = 0; i < nbyte; i++) {
        //	ALOGE("read data[%d]=%x",i,new_buffer[i]);
        motordata -> readbuffer[2 + i] = new_buffer[i];
      }
      nbyte += 2;
      ALOGE("out of for loop");
    } else if (motordata -> nread == nbyte && motordata -> commtype == 1) {

      motordata -> readbuffer[0] = 0;
      motordata -> readbuffer[1] = nbyte;
      for (i = 0; i < nbyte; i++) {
        //	ALOGE("read data[%d]=%x",i,new_buffer[i]);
        motordata -> readbuffer[2 + i] = new_buffer[i];
      }
      nbyte += 2;
    } else {
      motordata -> readbuffer[0] = 1;
      motordata -> readbuffer[1] = 0;
      nbyte = 2;
    }
    //ALOGE("before deallocate");
    // if(ip)
    // delete [] ip;
    // ALOGE("afters deallocate");
    dxl_hal_close();
  } else {
    motordata -> readbuffer[0] = 2;
    motordata -> readbuffer[1] = 0;
    nbyte = 2;

  }

  ALOGE("return function");

  return nbyte;
}

int read_i2c(struct readi2c * i2cread) {
  int file;
  if ((file = open("/dev/i2c-0", O_RDWR)) < 0) {
    printf("I2C bus not connected");
    return 0;
  }
  if (ioctl(file, I2C_SLAVE_FORCE, i2cread -> device_add) < 0) {
    return 0;
  }

  if (write(file, i2cread -> wdata, i2cread -> wlength) != i2cread -> wlength) {
    return 0;
  }
  if (read(file, i2cread -> rdata, i2cread -> rlength) != i2cread -> rlength) {
    return 0;
  }

  ALOGE("recived data from sensor=%d", i2cread -> rlength);
  close(file);
  return i2cread -> rlength;
}

void * continous_actions(void * arg) {
  while (1) {
    #ifdef NINOV3
    if (perform_action == 1) {
      int randNum = rand() % (10 - 1 + 1) + 1;
      ALOGE("performing action with action numner %d",randNum);
      if (randNum == 1) {
        
        Neutral();
      } else if (randNum == 2) {
        actions2();
        Neutral();
      } else if (randNum == 3) {
        actions3();
        Neutral();
      } else if (randNum == 4) {
        actions4();
        Neutral();
      } else if (randNum == 5) {
        actions5();
        Neutral();
      } else if (randNum == 6) {
        actions6();
        Neutral();
      } else if (randNum == 7) {
        actions7();
        Neutral();
      } else if (randNum == 8) {
        actions8();
        Neutral();
      } else if (randNum == 9) {
        actions9();
        Neutral();
      } else {
        actions10();
        Neutral();
      }
      sleep(2);
    } else {
      sleep(3);
    }

    #else
    if (perform_action == 1) {
      int randNum = rand() % (5 - 1 + 1) + 1;
      if (randNum == 1) {
        nina_hello();
        ALOGE("ACTION HELLO");
      } else if (randNum == 2) {
        nina_point_right();
        ALOGE("ACTION nina_point_right");
      } else if (randNum == 3) {
        nina_point_left();
        ALOGE("ACTION nina_point_left");
      } else if (randNum == 4) {
        nina_head_node();
        ALOGE("ACTION nina_head_node");
     /* } else if (randNum == 5) {
        nina_relax();
        ALOGE("ACTION nina_relax");*/
      } else {
        nina_point_left();
        ALOGE("ACTION nina_point_left");
      }
    } else {
      sleep(2);
    }
    #endif
  }
  return 0;
}

#if ENABLE_ESP_GPIO
void * esp_gpio_check(void * arg) {

  ALOGE("GPIO OPEN");
  char ch;
  unsigned int value1 = 0;
  unsigned int value2 = 0;

  //ghandler.g0[4]->gpio_set_dir(OUTPUT_PIN);
  //ghandler.g0[5]->gpio_set_dir(OUTPUT_PIN);

  ghandler.g0[4] -> gpio_set_dir(INPUT_PIN);
  ghandler.g0[5] -> gpio_set_dir(INPUT_PIN);
  bool flag1 = false;
  bool flag2 = false;
  bool flag4 = false;

  while (1) {

    int error_value = ghandler.g0[4] -> gpio_get_value( & value1);
    error_value = ghandler.g0[5] -> gpio_get_value( & value2);
    ALOGE("Thread check ESP:%d & %d", value1, value2);
    sleep(2);
    if (value1 == 0 && value2 == 0) {
      if (flag1 == false) {
        ALOGE("ESP:Nothing");
        perform_action = 0;
        flag1 = true;
        flag2 = false;
        flag4 = false;
      }
    } else if (value1 = 1 && value2 == 0) {
      if (flag2 == false) {
        ALOGE("ESP:Namaste");

      #ifdef NINOV3
       // actions1();
        Neutral();
      #else
        nina_hello();
        Neutral();
      #endif
        //nina_namastes();
        perform_action = 0;
        flag1 = false;
        flag2 = true;
        flag4 = false;
      }

    } else if (value1 = 1 && value2 == 1) {

      if (flag4 == false) {
        ALOGE("ESP:Actions");
        perform_action = 1;
        flag1 = false;
        flag2 = false;
        flag4 = true;
      }
    }
  }
  return 0;
}
#endif

void pc_data_parser(char * data, LUCIHelper * send_comm) {
  int i = 0;
  int DYNAMIXEL_BAUDRATES[] = {
    2000000,
    1000000,
    500000,
    222222,
    117647,
    100000,
    57142,
    9615
  };
  uint8_t mode = data[0];
  uint16_t length_data = ((data[2] << 8) + data[1]);
  //ALOGE("length of data=%d",length_data);
  uint16_t length_data1 = ((data[4] << 8) + data[3]);
  //ALOGE("length of data1=%d",length_data1);
  switch (mode) {
  case 0: {
    int status_uart = dxl_hal_open();
    uint8_t internal_mode = data[5];
    //ALOGE("write internal mode =%d",internal_mode);
    uint8_t baudrate = data[6];
    //ALOGE("baudrate=%d",DYNAMIXEL_BAUDRATES[baudrate]);
    //for( i=0;i<length_data-2;i++)
    //ALOGE("data[%d]=%04x",i,data[i+7]);
    if (baudrate == 3) {
      if (dx_set_baud_230400())
        dxl_hal_txpacket( & data[7], length_data - 2);
      //ALOGE("Received Message at 222222 sent to tx");
    } else if (baudrate == 6) {
      if (dx_set_baud_57600())
        dxl_hal_txpacket( & data[7], length_data - 2);
      //ALOGE("Received Message at 57600 sent to tx");
    } else if (baudrate == 7) {
      if (dx_set_baud_9600())
        dxl_hal_txpacket( & data[7], length_data - 2);
    }
    if (status_uart)
      dxl_hal_close();

  }
  break;
  case 1: {
    uint8_t internal_mode = data[5];
    //ALOGE("read internal mode =%d",internal_mode);
    uint8_t baudrate = data[6];
    //ALOGE("baudrate=%d",DYNAMIXEL_BAUDRATES[baudrate]);
    uint8_t nu_of_motor = data[7];
    //ALOGE("number of motor=%d",nu_of_motor);
    uint8_t comm_type = data[8];
    uint8_t data_pointer = 9;
    int data_recived = 0;
    char dataread[1024];
    //for(i=0;i<length_data;i++)
    //ALOGE("bytes recived from pc[%d]=%d",i,data[i+5]);
    if (internal_mode == 0 || (internal_mode == 1 && comm_type == 0)) {
      struct readmotorparm motor;
      for (i = 0; i < nu_of_motor; i++) {
        //ALOGE("data pointer=%d",data_pointer);
        uint8_t nread = data[data_pointer];
        //ALOGE("number of bytes to read=%d",nread);
        data_pointer += 1;
        uint8_t nwrite = data[data_pointer];
        //ALOGE("number of byte to write=%d",nwrite);
        data_pointer += 1;
        int j;
        //for( j=0;j<nwrite;j++)
        //ALOGE("write to motor data[%d]=%04x",j,data[j+data_pointer]);
        motor.baudrate = baudrate;
        motor.nread = nread;
        motor.nwrite = nwrite;
        motor.commtype = comm_type;
        motor.readbuffer = & dataread[data_recived];
        motor.writebuffer = & data[data_pointer];
        data_recived += readparam( & motor);
        // ALOGE("number of byte to be recived=%d",data_recived);
        if ((data_pointer + nwrite - 5) < length_data) {
          data_pointer += nwrite;

        }
        //	 ALOGE("next byte to be sent to motor=%d",data_pointer);
      }
      //ALOGE("number of byte to be sent=%d",data_recived);
      send_comm -> writeRemoteMessagelen(LUCI_MESSAGEBOX_UART_WRITE, & dataread[0], data_recived, 0);
    }

  }
  break;
  case 2: {
    uint8_t internal_mode = data[5];
    ALOGE("read internal mode i2c write =%d", internal_mode);
    uint8_t nu_of_motor = data[6];
    ALOGE("number of motor i2c write=%d", nu_of_motor);
    uint8_t data_pointer = 7;
    struct writei2c i2cwrite;
    for (i = 0; i < nu_of_motor; i++) {
      uint8_t deviceaddress = data[data_pointer];
      data_pointer++;
      uint8_t length = data[data_pointer];
      data_pointer++;
      uint8_t * i2cdata = (uint8_t * ) & data[data_pointer];
      i2cwrite.device_add = deviceaddress;
      i2cwrite.length = length;
      i2cwrite.data = i2cdata;
      write_i2c( & i2cwrite);
      data_pointer += length;
    }
  }
  break;

  case 3: {
    uint8_t internal_mode = data[5];
    ALOGE("read internal mode gpio =%d", internal_mode);
    uint8_t nu_of_motor = data[6];
    ALOGE("number of gpio =%d", nu_of_motor);
    uint8_t data_pointer = 7;
    int i, pointer = 0;
    if (internal_mode != 2) {
      gpio_handle( & data[data_pointer], length_data - 2, nu_of_motor, internal_mode);
    } else {
      char data_read[20];
      char * message = & data[data_pointer];
      for (i = 0; i < nu_of_motor; i++) {
        if (message[i * 2] >= 0 && message[i * 2] < 4) {
          unsigned int value = 0;
          ALOGE("gpio=%d and value=%d", message[i * 2], message[i * 2 + 1]);
          int error_value = ghandler.g0[message[i * 2]] -> gpio_get_value( & value);
          if (error_value == -1) {
            data_read[pointer] = error_value;
            pointer++;
          } else {
            data_read[pointer] = value;
            pointer++;
          }
        }
      }
      send_comm -> writeRemoteMessagelen(LUCI_MESSAGEBOX_UART_WRITE, & data_read[0], pointer, 0);
    }
  }
  break;
  case 4: {
    uint8_t internal_mode = data[5];
    ALOGE("read internal mode i2c write =%d", internal_mode);
    uint8_t nu_of_motor = data[6];
    ALOGE("number of motor i2c write=%d", nu_of_motor);
    uint8_t data_pointer = 7;
    struct readi2c i2cread;
    int data_recived = 0;
    char data_read[250];
    for (i = 0; i < nu_of_motor; i++) {
      uint8_t deviceaddress = data[data_pointer];
      ALOGE("dev address=%d\n", deviceaddress);
      data_pointer++;
      uint8_t rlength = data[data_pointer];
      ALOGE("rlength=%d\n", rlength);
      data_pointer++;
      uint8_t wlength = data[data_pointer];
      ALOGE("wlength=%d\n", wlength);
      data_pointer++;
      uint8_t * i2cdata = (uint8_t * ) & data[data_pointer];
      i2cread.device_add = deviceaddress;
      i2cread.wlength = wlength;
      i2cread.wdata = i2cdata;
      i2cread.rlength = rlength;
      data_read[data_recived] = 0;
      data_recived += 1;
      data_read[data_recived] = i2cread.rlength;
      data_recived += 1;
      i2cread.rdata = & data_read[data_recived];
      int rev_i2c_data = read_i2c( & i2cread);
      if (rev_i2c_data)
        data_recived += rev_i2c_data;
      else {
        data_read[data_recived - 2] = 1;
        data_read[data_recived - 1] = 0;
      }
      int j;
      for (j = 0; j < data_recived; j++)
        ALOGE("data[%d]=%d", j, data_read[j]);
      ALOGE("data_recived=%d\n", data_recived);
      if ((data_pointer + wlength - 5) < length_data) {
        data_pointer += wlength;

      }
    }
    send_comm -> writeRemoteMessagelen(LUCI_MESSAGEBOX_UART_WRITE, & data_read[0], data_recived, 0);
  }
  break;

  }

}

void * stand_to_sit(void * arg){  //For the thread.
  Neutral();
  ALOGE("\nNino Stand_to_sit executed\n");
  motion = 1;
  a.Movement1("/data/stand_to_sit.bin");
  motion = 0;
//   uint16_t motorpos[20] = {1991,
//     2025,
//     2662,
//     1388,
//     3470,
//     592,
//     1274,
//     2776,
//     2014,
//     2025,
//     2094,
//     1980,
//     816,
//     208,
//     802,
//     201,
//     546,
//     512,
//     512,
//     512
// };
//   uint16_t velocityn[20];
//   for (int ij = 0; ij < 20; ij++)
//     *(velocityn + ij) = 25;
//   sw3(motorpos, velocityn);
//   sleep(3);

//   uint16_t motorpos1[20] = {
//     1991,
//     2014,
//     2662,
//     1422,
//     3493,
//     592,
//     1297,
//     2753,
//     2025,
//     2025,
//     2094,
//     1980,
//     983,
//     89,
//     785,
//     205,
//     539,
//     512,
//     512,
//     512

//   };
//   uint16_t velocityn1[20];
//   for (int ij = 0; ij < 20; ij++)
//     *
//     (velocityn1 + ij) = 50;
//   sw3(motorpos1, velocityn1);
//   sleep(2);

//   uint16_t motorpos2[20] = {

//     2025,
//     2025,
//     2492,
//     1593,
//     3493,
//     592,
//     819,
//     3231,
//     2082,
//     2037,
//     2048,
//     1957,
//     1024,
//     0,
//     802,
//     198,
//     539,
//     509,
//     512,
//     512

//   };
//   uint16_t velocityn2[20];
//   for (int ij = 0; ij < 20; ij++)
//     *
//     (velocityn2 + ij) = 50;
//   sw3(motorpos2, velocityn2);
//   sleep(1);

//   uint16_t motorpos3[20] = {2025,
// 2025,
// 1832,
// 2173,
// 3470,
// 592,
// 842,
// 3220,
// 2059,
// 2048,
// 2048,
// 1991,
// 1014,
// 0,
// 785,
// 198,
// 546,
// 512,
// 512,
// 512
// };
//   uint16_t velocityn3[20];
//   for (int ij = 0; ij < 20; ij++)
//     *
//     (velocityn3 + ij) = 30;
//   sw3(motorpos3, velocityn3);
//   sleep(4);

//   uint16_t motorpos4[20] = {


//     2025,
//     2025,
//     1832,
//     2287,
//     3459,
//     603,
//     819,
//     2401,
//     2105,
//     1957,
//     1911,
//     2128,
//     1024,
//     0,
//     778,
//     205,
//     546,
//     512,
//     454,
//     512 
//     };
//   uint16_t velocityn4[20];
//   for (int ij = 0; ij < 20; ij++)
//     *
//     (velocityn4 + ij) = 30;
//   sw3(motorpos4, velocityn4);
//   sleep(1);

 return 0;
}

void stand_to_sit(){
  Neutral();
  ALOGE("\nNino Stand_to_sit executed\n");
  motion = 1;
  a.Movement1("/data/stand_to_sit.bin");
  motion = 0;
//   uint16_t motorpos[20] = {1991,
//     2025,
//     2662,
//     1388,
//     3470,
//     592,
//     1274,
//     2776,
//     2014,
//     2025,
//     2094,
//     1980,
//     816,
//     208,
//     802,
//     201,
//     546,
//     512,
//     512,
//     512
// };
//   uint16_t velocityn[20];
//   for (int ij = 0; ij < 20; ij++)
//     *(velocityn + ij) = 25;
//   sw3(motorpos, velocityn);
//   sleep(3);

//   uint16_t motorpos1[20] = {
//     1991,
//     2014,
//     2662,
//     1422,
//     3493,
//     592,
//     1297,
//     2753,
//     2025,
//     2025,
//     2094,
//     1980,
//     983,
//     89,
//     785,
//     205,
//     539,
//     512,
//     512,
//     512

//   };
//   uint16_t velocityn1[20];
//   for (int ij = 0; ij < 20; ij++)
//     *
//     (velocityn1 + ij) = 50;
//   sw3(motorpos1, velocityn1);
//   sleep(2);

//   uint16_t motorpos2[20] = {

//     2025,
//     2025,
//     2492,
//     1593,
//     3493,
//     592,
//     819,
//     3231,
//     2082,
//     2037,
//     2048,
//     1957,
//     1024,
//     0,
//     802,
//     198,
//     539,
//     509,
//     512,
//     512

//   };
//   uint16_t velocityn2[20];
//   for (int ij = 0; ij < 20; ij++)
//     *
//     (velocityn2 + ij) = 50;
//   sw3(motorpos2, velocityn2);
//   sleep(1);

//   uint16_t motorpos3[20] = {2025,
// 2025,
// 1832,
// 2173,
// 3470,
// 592,
// 842,
// 3220,
// 2059,
// 2048,
// 2048,
// 1991,
// 1014,
// 0,
// 785,
// 198,
// 546,
// 512,
// 512,
// 512
// };
//   uint16_t velocityn3[20];
//   for (int ij = 0; ij < 20; ij++)
//     *
//     (velocityn3 + ij) = 30;
//   sw3(motorpos3, velocityn3);
//   sleep(4);

//   uint16_t motorpos4[20] = {


//     2025,
//     2025,
//     1832,
//     2287,
//     3459,
//     603,
//     819,
//     2401,
//     2105,
//     1957,
//     1911,
//     2128,
//     1024,
//     0,
//     778,
//     205,
//     546,
//     512,
//     454,
//     512 
//     };
//   uint16_t velocityn4[20];
//   for (int ij = 0; ij < 20; ij++)
//     *
//     (velocityn4 + ij) = 30;
//   sw3(motorpos4, velocityn4);
//   sleep(1);
}

///////////////////////////////////////////////////////////////////////
void DmrStart::MessageBoxAlert(uint16_t messageBoxID, uint16_t remoteID) {

  //Appcontrol a;
  ALOGE("DmrStart::MessageBoxAlert %d  ", messageBoxID);
  if (messageBoxID == LUCI_MESSAGEBOX_DMR_RESTART) {
    ALOGE("--- Do dmr device stop and start ---");
    stop_and_start();
  } else if (messageBoxID == LUCI_MESSAGEBOX_WAC_START) {
    ALOGE("handle wac start in AVT...");
    wacTriggered = true;
    stop();
  } else if (messageBoxID == LUCI_MESSAGEBOX_DMR_STOP) {
    ALOGE("handle DMR STOP...");
    doRespond = false;
    cg_upnp_hide_device(dev, TRUE);
    sendBYEBYE();
  } else if (messageBoxID == LUCI_MESSAGEBOX_DMR_START) {
    ALOGE("handle DMR START...");
    doRespond = true;
    cg_upnp_hide_device(dev, FALSE);
    sendALIVE();
  }
  #if 0
  else if (messageBoxID == LUCI_MESSAGEBOX_DDMS_OOH_MASTER) {
    ALOGE("handle SA mode start in AVT...");
    wacTriggered = true;
    stop();
  }
  #endif

  else if (messageBoxID == LUCI_MESSAGEBOX_TOUCH_CONTROL) {
    ALOGE("TOUCH CONTROL");
    char * data = (char * ) malloc(sizeof(char) * 10);
    if (data) {
      int len, check = 0;
      m_luciHelper -> readRemoteMessage(LUCI_MESSAGEBOX_TOUCH_CONTROL, data, len);
      ALOGE("TOUCH CONTROL SEND = %d", data[0]);
      if (data[0] == 1) {
        cloud_response = 1; // start cloud response
      } else if (data[0] == 2) {
        wait_hang = 1; // confirming that cloud connection was established 
      } else if (data[0] == 3) {
        cloud_response = 0; // finished cloud response
      }

      free(data);
    }
  } else if (messageBoxID == LUCI_MESSAGEBOX_WALKPARAMETER) {
    char * data = (char * ) malloc(sizeof(char) * 104);
    int len;
    m_luciHelper -> readRemoteMessage(LUCI_MESSAGEBOX_WALKPARAMETER, data, len);
    int i;

    for (i = 0; i < 26; i++) {
      walk_para[i] = bytes_to_float((unsigned char * ) data + i * 4);
      ALOGE(" walk paremeter %f\n", walk_para[i]);
    }

    if (WALKA != 1) {
      ALOGE(" walk inside updated");
      float dummy[2];
      Ti = walk_para[0];
      timestep = walk_para[1];
      r = walk_para[2];
      A_move[0] = walk_para[3];
      A_move[1] = walk_para[4];
      A_move[2] = walk_para[5];
      del_move[0] = walk_para[6];
      del_move[1] = walk_para[7];
      del_move[2] = walk_para[8];
      A_bal[0] = walk_para[9];
      A_bal[1] = walk_para[10];
      A_bal[2] = walk_para[11];
      del_bal[0] = walk_para[12];
      del_bal[1] = walk_para[13];
      del_bal[2] = walk_para[14];
      bal_offset[0] = walk_para[15];
      bal_offset[1] = walk_para[16];
      bal_offset[2] = walk_para[17];
      DIP = walk_para[18];
      OFFSET_ROLL = walk_para[19] * PI / 180;
      Kp = walk_para[20];
      Ki = walk_para[21];
      Kd = walk_para[22];
      Kp1 = walk_para[23];
      Ki1 = walk_para[24];
      //BOFF = (uint16_t)(walk_para[25] * 11.3777);
      usleep(20000);

    }
    //    float array1[20]={ T, timestep,  r, A_move[0],A_move[1],A_move[2], del_move[0],del_move[1],del_move[2], A_bal[0], A_bal[1], A_bal[2], del_bal[0],del_bal[1],del_bal[2], bal_offset[0],bal_offset[1],bal_offset[2],0,0};

    free(data);
  } else if (messageBoxID == LUCI_MESSAGEBOX_WALKPARAMETER_ANDROID) {
    char * data = (char * ) malloc(sizeof(char) * 40);
    int len;
    m_luciHelper -> readRemoteMessage(LUCI_MESSAGEBOX_WALKPARAMETER_ANDROID, data, len);
    int i;

    for (i = 0; i < 26; i++) {
      walk_parameter[i] = ((unsigned char) data[i]);
      ALOGE(" walk paremeter %d\n", walk_parameter[i]);
    }

    if (WALKA != 1) {
      ALOGE(" walk inside updated");
      float dummy[2];
      Ti = (float)((int) walk_parameter[0] / 100.0);
      timestep = (float)((int) walk_parameter[1] / 100.0);
      r = (float)((int) walk_parameter[2] / 100.0);
      A_move[0] = (float)((int8_t) walk_parameter[3] * 1.0);
      A_move[1] = (float)((int8_t) walk_parameter[4] * 1.0);
      A_move[2] = (float)((int8_t) walk_parameter[5] * 1.0);
      del_move[0] = 3 * 2 * PI / 4;
      del_move[1] = 0;
      del_move[2] = 0;
      A_bal[0] = (float)((int8_t) walk_parameter[9] * 1.0);
      A_bal[1] = (float)((int8_t) walk_parameter[10] * 1.0);
      A_bal[2] = (float)((int8_t) walk_parameter[11] * 1.0);
      del_bal[0] = PI;
      del_bal[1] = PI;
      del_bal[2] = 0;
      bal_offset[0] = 0;
      bal_offset[1] = 0;
      bal_offset[2] = 0;
      DIP = (float)((int) walk_parameter[18] * 1.0);
      OFFSET_ROLL = (float)((int8_t) walk_parameter[19] * PI / 180.0);
      Kp = (float)((int8_t) walk_parameter[20] / 10.0);
      Ki = (float)((int8_t) walk_parameter[21] / 1000.0);
      Kd = (float)((int8_t) walk_parameter[22] / 1000.0);
      NOSTEPS = (int) walk_parameter[23];
      Ki1 = 0;
      //BOFF = (uint16_t)((int) walk_parameter[25] * 11.3777 / 10.0);
      usleep(20000);

    }

    ALOGE("TI = %f,TIMESTEP= %f,r = %f, AM0 = %f,AM1 = %f,AM2 = %f, AB0 = %f,AB1 = %f,AB2 = %f,DIP= %f,offroll = %f,kp = %f,ki= %f ,kd= %f,nostep = %d,BOFF =%d\n", Ti, timestep, r, A_move[0], A_move[1], A_move[2], A_bal[0], A_bal[1], A_bal[2], DIP, OFFSET_ROLL, Kp, Ki, Kd, NOSTEPS, BOFF);
    //    float array1[20]={ T, timestep,  r, A_move[0],A_move[1],A_move[2], del_move[0],del_move[1],del_move[2], A_bal[0], A_bal[1], A_bal[2], del_bal[0],del_bal[1],del_bal[2], bal_offset[0],bal_offset[1],bal_offset[2],0,0};

    free(data);
  } else if (messageBoxID == LUCI_MESSAGEBOX_CONFIG) {
    char * data = (char * ) malloc(sizeof(char) * 56);
    int len, check = 0;
    m_luciHelper -> readRemoteMessage(LUCI_MESSAGEBOX_CONFIG, data, len);
    int i;
    int size = 44;
    for (i = 0; i < 44; i++)
      ALOGE("value = %d : %d\n", i, *(data + i));
    ALOGE("Luci packet length=%d", len);

    if (memcmp(data, "CALIB", 5) == 0) {
      if (Config_value == 1) {
        FILE * ptr1 = fopen("/data/config.bin", "rb");
        if (ptr1 == NULL) {
          ALOGE("ERROR FILE");
        } else {
          char buf[4];
          int buf1, buf2;
          if (fread(buf, 1, 4, ptr1) != 4) {
            ALOGE("READ FAILED");
          }
          buf1 = (int)(buf[0] + 256 * buf[1]);
          buf2 = (int)(buf[2] + 256 * buf[3]);
          fclose(ptr1);
          if ((buf1 + buf2) != 0) {
            ptr1 = fopen("/data/configdefault.bin", "rb");
            ALOGE("loading config default");
          } else {
            ptr1 = fopen("/data/config.bin", "rb");
            ALOGE("loading config file");
          }
        }
        fread(data, 1, 48, ptr1);
        fclose(ptr1);
        usleep(100000);
        //Pcsend(data,m_luciHelper);
        m_luciHelper -> writeRemoteMessagelen(LUCI_MESSAGEBOX_CONFIG, & data[0], size, 0);
        usleep(100000);
      } else if (Config_value == 0) {
        FILE * ptr1;
        char pNamebuf[64];
        char defaultname[7] = "Nino0";
        int status = GetEnvItemByID(ENV_FriendlyName_ID, (unsigned char * ) pNamebuf);
        if (0 != status)
          ALOGE("Envitem returned failed!!!\n");
        char * deviceName = (char * ) malloc(100);
        if (pNamebuf[0] == NULL)
          sprintf(deviceName, "%s\n", defaultname);
        else
          sprintf(deviceName, "%s", pNamebuf);
        ALOGE("offsetdevicename:= %s", deviceName);

        int qq;
        char * devicenum;
        char num[10];
        devicenum = num;
        for (qq = 4;*(deviceName + qq) != '\0'; qq++)
          *
          (devicenum + qq - 4) = * (deviceName + qq);
        *(devicenum + qq - 4) = '\0';

        char filename[50] = {
          47,
          'd',
          'a',
          't',
          'a',
          47,
          'c',
          'o',
          'n',
          'f',
          'i',
          'g',
          0,
          0,
          0,
          0,
          0,
          0,
          0,
          0,
          0,
          0,
          0,
          0,
          0,
          0,
          0,
          0,
          0,
          0,
          0
        };
        snprintf( & filename[12], qq - 4 + 1, "%s", devicenum);
        snprintf( & filename[12 + qq - 4], 5, ".bin");

        ptr1 = fopen(filename, "rb");
        if (ptr1 == NULL) {
          ptr1 = fopen("/data/config.bin", "rb");
          if (ptr1 == NULL) {
            ptr1 = fopen("/data/configdefault.bin", "rb");

          } else {
            char buf[4];
            int buf1, buf2;
            if (fread(buf, 1, 4, ptr1) != 4) {
              ALOGE("READ FAILED");
            }
            buf1 = (int)(buf[0] + 256 * buf[1]);
            buf2 = (int)(buf[2] + 256 * buf[3]);
            fclose(ptr1);
            if ((buf1 + buf2) != 0) {
              ptr1 = fopen("/data/configdefault.bin", "rb");
              ALOGE("loading config default");
            } else {
              ptr1 = fopen("/data/config.bin", "rb");
              ALOGE("loading config file");
            }
          }
        }
        free(deviceName);
        fread(data, 1, 44, ptr1);
        fclose(ptr1);
        usleep(100000);
        //Pcsend(data,m_luciHelper);
        m_luciHelper -> writeRemoteMessagelen(LUCI_MESSAGEBOX_CONFIG, & data[0], size, 0);
        usleep(100000);

      }
    } else if (memcmp(data, "PERMA", 5) == 0) {
      FILE * ptr = fopen("/data/configfile.bin", "wb");
      if (ptr == NULL) {
        ALOGE("ERROR FILE");
      }
      fwrite((data + 5), 1, 44, ptr);
      fclose(ptr);
      usleep(100000);
      if (Config_value) {
        system("sft_frd c /data/configfile.bin");
        usleep(200000);
        system("sft_frd s");
        usleep(100000);
      }
      //a.getoffset();
      usleep(300000);
    } else if (memcmp(data, "TEMPO", 5) == 0)

    {
      FILE * ptr = fopen("/data/config.bin", "wb");
      if (ptr == NULL) {
        ALOGE("ERROR FILE");
      }
      fwrite((data + 5), 1, 44, ptr);
      fclose(ptr);
      usleep(100000);
      //a.getoffset();
      usleep(300000);

    }
    free(data);
  } else if (messageBoxID == LUCI_MESSAGEBOX_TOUCH) {
    char * data = (char * ) malloc(sizeof(char) * 16);
    int len = 16;
    if (data) {
      memset(data, 0, 16);
      m_luciHelper -> readRemoteMessage(LUCI_MESSAGEBOX_TOUCH, data, len);
      if (data[0] >= '0' && data[0] <= '9')
        touch_thresold = atoi(data);
      else
        touch_thresold = (unsigned char) data[0];
      if (touch_thresold < 10)
        touch_thresold = 10;
      if (touch_thresold > 100)
        touch_thresold = 100;
      ALOGE("touch_thresold updated = %d", touch_thresold);
      free(data);
    }
  } else if (messageBoxID == LUCI_MESSAGEBOX_TURN) {
    char * data = (char * ) malloc(sizeof(char) * 5);
    int len;

    m_luciHelper -> readRemoteMessage(LUCI_MESSAGEBOX_TURN, data);
    int datalen1 = strlen(data);
    char pg[5];
    char * VALUE = & pg[0];
    int i, ii = 0;

    for (i = 0; i <= datalen1; i++) {
      if ((( * (data + i) >= 48) && ( * (data + i) <= 57)) || ( * (data + i) == 46) || ( * (data + i) == 45)) // . = 46    - = 45
      {
        *(VALUE + ii) = * (data + i);
        ii = ii + 1;
      }
    }
    *(VALUE + ii) = '\0';
    float Value = (float) atof(VALUE);

    //DipChange=(int)Value;

    //FOr turning
    ALOGE("turnvalue = %f", Value);
    if (Value < 0) {
      DIRECTION = 0;
      MAGNITUDE = Value;
    } else if (Value > 0) {
      DIRECTION = 1;
      MAGNITUDE = Value;
    }

    free(data);
  } else if (messageBoxID == LUCI_MESSAGEBOX_LED) {
    char * data = (char * ) malloc(sizeof(char) * 4);
    int len, i;

    m_luciHelper -> readRemoteMessage(LUCI_MESSAGEBOX_LED, data, len);
    for (i = 0; i < 4; i++)
      ALOGE("%d", (uint8_t)( * (data + i)));

    struct eye el;
    struct eye er;

    el.red = (uint8_t) * (data + 1);
    el.green = (uint8_t) * (data + 2);
    el.blue = (uint8_t) * (data + 3);
    er.red = (uint8_t) * (data + 1);
    er.green = (uint8_t) * (data + 2);
    er.blue = (uint8_t) * (data + 3);
    uint8_t led_choice = (uint8_t) * (data + 0);

    ALOGE("%d %d %d %d", el.red, el.green, el.blue, led_choice);
    if (LEDDEVICE == 0) {
      Led_Pca_setparameter( & el, & er, led_choice);
    } else if (LEDDEVICE == 1) {
      ALOGE("inside newLED");
      //ledcolor(el.red,el.blue, el.green);
      set_colour_choice(el.red, el.blue, el.green, led_choice);
      usleep(2000);
    }
    free(data);
  } else if (messageBoxID == LUCI_MESSAGEBOX_BOT) {
    char * data = (char * ) malloc(sizeof(char) * 14);
    m_luciHelper -> readRemoteMessage(LUCI_MESSAGEBOX_BOT, data);
    int dalalen = strlen(data);
    //libreplayer->isPlaying(&isplay);
    ALOGE("in 245 mbox");
    if (memcmp(data, "PERFORM_ACTION=1", 16) == 0) {
      perform_action = 1;
    }
    if (memcmp(data, "PERFORM_ACTION=0", 16) == 0) {
      perform_action = 0;
    }
    if (memcmp(data, "point_right", 11) == 0) {
      nina_point_right();
    }
    if (memcmp(data, "hello", 5) == 0) {
      nina_hello();
    }
    if (memcmp(data, "relax", 5) == 0) {
      nina_relax();
    }
    if (memcmp(data, "namaste", 7) == 0) {
      nina_namastes();
    }
    if (memcmp(data, "point_left", 10) == 0) {
      nina_point_left();
    }
    if (memcmp(data, "head_node", 10) == 0) {
      nina_head_node();
    }

    if (memcmp(data, "PowerOFF", 8) == 0) {
      while (motion == 1) {}
      motion = 1;
      char filename1[50] = {
        47,
        'd',
        'a',
        't',
        'a',
        47,
        'S',
        'i',
        't',
        'b',
        'u',
        'm',
        '.',
        'b',
        'i',
        'n',
        0
      };
      ALOGE("PowerOFF %s", filename1);
      if (position == neutral) {
        bot_intentional = 1;
        //a.Movement1(filename1);         
        usleep(500000);
        if (i2c_hold == 1) {
          while (i2c_hold == 1)
            usleep(100);
        }
        i2c_hold = 1;
        mpu.reset(gyr_angle);
        last = myclock1();
        mpu.Gyro_data(gyr_data);
        i2c_hold = 0;

        usleep(25000);
        bot_intentional = 0;
        m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_POWER, "1");
      }
      motion = 0;
      poweroff();

      if (playingtemp == 0) {
        ledred();
      }
      m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "motioncomplete");
      power = motoroff;
      position = sitbum;
    } else if (memcmp(data, "PowerON", 7) == 0) {
      while (motion == 1) {}
      motion = 1;
      char filename2[50] = {
        '/',
        'd',
        'a',
        't',
        'a',
        '/',
        'S',
        't',
        'a',
        'n',
        'd',
        'b',
        'u',
        'm',
        '.',
        'b',
        'i',
        'n',
        0
      };
      ALOGE("PowerON %s", filename2);
      poweron();
      if (position == sitbum) {
        bot_intentional = 1;
        //a.Movement1(filename2);
        usleep(500000);
      }
      if (i2c_hold == 1) {
        while (i2c_hold == 1)
          usleep(100);
      }
      i2c_hold = 1;
      mpu.reset(gyr_angle);
      last = myclock1();
      mpu.Gyro_data(gyr_data);
      i2c_hold = 0;

      usleep(25000);
      bot_intentional = 0;
      motion = 0;
      position = neutral;
      if (playingtemp == 0) {
        ledgreen();
      }
      m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_POWER, "0");
      power = motoron;
      position = neutral;
      m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "motioncomplete");
    } else if (dalalen != 0) {
      ALOGE("Here4");
      if (position == sit && (memcmp(data, "Sit", 3) == 0) && power == motoron) {
        while (motion == 1) {
          usleep(1000);
        }

        m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Already Sitting");
      } else if ((position == walka || position == walkb) && (memcmp(data, "Walkstop", 8) == 0) && power == motoron) {
        ALOGE("bot recieved to walk stop when walking, walkstop status=%d", walk_stop);
        if (walk_stop == 1) {
          ALOGE("motion complete");
          m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "motioncomplete");
          walk_stop = 0;
        } else {
          walk_stop = 0;
          m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Bot is currently not walking");
           ALOGE("Bot is currently not walking");
        }
      } else if (position == neutral && (memcmp(data, "Walkstop", 8) == 0) && power == motoron) {
        if (WALKA || WALKB) {
          walk_stop = 0;
          position = neutral;
        } else {
          ALOGE("bot recieved to walk stop when neutral=%d", walk_stop);
          m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Bot is currently not walking");
          walk_stop = 1;
          position = neutral;
        }
      } else if (position == walka && (memcmp(data, "WalkA", 5) == 0) && power == motoron) {

        m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Bot is currently walking2");
        ALOGE("bot is currently walking2");

        position = walka;
      } else if (position == walka && (memcmp(data, "WalkA", 5) != 0) && power == motoron) {

        m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Bot is currently walking3");
        ALOGE("bot is currently walking3");

        position = walka;
      } else if (position == neutral && (memcmp(data, "WalkA", 5) == 0) && power == motoron) {
          ALOGE("inside first check");
          if (walk_stop != 0) {
            ALOGE("inside second check");
            //action_state=walka;
            walk_stop = 1;
            pthread_t action_thread;
            pthread_attr_t tattr2;
            pthread_attr_init( & tattr2);
            pthread_attr_setdetachstate( & tattr2, PTHREAD_CREATE_DETACHED);
            if (bot_getup == 0) {
              pthread_create( & action_thread, & tattr2, Walk1, (void * ) NULL);
              position = walka;
            }

          m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Bot is going to walk now");
        }
      } else if (position == neutral && (memcmp(data, "REBOOT", 6) == 0) && power == motoron) {
        char * data1 = (char * ) malloc(sizeof(char) * 10);
        int datalen1;

        m_luciHelper -> readRemoteMessage(LUCI_MESSAGEBOX_PLAYSTATE, data1, datalen1);
        if (memcmp(data1, "0", 1) == 0) {
          system("LUCI_local 40 PAUSE");
          usleep(200000);
          system("LUCI_local 40 STOP");
          usleep(200000);
        }
        m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "System is rebooting");
        usleep(1000000);

        if (motion != 1)
          system("reboot");
        position = neutral;
        free(data1);
      } else if (position == neutral && (memcmp(data, "BATTERY", 7) == 0) && power == motoron) {
        while (motion == 1) {
          usleep(1000);
        }
        char batbuffer[30];
        float check_bat = windowBased_battery_check_voltage();
        //float check_bat = pmbattery();
        if (check_bat > 0.0) {
          sprintf(batbuffer, "battery voltage is %2.2f", (check_bat / 10.0));
          m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, batbuffer);
          usleep(200000);
        }
        usleep(2000000);
        position = neutral;

      } else if (position == neutral && (memcmp(data, "STAND2SIT", 9) == 0) && power == motoron) {
        Neutral();
        //Namaste();
        system("LMPapp play /data/hello_therev3.mp3");
        Neutral();
      } else if (position == neutral && (memcmp(data, "TOUCH=1", 7) == 0) && power == motoron) {

        char touchcbuf[64];
        int status_ctouch = GetEnvItemByID(ENV_Touch_ID, (unsigned char * ) touchcbuf);
        if (0 != status_ctouch)
          ALOGE("Envitem returned failed!!!\n");

        int Touch_status_c = atoi(touchcbuf);

        if (Touch_status_c == 1) {
          if (Touch_check == 1) {
            m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Touch Sensor turned On");
            usleep(1000000);
            Touch_status = 1;
          } else if (Touch_check == 0) {
            m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Touch Sensor is not connected");
            usleep(1000000);
          }
        } else if (Touch_status_c == 0) {
          m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Touch Sensor Env item is not enable");
          usleep(1000000);
        }
        position = neutral;
      } else if (position == neutral && (memcmp(data, "TOUCH=0", 7) == 0) && power == motoron) {

        char touchcbuf[64];
        int status_ctouch = GetEnvItemByID(ENV_Touch_ID, (unsigned char * ) touchcbuf);
        if (0 != status_ctouch)
          ALOGE("Envitem returned failed!!!\n");

        int Touch_status_c = atoi(touchcbuf);

        if (Touch_status_c == 1) {
          if (Touch_check == 1) {
            Touch_status = 0;
            m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Touch Sensor turned off");
            usleep(1000000);

          } else if (Touch_check == 0) {
            m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Touch Sensor is not connected");
            usleep(1000000);
          }
        } else if (Touch_status_c == 0) {
          m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Touch Sensor Env item is not enable");
          usleep(1000000);
        }
        position = neutral;
      } else if (position == neutral && (memcmp(data, "DISTANCE=0", 10) == 0) && power == motoron) {
        char tofcbuf[64];
        int status_ctof = GetEnvItemByID(ENV_Tof_ID, (unsigned char * ) tofcbuf);
        if (0 != status_ctof)
          ALOGE("Envitem returned failed!!!\n");
        int Tof_status_c = atoi(tofcbuf);

        char sharpcbuf[64];
        int status_csharp = GetEnvItemByID(ENV_Sharp_ID, (unsigned char * ) sharpcbuf);
        if (0 != status_csharp)
          ALOGE("Envitem returned failed!!!\n");
        int sharp_status_c = atoi(sharpcbuf);

        if ((Tof_status_c == 1) || (sharp_status_c == 1)) {
          if (Tof_check == 1) {
            Tof_status = 0;
            m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Tof Sensor is turned Off");
            usleep(1000000);

          } else if (Sharp_check == 1) {
            Sharp_status = 0;
            m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Sharp Sensor is turned Off");
            usleep(1000000);

          } else if ((Tof_check == 0) && (Sharp_check == 0)) {
            m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Distance Sensor is not connected");
            usleep(1000000);
          }
        } else if ((Tof_status_c == 0) && (sharp_status_c == 0)) {
          m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Distance Sensor Env item is not enable");
          usleep(1000000);
        }
        position = neutral;
      } else if (position == neutral && (memcmp(data, "DISTANCE=1", 10) == 0) && power == motoron) {
        char tofcbuf[64];
        int status_ctof = GetEnvItemByID(ENV_Tof_ID, (unsigned char * ) tofcbuf);
        if (0 != status_ctof)
          ALOGE("Envitem returned failed!!!\n");
        int Tof_status_c = atoi(tofcbuf);

        char sharpcbuf[64];
        int status_csharp = GetEnvItemByID(ENV_Sharp_ID, (unsigned char * ) sharpcbuf);
        if (0 != status_csharp)
          ALOGE("Envitem returned failed!!!\n");
        int sharp_status_c = atoi(sharpcbuf);

        if ((Tof_status_c == 1) || (sharp_status_c == 1)) {
          if (Tof_check == 1) {
            Tof_status = 1;
            m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Tof Sensor is turned On");
            usleep(1000000);

          } else if (Sharp_check == 1) {
            Sharp_status = 1;
            m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Sharp Sensor is turned On");
            usleep(1000000);

          } else if ((Tof_check == 0) && (Sharp_check == 0)) {
            m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Distance Sensor is not connected");
            usleep(1000000);
          }
        } else if ((Tof_status_c == 0) && (sharp_status_c == 0)) {
          m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Distance Sensor Env item is not enable");
          usleep(1000000);
        }
        position = neutral;
      } else if ((memcmp(data, "DEBUG", 5) == 0) && power == motoron) {
        char * data1 = (char * ) malloc(sizeof(char) * 40);
        char imubuf[64];
        int status_imu = GetEnvItemByID(ENV_Imu_ID, (unsigned char * ) imubuf);
        if (0 != status_imu)
          ALOGE("Envitem returned failed!!!\n");

        int Imu_status_c = atoi(imubuf);

        char touchcbuf[64];
        int status_ctouch = GetEnvItemByID(ENV_Touch_ID, (unsigned char * ) touchcbuf);
        if (0 != status_ctouch)
          ALOGE("Envitem returned failed!!!\n");
        int Touch_status_c = atoi(touchcbuf);

        char tofcbuf[64];
        int status_ctof = GetEnvItemByID(ENV_Tof_ID, (unsigned char * ) tofcbuf);
        if (0 != status_ctof)
          ALOGE("Envitem returned failed!!!\n");
        int Tof_status_c = atoi(tofcbuf);

        char sharpcbuf[64];
        int status_csharp = GetEnvItemByID(ENV_Sharp_ID, (unsigned char * ) sharpcbuf);
        if (0 != status_csharp)
          ALOGE("Envitem returned failed!!!\n");
        int sharp_status_c = atoi(sharpcbuf);
        char * buffer = (char * ) malloc(sizeof(char) * 5);
        int size = 5;
        m_luciHelper -> readRemoteMessage(LUCI_MESSAGEBOX_DDMS_STATUS, data1);
        if (memcmp(data1, "MASTER", 6) == 0)
          *
          (buffer + 4) = 1;
        else if (memcmp(data1, "SLAVE", 5) == 0)
          *
          (buffer + 4) = 0;
        *(buffer + 3) = Net_status;
        *(buffer + 2) = ((Tof_status_c * Tof_check * Tof_status) || (sharp_status_c * Sharp_check * Sharp_status));
        *(buffer + 1) = (Touch_status_c * Touch_check * Touch_status);
        *(buffer) = (Imu_status_c * Imu_check * Imu_status);

        char dbgbuf[400];
        sprintf(dbgbuf, "Imu Status = %d\n  Touch Status = %d\n Distance = %d\n Net_status = %d\n DDMS_status = %d\n", * buffer, *(buffer + 1), *(buffer + 2), *(buffer + 3), *(buffer + 4));
        char wlkbuf[200];
        sprintf(wlkbuf, "TI = %f\nTIMESTEP= %f\nr = %f\nAM0 = %f\nAM1 = %f\nAM2 = %f\nAB0 = %f\nAB1 = %f\nAB2 = %f\n DIP= %f\noffroll = %f\nkp = %f\nki= %f\nkd= %f\nnostep = %d\n BOFF =%d\n", Ti, timestep, r, A_move[0], A_move[1], A_move[2], A_bal[0], A_bal[1], A_bal[2], DIP, OFFSET_ROLL, Kp, Ki, Kd, NOSTEPS, BOFF);

        FILE * fd1 = fopen("/system/web/debug.txt", "a");
        if (fd1 == NULL) {
          ALOGE("could not create file");
        } else {

          fprintf(fd1, "\n------Hardware connection Satus Check -START OF check--\n");
          fprintf(fd1, "%s\n", dbgbuf);

          if ( * (buffer + 3))
            fprintf(fd1, "    Bot is in HN mode");
          else
            fprintf(fd1, "    Bot is in SA mode");
          if ( * (buffer + 4))
            fprintf(fd1, "    Bot is the Master");
          else
            fprintf(fd1, "    Bot is the Slave");

          fprintf(fd1, "\n------Hardware connection Satus Check -END   OF check--\n");
          fprintf(fd1, "\n------Walk Parameters Check -START OF check------------\n");
          fprintf(fd1, "%s\n", wlkbuf);
          fprintf(fd1, "\n------Walk Parameters Check -END   OF check------------\n");
        }
        fclose(fd1);
        usleep(30000);
        free(buffer);
        free(data1);
      } else if (position == neutral && (memcmp(data, "SENSOR", 6) == 0) && power == motoron) {
        char * data1 = (char * ) malloc(sizeof(char) * 40);
        char imubuf[64];
        int status_imu = GetEnvItemByID(ENV_Imu_ID, (unsigned char * ) imubuf);
        if (0 != status_imu)
          ALOGE("Envitem returned failed!!!\n");

        int Imu_status_c = atoi(imubuf);

        char touchcbuf[64];
        int status_ctouch = GetEnvItemByID(ENV_Touch_ID, (unsigned char * ) touchcbuf);
        if (0 != status_ctouch)
          ALOGE("Envitem returned failed!!!\n");
        int Touch_status_c = atoi(touchcbuf);

        char tofcbuf[64];
        int status_ctof = GetEnvItemByID(ENV_Tof_ID, (unsigned char * ) tofcbuf);
        if (0 != status_ctof)
          ALOGE("Envitem returned failed!!!\n");
        int Tof_status_c = atoi(tofcbuf);

        char sharpcbuf[64];
        int status_csharp = GetEnvItemByID(ENV_Sharp_ID, (unsigned char * ) sharpcbuf);
        if (0 != status_csharp)
          ALOGE("Envitem returned failed!!!\n");
        int sharp_status_c = atoi(sharpcbuf);
        char * buffer = (char * ) malloc(sizeof(char) * 5);
        int size = 5;
        m_luciHelper -> readRemoteMessage(LUCI_MESSAGEBOX_DDMS_STATUS, data1);
        if (memcmp(data1, "MASTER", 6) == 0)
          *
          (buffer + 4) = 1;
        else if (memcmp(data1, "SLAVE", 5) == 0)
          *
          (buffer + 4) = 0;

        *(buffer + 1) = (Touch_status_c * Touch_check * Touch_status);
        *(buffer + 2) = ((Tof_status_c * Tof_check * Tof_status) || (sharp_status_c * Sharp_check * Sharp_status));
        *(buffer) = ((Imu_status_c * Imu_check * Imu_status) && 1);
        *(buffer + 3) = Net_status;

        ALOGE("Imu = %d , Touch = %d , Distance = %d, Net_status = %d, DDMS_status = %d", * buffer, *(buffer + 1), *(buffer + 2), *(buffer + 3), *(buffer + 4));

        m_luciHelper -> writeRemoteMessagelen(LUCI_MESSAGEBOX_BOT, & buffer[0], size, 0);
        usleep(30000);
        free(buffer);
        free(data1);
      } else if (position == neutral && (memcmp(data, "IMU=1", 5) == 0) && power == motoron) {

        char imucbuf[64];
        int status_cimu = GetEnvItemByID(ENV_Imu_ID, (unsigned char * ) imucbuf);
        if (0 != status_cimu)
          ALOGE("Envitem returned failed!!!\n");

        int Imu_status_c = atoi(imucbuf);

        if (Imu_status_c == 1) {
          if (Imu_check == 1) {
            m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Imu Sensor is turned On");
            usleep(1000000);
            Imu_status = 1;
          } else if (Imu_check == 0) {
            m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Imu Sensor is not connected");
            usleep(1000000);
          }
        } else if (Imu_status_c == 0) {
          m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Imu Sensor Env item is not enable");
          usleep(1000000);
        }
        position = neutral;
      } else if (position == neutral && (memcmp(data, "IMU=0", 5) == 0) && power == motoron) {

        char imucbuf[64];
        int status_cimu = GetEnvItemByID(ENV_Imu_ID, (unsigned char * ) imucbuf);
        if (0 != status_cimu)
          ALOGE("Envitem returned failed!!!\n");

        int Imu_status_c = atoi(imucbuf);

        if (Imu_status_c == 1) {
          if (Imu_check == 1) {
            m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Imu Sensor is turned Off");
            usleep(1000000);
            Imu_status = 0;
          } else if (Imu_check == 0) {
            m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Imu Sensor is not connected");
            usleep(1000000);
          }
        } else if (Imu_status_c == 0) {
          m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Imu Sensor Env item is not enable");
          usleep(1000000);
        }
        position = neutral;
      } else if (position == kick && (memcmp(data, "Kick", 4) == 0) && power == motoron) {

        m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Bot is currently kicking");

        position = kick;
      }
      else if (position == neutral && (memcmp(data, "Bow", 3) == 0) && power == motoron) {
        ALOGE("BOWING EXECUTED");
        m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Bot is currently bowing");
        a.Movement1("/data/Bow.bin");
      }
      
       else if (position == kick && (memcmp(data, "Kick", 4) != 0) && power == motoron) {

        m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Bot is currently kicking");

        position = kick;
      } else if (position == neutral && (memcmp(data, "Kick", 4) == 0) && power == motoron) {
          while (motion == 1) {
            usleep(1000);
          }
          if (walk_stop != 0) {
            //action_state=bkick;
            walk_stop = 1;
            pthread_t action_thread;
            pthread_attr_t tattr2;
            pthread_attr_init( & tattr2);
            pthread_attr_setdetachstate( & tattr2, PTHREAD_CREATE_DETACHED);

            if (bot_getup == 0) {
              pthread_create( & action_thread, & tattr2, stand_to_sit, (void * ) NULL);
            }

          }
          m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Bot is currently performing stand_to_sit");
      } else if (((position == fsleep && (memcmp(data, "Fgetup", 6) == 0)) || (position == sit && (memcmp(data, "Standup", 7) == 0)) || (position == neutral && (memcmp(data, "Standup", 7) != 0) && (memcmp(data, "Standbum", 8) != 0) && (memcmp(data, "Fgetup", 6) != 0) && (memcmp(data, "Bgetup", 6) != 0) && (memcmp(data, "Fstandup", 8) != 0)) || (position == sitbum && (memcmp(data, "Standbum", 8) == 0)) || (position == fsit && (memcmp(data, "Fstandup", 8) == 0)) || (position == bsleep && (memcmp(data, "Bgetup", 6) == 0))) && power == motoron) {

        char filename[50] = {
          47,
          'd',
          'a',
          't',
          'a',
          47,
          0
        }; // /data
        snprintf( & filename[6], dalalen + 1, "%s", data);
        snprintf( & filename[6 + dalalen], 5, ".bin");
        ALOGE("filename is :%s", filename);
        ALOGE("Here1");
        if (memcmp(data, "Pushup", 6) == 0) {
          bot_intentional = 1;
          position = fsleep;

        }
        if (memcmp(data, "Bgetup", 6) == 0) {

          bot_intentional = 1;
        }
        if (memcmp(data, "Standbum", 8) == 0) {
          bot_intentional = 1;

        }
        if (memcmp(data, "Sitbum", 6) == 0) {
          bot_intentional = 1;

        }
        if (memcmp(data, "Fgetup", 6) == 0) {
          bot_intentional = 1;

        }

        int check = 1;
        if (Power_status) {
          if (memcmp(data, "Neutral", 7) == 0) {
            while (motion == 1) {
              usleep(1000);
            }
            if (bot_getup == 0) {
              motion = 1;
              //a.Movement1("/data/Neutral.bin");
              //a.Movement1(filename);
              Neutral();
              motion = 0;
            }
          }
          check = 1;
        }
        if (check == 1) {

          if (memcmp(data, "Neutral", 7) == 0) {
            //a.Movement1("/data/Neutral.bin");
            //a.Movement1(filename);
            Neutral();
            ALOGE("NEUTRAL");
          } else {
            if ((bot_getup == 0) && (position == neutral)) {
              while (motion == 1) {
                usleep(1000);
              }
              motion = 1;
              //a.Movement1(filename);
              Neutral();
              m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "motioncomplete");
              usleep(100000);

            }
          }
        }
        motion = 0;

        if (playingtemp == 0) {
          ledgreen();
        }
        if (bot_intentional == 1) {
          usleep(500000);
          if (i2c_hold == 1) {
            while (i2c_hold == 1)
              usleep(100);
          }
          i2c_hold = 1;
          mpu.reset(gyr_angle);
          last = myclock1();
          mpu.Gyro_data(gyr_data);
          i2c_hold = 0;

          usleep(25000);
        }
        m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "motioncomplete");
        if (memcmp(data, "Sit", 3) == 0) {
          position = sit;
        }
        if (memcmp(data, "Sitbum", 6) == 0) {
          bot_intentional = 0;
          position = sitbum;
        }
        if (memcmp(data, "Standbum", 8) == 0) {
          bot_intentional = 0;
          position = neutral;
        }
        if (memcmp(data, "Standup", 7) == 0) {
          bot_intentional = 0;
          position = neutral;
        }

        if (memcmp(data, "Bgetup", 6) == 0) {
          bot_intentional = 0;
          position = neutral;
        }
        if (memcmp(data, "Fgetup", 6) == 0) {
          bot_intentional = 0;
          position = sit;
        }
      } else if (power == motoroff) {
        m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BOT, "Please Power ON NINO");
      }

    }
    free(data);

  } else if (messageBoxID == LUCI_MESSAGEBOX_SIT) {
    if (position == sit) {
      m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_SIT, "1");
    } else if (position == neutral) {
      m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_SIT, "0");
    } else if (position == sitbum) {
      m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_SIT, "2");
    } else if (position == fsleep) {
      m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_SIT, "3");
    } else if (position == bsleep) {
      m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_SIT, "4");
    } else if (position == fsit) {
      m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_SIT, "5");
    }
    ALOGE("Position is: %d", position);
    ALOGE("Address: %d", LUCI_MESSAGEBOX_SIT);
  } else if (messageBoxID == LUCI_MESSAGEBOX_WAKEUP) {
    int datalen;
    char * data = (char * ) malloc(sizeof(char) * 10);
    if (data == NULL)
      return;
    m_luciHelper -> readRemoteMessage(LUCI_MESSAGEBOX_WAKEUP, data, datalen);
    ledblue();
    ALOGE("%c,%d", data[0], data[0]);
    if (data[0] == 1)
      system("LMPapp play /data/ding.mp3");
    else if (data[0] == 0)
      system("LMPapp play /data/dong.mp3");
    usleep(27000);
    ledgreen();
    free(data);
  } else if (messageBoxID == LUCI_MESSAGEBOX_POWER) {
    if (power == motoron) {
      m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_POWER, "1");
    }
    if (power == motoroff) {
      m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_POWER, "0");
    }
    ALOGE("POWER: %d", power);
    ALOGE("Address: %d", LUCI_MESSAGEBOX_POWER);

  } else if (messageBoxID == LUCI_MESSAGEBOX_APP) {
    char motions[250];
    a.Motion(motions);
    ALOGE("HELLO2 %d ", LUCI_MESSAGEBOX_APP);
    m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_APP, motions);
    ALOGE("HELLO3");

  } else if (messageBoxID == LUCI_MESSAGEBOX_BATTERYSTATUS) {
    if (battery.battery_cricitcal == 0)
      m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BATTERYSTATUS, "0");
    else
      m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_BATTERYSTATUS, "1");
  } else if (messageBoxID == LUCI_MESSAGEBOX_TEMPERATURE) {

    m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_TEMPERATURE, "0");
  } else if (messageBoxID == LUCI_MESSAGEBOX_PLAYSTATE) {

    char * data = (char * ) malloc(sizeof(char) * 10);
    int datalen;
    m_luciHelper -> readRemoteMessage(LUCI_MESSAGEBOX_PLAYSTATE, data, datalen);
    ALOGE("in player state message box ");
    if (memcmp(data, "0", 1) == 0) {
      ALOGE(" INside PlayState");
      music_play = 0;
      ALOGE(" play in message box ");
    } else if (memcmp(data, "2", 1) == 0) {
      music_play = 2;
      ALOGE(" pause in message box ");
    } else if (memcmp(data, "9", 1) == 0) {
      ALOGE(" Cloud playing some... ");
    } else if (memcmp(data, "8", 1) == 0) {
      ALOGE(" Cloud stops some shit... ");
    }

    free(data);
  } else if (messageBoxID == LUCI_MESSAGEBOX_ABOUTME) {
    //libreplayer->isPlaying(&isplay);
    if (playingtemp == 0) {
      ledblue();
      system("LMPapp play /data/hello_therev3.mp3");
      if (power == motoron) {
        ledgreen();
      } else {
        ledred();
      }
    }

    m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_ABOUTME, "Played About me");

  } else if (messageBoxID == LUCI_MESSAGEBOX_CLOUD_FETCH) {
    char * data = (char * ) malloc(sizeof(char) * 2048);
    memset(data, 0, sizeof(char) * 2048);
    Json::Reader reader;
    Json::Value root;
    Json::Value strVal;
    string password;
    string UserID;
    string urlpath;
    string fileName;
    string Type;
    string get = "/data/action/";
    string get1 = "/";
    int datalen, file_download, actual_download, ret;
    if (data) {
      m_luciHelper -> readRemoteMessage(LUCI_MESSAGEBOX_CLOUD_FETCH, data, datalen);

      ALOGE("Received Message Box 252 for Cloud data=%s", data);
      if (!reader.parse(data, root)) {
        ALOGE("ERROR: parseLogin ::parsing response failed ");
        free(data);
        return;
      }
      strVal = root.get("Type", "ERROR");
      Type = strVal.asCString();
      ALOGE(" type=%s", Type.c_str());
      if (Type.compare("ftp") != 0) {
        free(data);
        return;
      }
      strVal = root.get("Link", "ERROR");
      if (strVal.compare("ERROR") == 0) {
        free(data);
        return;
      }
      urlpath = strVal.asCString();
      vector < string > tokens;
      Tokenize(urlpath, tokens, ":");
      ALOGE("tokens size :%d---", tokens.size());
      vector < string > path;
      Tokenize(tokens[2], path, "/");
      ALOGE("path size :%d---", path.size());
      ALOGE(" link=%s", urlpath.c_str());
      strVal = root.get("fileName", "ERROR");
      if (strVal.compare("ERROR") == 0) {
        free(data);
        return;
      }
      fileName = strVal.asCString();
      ALOGE("filenamelink=%s", fileName.c_str());
      ALOGE("---path :%s ", path[1].c_str());
      get.append(fileName);
      get1.append(path[1]);
      get1.append("/");
      get1.append(fileName);
      ALOGE("filename path=%s", get.c_str());
      ALOGE("filename path=%s", get1.c_str());
      strVal = root.get("Username", "ERROR");
      if (strVal.compare("ERROR") == 0) {
        free(data);
        return;
      }
      UserID = strVal.asCString();
      ALOGE("username link=%s", UserID.c_str());
      strVal = root.get("Password", "ERROR");
      if (strVal.compare("ERROR") == 0) {
        free(data);
        return;
      }
      password = strVal.asCString();
      ALOGE("password link=%s", password.c_str());
      ret = FTPConnect(urlpath.c_str());
      if (!ret) {
        ALOGE("failed to connect server");
        m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_CLOUD_FETCH, "FTP_FAILURE");
        free(data);
        return;
      }
      ret = FTPLogin(UserID.c_str(), password.c_str());
      if (!ret) {
        ALOGE("failed to login");
        m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_CLOUD_FETCH, "FTP_FAILURE");
        free(data);
        return;
      }
      ret = FTPGet(get.c_str(), get1.c_str(), 'I', 0);
      if (!ret) {
        ALOGE("failed to fetch file");
        m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_CLOUD_FETCH, "FTP_FAILURE");
        free(data);
        return;
      }
      FILE * file = fopen("/data/action/downloadLinks.txt", "r");
      char line[100];
      // ALOGE("before reading file");
      file_download = 0;
      actual_download = 0;
      while (fgets(line, sizeof line, file) != NULL) {
        get.assign("/data/action/");
        string str(line);
        str.erase(str.size() - 1, str.size());
        get.append(str);
        //get.append(".bin");
        get1.assign("/");
        get1.append(path[1]);
        get1.append("/");
        get1.append(str);
        //get1.append(".bin");
        ALOGE("store %s", get.c_str());
        ALOGE("get %s", get1.c_str());
        file_download++;
        ret = FTPGet(get.c_str(), get1.c_str(), 'I', 0);
        if (!ret) {
          ALOGE("failed to fetch file=%s", get1.c_str());

        } else
          actual_download++;
      }
      // ALOGE("after reading file");
      ret = FTPQuit();
      if (!ret) {
        ALOGE("failed to quit server");
        m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_CLOUD_FETCH, "FTP_FAILURE");
        free(data);
        return;
      }
      m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_CLOUD_FETCH, "FTP_SUCCESS");
      free(data);
      fclose(file);
    } else
      ALOGE("failed to allocate memory");

  }
  /*else if(messageBoxID == LUCI_MESSAGEBOX_I2C_READ)
	  {
	  int ret;
	////sumuk addded for cloud
	char FTPHostURL [100];
	//char FTPHostURL [100]="ftp://172.16.1.97";
	char *ptrFTPHostURL= &FTPHostURL[0];
	char FTPLoginID [50]="ftp";
	char *ptrFTPLoginID=&FTPLoginID[0];
	char FTPLoginPassword[50] = "ftp";
	char *ptrFTPLoginPassword=&FTPLoginPassword[0];
	// ptrFTPHostURL = "ftp://speedtest.tele2.net";
	// ptrFTPLoginID = "anonymous";
	// ptrFTPLoginPassword="anonymous";

	////sumuk added

	char *data = (char *) malloc(sizeof(char) *128);
	memset(data,0,sizeof(char) *128);
	int datalen;
	int len1=strlen(data);
	m_luciHelper->readRemoteMessage(LUCI_MESSAGEBOX_I2C_READ,data,datalen);





	ALOGE("Received Message Box 253 for Cloud integration ip");
	snprintf( FTPHostURL,datalen+1,"%s",data);
	//ALOGE("Datalength=%d",datalen);
	//ALOGE("data len=%d",len1);
	ALOGE("Login server path=%s",FTPHostURL);
	ret = FTPConnect(ptrFTPHostURL);
	ALOGE("After connect ftp");
	if (!ret)
	{
	ALOGE("failed to connect server");
	m_luciHelper->writeRemoteMessage(LUCI_MESSAGEBOX_I2C_READ,"failed to connect server");
	return;
	}
	ret = FTPLogin(ptrFTPLoginID,ptrFTPLoginPassword);
	if (!ret)
	{
	ALOGE("failed to login");
	m_luciHelper->writeRemoteMessage(LUCI_MESSAGEBOX_I2C_READ,"failed to login");
	return;
	}
	ret=FTPGet("/data/500.bin","/1.bin",'A',0);
	if(!ret)
	{
	ALOGE("failed to fetch file");
	m_luciHelper->writeRemoteMessage(LUCI_MESSAGEBOX_I2C_WRITE,"failed to fetch file");
	return;
	}
	ret = FTPQuit();
	if (!ret)
	{
	ALOGE("failed to quit server");
	m_luciHelper->writeRemoteMessage(LUCI_MESSAGEBOX_I2C_WRITE,"failed to Quit server");
	return;
	}
	std::vector<std::string> luci_client::stringtoken(char *str,char *del )
	{
	std::vector<std::string> strvec;
	char *p;
	p = strtok (str,del);
	while (p!= NULL)
	{
	//ALOGE("%s\n",p);
	strvec.push_back(p);
	p = strtok (NULL, del);
}
return strvec;
}
}*/
  else if (messageBoxID == LUCI_MESSAGEBOX_UART_WRITE) {
    ALOGE("Received Message Box 252 for Robotic ARM");
    long now = gettime();
    int len;
    char * data = (char * ) malloc(sizeof(char) * 1023);
    m_luciHelper -> readRemoteMessage(LUCI_MESSAGEBOX_UART_WRITE, data, len);
    ALOGE("Luci packet length=%d", len);
    pc_data_parser(data, m_luciHelper);
    ALOGE("time spent in decoding and encoding packet=%d", gettime() - now);
    free(data);
  } else if (messageBoxID == LUCI_MESSAGEBOX_FNAME) {
    ALOGE("in fname mbox");
    char * data = (char * ) malloc(sizeof(char) * 1024);
    int len, i = 0, data_len = 0;
    char filename[50];
    m_luciHelper -> readRemoteMessage(LUCI_MESSAGEBOX_FNAME, data, len);
    ALOGE("length=%d", len);

    if (memcmp(data, "CLEAN", 5) == 0) {
      system("rm -rf /data/action/*");
      usleep(20000);
      ALOGE("CLEAN DATA");
    } else {
      while (i < 46) {
        ALOGE("data=%c,position=%d", data[i], i);
        if (data[i] == 58) {
          filename[i] = '\0';
          break;
        } else {
          filename[i] = data[i];
          i++;
        }
      }
      ALOGE("i value=%d", i);

      if (i == 46)
        filename[i] = '\0';
      i++;

      ALOGE("filename=%s", filename);
      uint8_t da_l = 0, da_h = 0;
      da_l = data[i];
      i++;
      da_h = data[i];
      i++;
      data_len = (da_h << 8) + da_l;
      ALOGE("data_len=%d", data_len);
      int length = strlen(filename) + 1;
      FILE * write_ptr;
      char filename1[50] = {
        47,
        'd',
        'a',
        't',
        'a',
        47,
        'a',
        'c',
        't',
        'i',
        'o',
        'n',
        47,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0
      };
      snprintf( & filename1[13], length, "%s", filename);
      ALOGE("filename=%s", filename1);
      write_ptr = fopen(filename1, "wb"); // w for write, b for binary
      if (write_ptr == NULL) {
        m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_FNAME, "FNAME FAILURE");
        ALOGE("content:OPEN FAILED");
      } else {
        ALOGE("content:OPEN SUCCESS");
        int ret = fwrite( & data[i], sizeof(uint8_t) * data_len, 1, write_ptr);
        if (ret != 1)
          m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_FNAME, "FNAME FAILURE");
        else
          m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_FNAME, "FNAME SUCCESS");
        //fputs("This is c programming.",write_ptr);
        fclose(write_ptr);
      }
    }
    free(data);
  }

}

std::vector < std::string > stringtoken(char * str, char * del) {
  std::vector < std::string > strvec;
  char * p;
  p = strtok(str, del);
  while (p != NULL) {
    //ALOGE("%s\n",p);
    strvec.push_back(p);
    p = strtok(NULL, del);
  }
  return strvec;
}

void poweroff() {
  int file;
  uint8_t buffer[3];
  if (i2c_hold == 1) {
    while (i2c_hold == 1)
      usleep(5000);
  }
  i2c_hold = 1;
  if ((file = open(i2c, O_RDWR)) < 0)
    ALOGE("error in opening the /dev/i2c file");
  else {
    if (ioctl(file, I2C_SLAVE_FORCE, I2C_PORT_EXPANDER_ADDR) < 0) {
      ALOGE("port expander error \n");
    }
    if (write(file, buffer, 3) != 3) {
      ALOGE("Port expander not written\n");
    }
    buffer[0] = 0x02;
    buffer[1] = 0x00;
    buffer[2] = 0x80;
    if (ioctl(file, I2C_SLAVE_FORCE, I2C_PORT_EXPANDER_ADDR) < 0) {
      printf("port expander error ");
    }
    if (write(file, buffer, 3) != 3) {
      ALOGE("Port expander not written\n");
    }
    close(file);
  }
  i2c_hold = 0;
}

void poweron() {
  int file;
  uint8_t buffer[3];
  if (i2c_hold == 1) {
    while (i2c_hold == 1)
      usleep(5000);
  }
  i2c_hold = 1;
  if ((file = open(i2c, O_RDWR)) < 0)
    ALOGE("error in opening the /dev/i2c file");
  else {
    if (ioctl(file, I2C_SLAVE_FORCE, I2C_PORT_EXPANDER_ADDR) < 0) {
      ALOGE("port expander error \n");
    }
    if (write(file, buffer, 3) != 3) {
      ALOGE("Port expander not written\n");
    }
    buffer[0] = 0x02;
    buffer[1] = 0xFF;
    buffer[2] = 0xDF;
    if (ioctl(file, I2C_SLAVE_FORCE, I2C_PORT_EXPANDER_ADDR) < 0) {
      ALOGE("port expander error ");
    }
    if (write(file, buffer, 3) != 3) {
      ALOGE("Port expander not written\n");
    }
    close(file);
  }
  i2c_hold = 0;
}

void ledred() {
  if (LEDDEVICE == 1) {
    ledcolor(255, 0, 0);
    usleep(20000);
  } else if (LEDDEVICE == 0) {
    int file;
    if (i2c_hold == 1) {
      while (i2c_hold == 1)
        usleep(5000);
    }
    i2c_hold = 1;
    if ((file = open(i2c, O_RDWR)) < 0)
      ALOGE("error in opening the /dev/i2c file");
    else {

      if (ioctl(file, I2C_SLAVE_FORCE, 0x60) < 0)
        ALOGE("error in led i2c");
      else {
        uint8_t buffer1[4] = {
          0x16,
          0x45,
          0x51,
          0x14
        };
        if (write(file, buffer1, 4) != 4)
          ALOGE("error led data");
      }
      close(file);
    }
    i2c_hold = 0;
  }
}

int led_off() {
  if (LEDDEVICE == 1) {
    ledcolor(0, 0, 0);
    usleep(20000);
  } else if (LEDDEVICE == 0) {
    int file;
    if ((file = open(i2c, O_RDWR)) < 0)
      return -1;
    else {

      if (ioctl(file, I2C_SLAVE_FORCE, 0x60) < 0)
        return -1;
      else {
        uint8_t buffer1[4] = {
          0x16,
          0x55,
          0x55,
          0x55
        };
        if (write(file, buffer1, 4) != 4)
          return -1;
      }
      close(file);
    }
  }
  return 0;
}

void ledgreen() {
  if (LEDDEVICE == 1) {
    ledcolor(0, 0, 255);
    usleep(20000);
  } else if (LEDDEVICE == 0) {

    int file;
    if (i2c_hold == 1) {
      while (i2c_hold == 1)
        usleep(5000);
    }
    i2c_hold = 1;
    if ((file = open(i2c, O_RDWR)) < 0)
      ALOGE("error in opening the /dev/i2c file");
    else {
      if (ioctl(file, I2C_SLAVE_FORCE, 0x60) < 0)
        ALOGE("error ");
      else {
        uint8_t buffer1[4] = {
          0x16,
          0x51,
          0x14,
          0x45
        };
        if (write(file, buffer1, 4) != 4)
          ALOGE("error");
      }
      close(file);
    }
    i2c_hold = 0;
  }
}

void ledblue() {
  if (LEDDEVICE == 1) {
    ledcolor(0, 255, 0);
    usleep(20000);
  } else if (LEDDEVICE == 0) {
    int file;
    if (i2c_hold == 1) {
      while (i2c_hold == 1)
        usleep(5000);
    }
    i2c_hold = 1;
    if ((file = open(i2c, O_RDWR)) < 0)
      ALOGE("error in opening the /dev/i2c file");
    else {

      if (ioctl(file, I2C_SLAVE_FORCE, 0x60) < 0)
        ALOGE("error ");
      else {
        uint8_t buffer1[4] = {
          0x16,
          0x14,
          0x45,
          0x51
        };
        if (write(file, buffer1, 4) != 4)
          ALOGE("error");
      }
      close(file);
    }
    i2c_hold = 0;
  }
}

static int dmr_interface_type;

bool ginitialized = false;

void setDmrInterfaceType() {

  sp < IYani > admryani;
  int wlanstate = 0, ethstate = 0, p2pstate = 0;

  AGAIN:
    admryani = IYani::getInstance();
  if (admryani == NULL) {
    ALOGE("In LibreDmr, FAILED TO CREATE INSTANCE OF YANI");
    sleep(1);
    goto AGAIN;
  }

  admryani -> getNetworkStatus(static_cast < int > (IFACE_WLAN0), & wlanstate);
  if (wlanstate == 1) {
    dmr_interface_type = 1; // wlan0
    return;
  }
  admryani -> getNetworkStatus(static_cast < int > (IFACE_ETH0), & ethstate);
  if (ethstate == 1) {
    dmr_interface_type = 9; // eth0
    return;
  }

  admryani -> getNetworkStatus(static_cast < int > (IFACE_P2P), & p2pstate);
  if (p2pstate == 1) {
    dmr_interface_type = 2; // p2p0
    return;
  }

}
sp < IMediaPlayer > libreplayer = NULL;

BOOL avTransportActionListener(CgUpnpAction * action);
BOOL connectionManagerActionListener(CgUpnpAction * action);
BOOL renderingControlActionListener(CgUpnpAction * action);
BOOL qPlayActionListener(CgUpnpAction * action);
void sendRCVariables(CgUpnpService * service);
void sendAVTVariables(CgUpnpService * service);
void sendCMVariables(CgUpnpService * service);
int getDeviceMacAddress(uint8_t * , char * );

void sendBYEBYE() {
  ALOGE("----sending bye bye----");
  cg_upnp_device_byebye(dev);
  cg_upnp_device_advertiser_stop(dev);
}

void sendALIVE() {
  ALOGE("----announcing again----");
  cg_upnp_device_announce(dev);

  /**** Advertiser ****/
  cg_upnp_device_advertiser_start(dev);
}
void restartDMR() {

  if (wacTriggered)
    return;

  ALOGE("----sending bye bye----");
  cg_upnp_device_byebye(dev);
  sleep(2);
  /**** Announce ****/
  ALOGE("----announcing again----");
  cg_upnp_device_announce(dev);

  /**** Advertiser ****/
  cg_upnp_device_advertiser_start(dev);

  //pthread_exit(NULL);
  //return 0;

}

BOOL ACtionListener(CgUpnpAction * action) {

  if (!doRespond)
    return FALSE;

  CgUpnpService * service;
  bool result;

  service = cg_upnp_action_getservice(action);

  if (cg_strcmp(cg_upnp_service_getservicetype(service), "urn:schemas-upnp-org:service:RenderingControl:1") == 0) {
    return renderingControlActionListener(action);
  } else
  if (cg_strcmp(cg_upnp_service_getservicetype(service), "urn:schemas-upnp-org:service:AVTransport:1") == 0) {

    return avTransportActionListener(action);
  } else
  if (cg_strcmp(cg_upnp_service_getservicetype(service), "urn:schemas-upnp-org:service:ConnectionManager:1") == 0) {

    return connectionManagerActionListener(action);
  } else
  if (cg_strcmp(cg_upnp_service_getservicetype(service), "urn:schemas-tencent-com:service:QPlay:1") == 0) {

    return qPlayActionListener(action);
  }

  return FALSE;
}

void sendInitialStateVariableValues(CgUpnpService * service) {
  if (cg_strcmp(cg_upnp_service_getservicetype(service), "urn:schemas-upnp-org:service:RenderingControl:1") == 0)
    sendRCVariables(service);
  else if (cg_strcmp(cg_upnp_service_getservicetype(service), "urn:schemas-upnp-org:service:AVTransport:1") == 0)
    sendAVTVariables(service);
  else if (cg_strcmp(cg_upnp_service_getservicetype(service), "urn:schemas-upnp-org:service:ConnectionManager:1") == 0)
    sendCMVariables(service);

}

void dmrDEinit() {
  ALOGE("@@@@@@@ DMRDEinit() got called====\n");
  if (!ginitialized) {
    ALOGE("DMR not initialized return");
    return;
  }
  ginitialized = false;
  if (libreplayer != NULL) {
    libreplayer -> stop();
    libreplayer -> reset();
  }

  cg_upnp_device_stop(dev);
  m_Timer -> stopTimerThread();
  cg_upnp_device_delete(dev); //clear happens inside delete
  //cg_upnp_device_clear(dev);//no need of this
  cg_mutex_delete(globalCGMutex);
  m_Timer = NULL;
  globalCGMutex = NULL;
  cg_set_mutex(NULL);
  dev = NULL;
  ALOGE("====dmrDEinit() exit\n");
}

int gpio_export() {
  int fd;
  fd = open("sys/class/gpio/export", O_WRONLY);
  if (fd < 0) {
    ALOGE("gpio/export");
    return fd;
  }

  write(fd, "29", 3);
  close(fd);

  return 0;
}

int gpio_unexport() {
  int fd;

  fd = open("sys/class/gpio/unexport", O_WRONLY);
  if (fd < 0) {
    ALOGE("gpio/export");
    return fd;
  }

  write(fd, "29", 3);
  close(fd);
  return 0;
}

int gpio_set_dir() {
  int fd;

  fd = open("sys/class/gpio/gpio29/direction", O_WRONLY);
  if (fd < 0) {
    ALOGE("gpio/direction");
    return fd;
  }

  write(fd, "in", 3);

  close(fd);
  return 0;
}

int gpio_set_edge() {
  int fd;

  fd = open("sys/class/gpio/gpio29/edge", O_WRONLY);
  if (fd < 0) {
    ALOGE("gpio/set-edge");
    return fd;
  }

  write(fd, "falling", 9);
  close(fd);
  return 0;
}

int gpio_fd_open() {
  int fd;
  fd = open("sys/class/gpio/gpio29/value", O_RDONLY);
  if (fd < 0) {
    ALOGE("gpio/fd_open");
  }
  return fd;
}

int gpio_fd_close(int fd) {
  return close(fd);
}

float read_motor_voltage(int & error, struct motor_value * nino_value) {
  int checking_flag=1;
  int i, j, value, CommStatus, voltage_address = 42, present, error_value;
  int num_motor = TOTAL_MOTOR;
  float average = 0;
  error = 0;
  float nu_of_motor = 20;
  int count = 0;
  dx_set_baud_230400();
  for (i = 10 - 1; i >= 0; i--) {
    count = 0;
    present = dxl_read_byte(i + 1, voltage_address);
    error_value = dxl_get_rxpacket_error_byte();
    ALOGE("***********************************");
    ALOGE("Motor id:%d and it's voltage = %d\n", i + 1, present);
    CommStatus = dxl_get_result();
    if (CommStatus == COMM_RXSUCCESS) {
      nino_value -> voltage_value[i] = present;
      nino_value -> error_byte[i] = error_value;
      if (error_value)
        error = error_value;
      average += present;
    } else {
      ALOGE("ERROR IN %d MOTOR", i + 1);
      average += 145;
      ALOGE("Added 145 because motor didn't respond");
    }
  }
  average = average / 10.0;
  ALOGE("device Motor voltage = %f\n",average);
  return average;

}

void dmrinit() {
  CgUpnpService * service;
  char * deviceName;
  char presentationURL[32 + 8];
  uint8_t macaddr[6];
  char ipaddr[32];
  char uuidBuf[128 + 8];
  ALOGE("@@@@@@@DMRinit()====\n");
  if (GetEnvItemByID(ENV_DLNA_ConnClosed_ID, (unsigned char * ) conn_closed) != 0)
    ALOGE("Couldnt read the env item DLNA_ConnClosed ");

  ALOGE("the value of the env is %s", conn_closed);

  globalCGMutex = cg_mutex_new();
  cg_set_mutex(globalCGMutex);
  setDmrInterfaceType(); // for getting the active interface type
  //if(!ginitialized){
  {
    Failsafestart: if (!dev) {
      // Creating Upnp Device
      dev = cg_upnp_device_new();
    }
    // Loading DDD.xml
    bool fileread = cg_upnp_device_loaddescriptionfile(dev, "/system/usr/description.xml");

    if (!fileread) {
      ALOGE("----- failed to read description file retrying after 2 sec ----\n");
      usleep(200000);
      cg_upnp_device_delete(dev);
      dev = NULL;
      goto Failsafestart;
    }
    //set friendly name using mac address

    getDeviceMacAddress(macaddr, ipaddr);
    //char *pNamebuf = fw_getenv(name);
    char pNamebuf[64];
    int status = GetEnvItemByID(ENV_FriendlyName_ID, (unsigned char * ) pNamebuf);
    if (0 != status)
      ALOGE("Envitem returned failed!!!\n");

    deviceName = (char * ) malloc(100);
    if (pNamebuf[0] == NULL)
      sprintf(deviceName, "LibreSync%02x%02x%02x%02x%02x%02x\n", macaddr[0], macaddr[1], macaddr[2], macaddr[3], macaddr[4], macaddr[5]);
    else
      sprintf(deviceName, "%s", pNamebuf);
    ALOGE("---->DeviceName:= %s", deviceName);

    //char * uuid = fw_getenv("uuid");
    char uuid[140];
    status = GetEnvItemByID(ENV_uuid_ID, (unsigned char * ) uuid);
    if (0 != status)
      ALOGE("Envitem returned failed!!!\n");

    if (uuid[0] == NULL) {

      cg_upnp_device_updateudn(dev);
      char * udn = (char * ) cg_upnp_device_getudn(dev);
      //save_env_item("uuid",udn);
      int status = SetEnvItemByID(ENV_uuid_ID, (unsigned char * ) udn);
      if (0 != status)
        ALOGE("ENVitems Writing Failed!!!");
    } else {
      cg_upnp_device_setudn(dev, uuid);
    }
    cg_upnp_device_setfriendlyname(dev, deviceName);
    sprintf(presentationURL, "http://%s", ipaddr);
    cg_upnp_device_setpresentationurl(dev, presentationURL);
    if (deviceName != NULL)
      free(deviceName);

    // setting UPNP parameters

    // Loading Rendering control xml
    service = cg_upnp_device_getservicebyexacttype(dev, "urn:schemas-upnp-org:service:RenderingControl:1");
    if (service != NULL) {
      fileread = cg_upnp_service_loaddescriptionfile(service, "/system/usr/RenderingControl.xml");
      if (!fileread)
        ALOGE("----loding rendering.xml failed ----\n");
    }

    // Loading AVTransport xml
    service = cg_upnp_device_getservicebyexacttype(dev, "urn:schemas-upnp-org:service:AVTransport:1");
    if (service != NULL) {
      fileread = cg_upnp_service_loaddescriptionfile(service, "/system/usr/AVTransport.xml");
      if (!fileread)
        ALOGE("----reading avt.xml failed ---\n");
    }
    //Loading Connectionmanager xml
    service = cg_upnp_device_getservicebyexacttype(dev, "urn:schemas-upnp-org:service:ConnectionManager:1");
    if (service != NULL) {
      fileread = cg_upnp_service_loaddescriptionfile(service, "/system/usr/ConnectionManager.xml");
      if (!fileread)
        ALOGE("----loadinf connec.xml failed ---\n");
    }
    //Loading Qplay xml
    service = cg_upnp_device_getservicebyexacttype(dev, "urn:schemas-tencent-com:service:QPlay:1");
    if (service != NULL)
      cg_upnp_service_loaddescriptionfile(service, "/system/usr/QPlay.xml");

    //setting application callback
    cg_upnp_device_setactionlistener(dev, ACtionListener);

    cg_upnp_device_setsubscribelistener(sendInitialStateVariableValues);

    // start of advertismentw
    cg_upnp_device_start(dev);

    if (libreplayer == NULL) {
      sp < IBinder > binder = defaultServiceManager() -> getService(String16("media.player"));
      sp < IMediaPlayerService > service1 = interface_cast < IMediaPlayerService > (binder);

      if (service1 != NULL) {
        ALOGE(" Got the pointer of Mediaplayerservice ");
      }

      libreplayer = service1 -> create(getpid(), & playbackcomplete, 0);
    }
    ginitialized = true;
  }

  m_Timer = new PlayBackTimer(libreplayer);
  m_Timer -> run();

}

int getDeviceMacAddress(uint8_t * data, char * ipaddress) {
  char buf[8192] = {
    0
  };
  struct ifconf ifc = {
    0
  };
  struct ifreq * ifr = NULL;
  int sck = 0;
  int nInterfaces = 0;
  int i = 0;
  char macp[19];
  struct ifreq * item;
  struct sockaddr * addr;

  /* Get a socket handle. */
  sck = socket(PF_INET, SOCK_DGRAM, 0);
  if (sck < 0) {
    perror("socket");
    return 1;
  }

  /* Query available interfaces. */
  ifc.ifc_len = sizeof(buf);
  ifc.ifc_buf = buf;
  if (ioctl(sck, SIOCGIFCONF, & ifc) < 0) {
    __android_log_print(ANDROID_LOG_ERROR, "Test", "SIOCGIFCONF error");
    close(sck);
    return 1;
  }

  /* Iterate through the list of interfaces. */
  ifr = ifc.ifc_req;
  nInterfaces = ifc.ifc_len / sizeof(struct ifreq);

  for (i = 0; i < nInterfaces; i++) {
    item = & ifr[i];

    addr = & (item -> ifr_addr);
    char * ip = inet_ntoa(((struct sockaddr_in * ) & item -> ifr_addr) -> sin_addr);
    //strcpy(ipaddress,ip);
    /* Get the MAC address */
    if (ioctl(sck, SIOCGIFHWADDR, item) < 0) {
      __android_log_print(ANDROID_LOG_ERROR, "Test", "SIOCGIFHWADDR error");
      close(sck);
      return 1;
    }
    if (dmr_interface_type == 1) { // wifi interface
      if (strcmp(item -> ifr_name, "wlan0") == 0) {
        __android_log_print(ANDROID_LOG_ERROR, "Test", "====@DMR wlan0 is active@====");
        data[0] = (unsigned char) item -> ifr_hwaddr.sa_data[0];
        data[1] = (unsigned char) item -> ifr_hwaddr.sa_data[1];
        data[2] = (unsigned char) item -> ifr_hwaddr.sa_data[2];
        data[3] = (unsigned char) item -> ifr_hwaddr.sa_data[3];
        data[4] = (unsigned char) item -> ifr_hwaddr.sa_data[4];
        data[5] = (unsigned char) item -> ifr_hwaddr.sa_data[5];
        strcpy(ipaddress, ip);
      }
    } else if (dmr_interface_type == 2) { //p2p interface
      if (strcmp(item -> ifr_name, "p2p0") == 0) {
        __android_log_print(ANDROID_LOG_ERROR, "Test", "====@DMR P2P is active@====");
        data[0] = (unsigned char) item -> ifr_hwaddr.sa_data[0];
        data[1] = (unsigned char) item -> ifr_hwaddr.sa_data[1];
        data[2] = (unsigned char) item -> ifr_hwaddr.sa_data[2];
        data[3] = (unsigned char) item -> ifr_hwaddr.sa_data[3];
        data[4] = (unsigned char) item -> ifr_hwaddr.sa_data[4];
        data[5] = (unsigned char) item -> ifr_hwaddr.sa_data[5];
        strcpy(ipaddress, ip);
      }
    } else if (dmr_interface_type == 9) { // ethernet inetrface
      if (strcmp(item -> ifr_name, "eth0") == 0) {
        __android_log_print(ANDROID_LOG_ERROR, "Test", "====@DMR eth0 is active@====");
        data[0] = (unsigned char) item -> ifr_hwaddr.sa_data[0];
        data[1] = (unsigned char) item -> ifr_hwaddr.sa_data[1];
        data[2] = (unsigned char) item -> ifr_hwaddr.sa_data[2];
        data[3] = (unsigned char) item -> ifr_hwaddr.sa_data[3];
        data[4] = (unsigned char) item -> ifr_hwaddr.sa_data[4];
        data[5] = (unsigned char) item -> ifr_hwaddr.sa_data[5];
        strcpy(ipaddress, ip);
      }
    } else { // without any interface
      __android_log_print(ANDROID_LOG_ERROR, "Test", "no interfaces active");
      data[0] = 0x94;
      data[1] = 0xd7;
      data[2] = 0x71;
      data[3] = 0x1b;
      data[4] = 0x47;
      data[5] = 0xf9;
    }
  }
  close(sck);
  return 0;
}
void DmrStart::stop_and_start() {
  char s[30];
  ALOGE("...stop_and_start()...");
  sprintf(s, "%d", LUCI_ERROR);
  if (!ginitialized) {
    ALOGE("DMR not initialized return");
    return;
  }
  if (libreplayer != NULL) {
    libreplayer -> stop();
    libreplayer -> reset();
  }
  #ifdef HT_REQUIRED
  cg_upnp_device_byebye(dev);
  ALOGE("----announcing again----");
  cg_upnp_device_announce(dev);
  #else
  cg_upnp_device_set_deinit_flag(TRUE);
  cg_upnp_device_stop(dev);
  usleep(2000 * 1000);
  cg_upnp_device_start(dev);
  ALOGE("...DMR restarted...");
  #endif
  sprintf(s, "%d", LUCI_SUCESS);
  if (m_luciHelper)
    m_luciHelper -> writeRemoteMessage(LUCI_MESSAGEBOX_DMR_RESTART, s);
}

void DmrStart::stop() {
  #if 0
  cg_upnp_device_byebye(dev);
  #endif
  stopOnWacTrigger();
}

extern void DisconnectSource();

static void sig_handler_usr1(int sign) {
  ALOGE("DMR Got signal %d from LibreManager.\n", sign);
  wacTriggered = true;
  dmrDEinit();

  //send a signal back to libre manager to indicate kill success
  char command[50];
  char * libreManagerPID = (char * ) malloc(8 * sizeof(char));

  //	int status=GetEnvItemByID(ENV_LibreManagerPId_ID,(unsigned char*)libreManagerPID);

  if (property_get("LibreManagerPId", libreManagerPID, NULL) <= 0)
    ALOGE("LibreManagerPID property_get returned failed!!!\n");
  else {
    /* if(cg_strlen(libreManagerPID) <= 0)     // Hack : LibreManagerPID returned is NULL,so reading ENV again
       {
       ALOGE("----LibremanagerPId from env is : %s so reading it again -----",libreManagerPID);
       int status=GetEnvItemByID(ENV_LibreManagerPId_ID,(unsigned char*)libreManagerPID);
       if(0 != status)
       ALOGE("LibreManagerPID Envitem returned failed!!!\n");
       }*/

    if (cg_strlen(libreManagerPID) > 0) {
      ALOGE("----Libremanager pid in sig_handler_usr1  : %s -----", libreManagerPID);
      sprintf(command, "kill -s USR1 %s", libreManagerPID);
      system(command);
    }
  }

  if (libreManagerPID)
    free(libreManagerPID);

  DisconnectSource();
  IPCThreadState::self() -> stopProcess(true);
  return;
}

void torquecontrol(uint8_t value) {
  int i;
  dxl_set_txpacket_id(BROADCAST_ID);
  dxl_set_txpacket_instruction(INST_SYNC_WRITE);
  dxl_set_txpacket_parameter(0, 24);
  dxl_set_txpacket_parameter(1, 1);
  for (i = 0; i < 20; i++) {

    if (i < 12) {
      dxl_set_txpacket_parameter(2 + 2 * i, i + 1);
      dxl_set_txpacket_parameter(2 + 2 * i + 1, 1);
    } else if (i >= 12) {
      dxl_set_txpacket_parameter(2 + 2 * i, i + 1);
      dxl_set_txpacket_parameter(2 + 2 * i + 1, value);
    }
  }
  dxl_set_txpacket_length((1 + 1) * 20 + 4);
  dx_set_baud_230400();
  dxl_txrx_packet();

}

void * Actionfile(void * arg) {
  ALOGE("inside aque thread");
  struct prams * action;
  char filename[10];
  action = (struct prams * ) arg;
  int mposition;
  itoa(action -> filenu, filename, 10);
  motion = 1;
  libreplayer -> getCurrentPosition( & mposition);
  ALOGE("action time difference = %d",mposition-action->time_stamp);
  
  if (mposition - action -> time_stamp < 200) {
    
    if (!bot_getup) // bot_getup=0
    {
      a.Movement(filename, strlen(filename) + 1, action -> speed);
      ALOGE("PLAYMOTION %d", playmotion);
    }
  }
  motion = 0;
  return (0);
}

void * Sharp(void * arg) {
  if (Sharp_status) {
    IR Irsensor;
    int res, i, j;
    float distance;
    volatile float dis_mov = 0;
    volatile float moving_average[5] = {
      63,
      63,
      63,
      63,
      63
    };
    Irsensor.IRInit();
    Irsensor.IRReset();

    while (1) {
      #ifdef NINOV3
      ALOGE("Sharp_status && WALKA: %d && %d",Sharp_status,WALKA);
      if (Sharp_status && WALKA) {
        sleep(1); //1 second
        if ((res = Irsensor.read_distance( & distance)) < 0) {
          ALOGE("Cannot get pressure\n");
        } else {

          dis_mov = 0;
          for (j = 4; j > 0; j--)
            moving_average[j] = moving_average[j - 1];
          moving_average[0] = distance;

          ALOGE("distance = %g cm\n", moving_average[0]);
          for (i = 0; i < 5; i++) {
            //ALOGE("moving average value is %g\n",moving_average[i]);
            dis_mov += moving_average[i];
          }
          //ALOGE("the value of dist move before is %g cm\n",dis_mov);
          dis_mov = dis_mov / 5.0;
          //ALOGE("the value of dist move is %g cm\n",dis_mov);

          if ((dis_mov < 25) && (dis_mov > 10)) {

            system("LUCI_local 245 Walkstop");
            ALOGE("value of dist detected is  %g cm", dis_mov);
            WALKA = 0;
            if (cloud_response == 0) {
              for (i = 0; i < 5; i++)
                moving_average[i] = 63;
              system("LMPapp play /data/obstacle.mp3");
            }
            sleep(1); //1second

          }
        }

        //			}
        /*			else
        			{
        			usleep(100000);
        			}
         */
      } else {
        sleep(1); //1second
      }
      #else
      ALOGE("Sharp_data:%d", Sharp_status);
      if (Sharp_status) {
        usleep(200000);
        if ((res = Irsensor.read_distance( & distance)) < 0) {
          ALOGE("Cannot get pressure\n");
        } else {
          dis_mov = 0;
          for (j = 4; j > 0; j--)
            moving_average[j] = moving_average[j - 1];
          moving_average[0] = distance;

          ALOGE("distance = %g cm\n", moving_average[0]);
          for (i = 0; i < 5; i++) {
            dis_mov += moving_average[i];
          }
          dis_mov = dis_mov / 5.0;

          if ((dis_mov < 100) && (dis_mov > 20)) {
            ALOGE("value of dist detected is  %g cm", dis_mov);
            for (i = 0; i < 5; i++)
              moving_average[i] = 63;
            ALOGE("performing action");
            nina_namastes();
            usleep(1000000); //1second

          }
        }

      } else {
        usleep(1000000); //1second
      }
      #endif
    }
    Irsensor.IRclose();
  } //        End ofSharp_status
  return 0;
}

void * Distance(void * arg) {
  ALOGE("STARTING TOF THREAD");
  #ifdef NINOV3
  if (Tof_status) {
    VL53L0X * sensor = new VL53L0X();
    if (!sensor -> openVL53L0X()) {
      ALOGE("Unable to open VL53L0X");
      exit(-1);
    }
    sensor -> init();
    sensor -> setTimeout(1000);
    #if defined LONG_RANGE
    // lower the return signal rate limit (default is 0.25 MCPS)
    sensor -> setSignalRateLimit(0.1);
    // increase laser pulse periods (defaults are 14 and 10 PCLKs)
    sensor -> setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 18);
    sensor -> setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 14);
    #endif

    #if defined HIGH_SPEED
    // reduce timing budget to 20 ms (default is about 33 ms)
    sensor -> setMeasurementTimingBudget(15000);
    #elif defined HIGH_ACCURACY
    // increase timing budget to 200 ms
    sensor -> setMeasurementTimingBudget(200000);
    #endif

    while (1) {
      if (Tof_status) {

        int distance = sensor -> readRangeSingleMillimeters();
        if ((distance < 400) && (distance > 50)) {
          if (WALKA) // ||WALKB
          {
            system("LUCI_local 245 Walkstop");
            walk_stop = 0;
            if (cloud_response == 0)
              system("LMPapp play /data/obstacle.mp3");
            usleep(1000000);
          }
        }
        if (sensor -> timeoutOccurred()) {
          ALOGE("Sensor timeout!\n");
        } else {
          if (distance > 1500) {
            ALOGE("\nDistance: %5d mm ", distance);
            usleep(300000);
          } else
            ALOGE("\nDistance: %5d mm ", distance);
        }
      } else {
        usleep(1000000);
      }
    }
    ALOGE("\n\n");
    sensor -> closeVL53L0X();
  } //ifcond
  return (0);
  #else
    ALOGE("Checking TOF SENSOR STATUS before %d",Tof_status);
     if (Tof_status) {
    ALOGE("Checking TOF SENSOR STATUS after %d",Tof_status);
    VL53L0X * sensor = new VL53L0X();
    if (!sensor -> openVL53L0X()) {
      ALOGE("Unable to open VL53L0X");
      exit(-1);
    }
    sensor -> init();
    sensor -> setTimeout(1000);
    #if defined LONG_RANGE
    // lower the return signal rate limit (default is 0.25 MCPS)
    sensor -> setSignalRateLimit(0.1);
    // increase laser pulse periods (defaults are 14 and 10 PCLKs)
    sensor -> setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 18);
    sensor -> setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 14);
    #endif

    #if defined HIGH_SPEED
    // reduce timing budget to 20 ms (default is about 33 ms)
    sensor -> setMeasurementTimingBudget(15000);
    #elif defined HIGH_ACCURACY
    // increase timing budget to 200 ms
    sensor -> setMeasurementTimingBudget(200000);
    #endif

   while (1) {
      if (Tof_status) {
        int distance = sensor -> readRangeSingleMillimeters();
          ALOGE("\n Close Distance detected: %d mm ", distance);
        if ((distance < 1000) && (distance > 50)) {
            ALOGE("\n Close Distance detected: %d mm ", distance);
            system("LMPapp play /data/nina_i_am_nina.mp3");
            nina_namastes();
            sleep(2);
        }
        if (sensor -> timeoutOccurred()) {
          ALOGE(" Sensor timeout!\n");
        } else {
          if (distance > 1500) {
            ALOGE("\n 2 Distance: %d mm ", distance);
            usleep(300000);
          } else
            ALOGE("\n 3 Distance: %d mm ", distance);
        }
      } else {
        sleep(1);
      }
    }
    ALOGE("\n\n");
    sensor -> closeVL53L0X();
  } //ifcond
  return (0);
  #endif
}

void * Touch(void * arg) {
  if (Touch_status) {
    ledgreen();
    sleep(2);
    LUCIHelper * touch_luciHelper;
    touch_luciHelper = new android::LUCIHelper();
    char * data = (char * ) malloc(sizeof(char) * 10);
    int datalen = 10;

    TOUCH tou;
    system("LUCI_local 255 25");
    ALOGE("touch_thresold = %d ", touch_thresold);
    tou.touchinit();
    int cal = 0, i = 0;
    int temp = 0;
    int stuck_touch_count = 0;
    int touch_handled = 0;
    const int STUCK_TOUCH_THRESHOLD = 10;
    const int FORCE_RESET_THRESHOLD = 15;
    while (1) {
      temp = temp + 1;
      if (temp == 100) {
        ALOGE("Inside Touch");
        temp = 0;
      }

      if (Touch_status) {
        uint8_t flag;
        i++;
        flag = tou.touchsensing();
        ALOGE("Thread check Touch: %d", flag);
        if (flag == 1) {
          stuck_touch_count = stuck_touch_count + 1;
          if (touch_handled == 0) {
            ALOGE("Touch Detected");
            ledred();
            cal = cal + 1;
            touch_handled = 1;
            if (data)
              memset(data, 0, 10);
            datalen = 10;
            touch_luciHelper -> readRemoteMessage(LUCI_MESSAGEBOX_PLAYSTATE, data, datalen);
            if (WALKA || WALKB) {
              ALOGE("1111111111111111");
              system("LUCI_local 245 Walkstop");
              walk_stop = 0;
              usleep(100000);

            }
            if (data && memcmp(data, "0", 1) == 0) {
              ALOGE("22222222222222222");
              system("LUCI_local 40 PAUSE");
              usleep(200000);
              system("LUCI_local 40 STOP");
              usleep(1000000);
            }
            if (!((WALKA || WALKB) || (data && memcmp(data, "0", 1) == 0))) {
              ALOGE("333333333333333333");
              system("LMPapp play /data/donttouch.mp3");
              sleep(2);
            }
            sleep(2);
            if (cal > 4)
              tou.touchcalib();
            ledgreen();
          }
          if (stuck_touch_count >= STUCK_TOUCH_THRESHOLD) {
            ALOGE("Touch stuck, attempting calibration");
            tou.touchcalib();
            usleep(50000);
            if (tou.touchsensing() == 0) {
              ALOGE("Touch recovered after calibration");
              stuck_touch_count = 0;
              cal = 0;
              touch_handled = 0;
              ledgreen();
              sleep(1);
              continue;
            }
          }
          if (stuck_touch_count >= FORCE_RESET_THRESHOLD) {
            ALOGE("Touch stuck, GPIO reset");
            tou.touch_reset();
            usleep(500000);
            tou.touchinit();
            stuck_touch_count = 0;
            cal = 0;
            touch_handled = 0;
            ledgreen();
            sleep(1);
            continue;
          }
        } else {
          if (touch_handled)
            ALOGE("Touch cleared");
          touch_handled = 0;
          stuck_touch_count = 0;
          cal = 0;
          ledgreen();
        }
        sleep(1);
      } else {
        usleep(300000);
      }
    }
    if (data)
      free(data);
    delete touch_luciHelper;
  } //end of IFcondition
  return (0);
}

void set_compliance_hmotor_CW(uint8_t a) {
  if (dxl_initialize() == 0) {
    ALOGE("Failed to open USB2Dynamixel!\n");
    //return 0;
  } else
    ALOGE("Succeed to open USB2Dynamixel!\n");

  int CommStatus;
  int i = 0;
  dxl_set_txpacket_id(BROADCAST_ID);
  dxl_set_txpacket_instruction(INST_SYNC_WRITE);
  dxl_set_txpacket_parameter(0, 28);
  dxl_set_txpacket_parameter(1, 1);
  for (i = 0; i < Hand; i++) {
    dxl_set_txpacket_parameter(2 + 2 * (i), i + 13);
    dxl_set_txpacket_parameter(2 + 2 * (i) + 1, a);

  }
  dxl_set_txpacket_length((1 + 1) * Hand + 4);
  dxl_txrx_packet();
  CommStatus = dxl_get_result();
  ALOGE("Number of packets");
  dxl_hal_close();
}

void set_compliance_hmotor_ACW(uint8_t a) {
  if (dxl_initialize() == 0) {
    ALOGE("Failed to open USB2Dynamixel!\n");
    ALOGE("Hello 1");
  } else
    ALOGE("Succeed to open USB2Dynamixel!\n");

  int CommStatus;
  int i = 0;

  dxl_set_txpacket_id(BROADCAST_ID);
  dxl_set_txpacket_instruction(INST_SYNC_WRITE);
  dxl_set_txpacket_parameter(0, 29);
  dxl_set_txpacket_parameter(1, 1);
  for (i = 0; i < Hand; i++) {
    dxl_set_txpacket_parameter(2 + 2 * (i), i + 13);
    dxl_set_txpacket_parameter(2 + 2 * (i) + 1, a);

  }
  dxl_set_txpacket_length((1 + 1) * Hand + 4);
  dxl_txrx_packet();
  CommStatus = dxl_get_result();
  dxl_hal_close();

}

int send_data(int data) {
  struct sockaddr_in echoServAddr; /* Echo server address */
  unsigned short echoServPort;
  echoServPort = 14168;
  char a;
  int sock;
  memset( & echoServAddr, 0, sizeof(echoServAddr));
  echoServAddr.sin_family = AF_INET;
  echoServAddr.sin_addr.s_addr = inet_addr("127.0.0.1");
  echoServAddr.sin_port = htons(echoServPort);
  if ((sock = socket(AF_INET, SOCK_STREAM, 0)) < 0) {
    printf("socket () failed");
    return -1;
  }

  if (connect(sock, (struct sockaddr * ) & echoServAddr, sizeof(struct sockaddr_in)) < 0) {
    perror("connect failed. Error");
    return -1;
  }
  if (data == 1)
    a = '1';
  else
    a = '0';
  if (send(sock, & a, sizeof(char), 0) < 0) {
    puts("Send failed");
    return 1;
  }
  close(sock);
  return 0;

}

void * Imu(void * arg) {
  ALOGE("V:Inside IMU");
  if (Imu_status) {
    ALOGE("V:Inside imu_status");
    LUCIHelper * pm_luciHelper;
    pm_luciHelper = new android::LUCIHelper();
    char * data = (char * ) malloc(sizeof(char) * 10);
    int datalen;
    mpu.MPU_Init();
    int file;
    uint8_t device = 0x68;
    uint8_t reg_address = 0x43;
    FILE * check12;
    if (i2c_hold == 1) {
      while (i2c_hold == 1)
        usleep(100);
    }
    i2c_hold = 1;
    mpu.reset(gyr_angle);
    last = myclock1();
    mpu.Gyro_data(gyr_data);
    i2c_hold = 0;
    float x, y, z;
    float acc_yangle, acc_xangle;
    float mag[3];
    int fake_values = 0;
    int fake_values2 = 0;
    ALOGE("V:about_to_start_imu_thread");
    while (1) {
      if (i2c_hold == 1) {
        while (i2c_hold == 1){
           ALOGE("V:inside i2c_hold");
           usleep(100);
        }     
      }
      i2c_hold = 1;

      mpu.Sensor_data(acc_data, gyr_data);
      i2c_hold = 0;

      x = (acc_data[0]) / 16383.5;
      y = ((acc_data[1])) / 16383.5;
      z = ((acc_data[2])) / 16383.5;

      acc_yangle = (180 / pi) * atan2(-1 * x, (sqrt(pow(y, 2) + pow(z, 2))));
      acc_xangle = (180 / pi) * atan2(y, (sqrt(pow(x, 2) + pow(z, 2))));

      fake_values2 = fake_values2 + 1;
      if (fake_values2 == 100) {
        ALOGE("Thread check imu:1");
        fake_values2 = 0;
      }
      now = myclock1();

      int delaytime;
      if (Imu_status == 1)
        delaytime = 50;
      else
        delaytime = Imu_status;
      
      if ((now - last) < (delaytime + 25)) {
        gyr_angle[0] = 0.92 * (((((gyr_data[0])) / 65.53) * (now - last) / 1000.0) + (gyr_angle[0])) + 0.08 * acc_xangle;
        gyr_angle[1] = 0.92 * (((((gyr_data[1])) / 65.53) * (now - last) / 1000.0) + (gyr_angle[1])) + 0.08 * acc_yangle;
      }
      //ALOGE("acc_data[0]:,acc_data[1],acc_data[2]a_acc: %f, y_acc: %f,z_acc: %f,now - last: %d,gyr_angle[1]: %f",x,y,z,now - last,gyr_angle[1]);
      last = myclock1();
      
      if (Imu_status) {
        if ((gyr_data[1] == gyr_data[0]) && (gyr_angle[1] < 37 && gyr_angle[1] >= 35)) {
          ALOGE("IMU IS NOT WORKING");
        } else {
          
          if (battery.battery_cricitcal == 1) {
            ALOGE("battery.battery_cricitcal...", gyr_angle[1]);
            pthread_mutex_lock( & (battery.battery_mutex));
            while (battery.battery_cricitcal == 1)
              pthread_cond_wait( & (battery.cond), & (battery.battery_mutex));
            pthread_mutex_unlock( & (battery.battery_mutex));
            mpu.reset(gyr_angle);
            last = myclock1();
            mpu.Gyro_data(gyr_data);
          } else if ((gyr_angle[1] > 70 || gyr_angle[1] < -70) && (gyr_angle[1] < 150 || gyr_angle[1] > -150) && (bot_intentional == 0)) {

            ALOGE("V:Inside the fall 1 !!!");
            system("LUCI_local 40 PAUSE");
            send_data(1);
            usleep(500000);
            set_compliance_hmotor_ACW(32);
            usleep(500000);
            set_compliance_hmotor_CW(32);
            usleep(500000);
            bot_getup = 1;
            volatile int power_error = 0;
            if (fall_check < 2 && intensional_fall == false) {
              ALOGE("V:Inside the fall !!!");
              bot_fall = 1;
              fall_check = fall_check + 1;

              system("LMPapp play /data/oops_getup.mp3");
              sleep(3);
              Neutral();

              ALOGE("BOT fell");
              sleep(1);
              ALOGE("outside sleep in bot fall");

              while (motion == 1) {
                sleep(2);
              }
              ALOGE("BOT is getting up");

              motion = 1;
              bot_fall = 0;
              
              

              if (power_error == 1) {
                ALOGE("Error in Motor");
              } else if (gyr_angle[1] > 70 && gyr_angle[1] < 100 && power_error == 0) {
                a.Movement1("/data/forward_getup.bin");
                Neutral();
                bot_fall = 1;
                usleep(500000);
                bot_fall = 0;
                backflip = 0;
                bot_fall_det = 0;
              } else if (gyr_angle[1] < -70 && gyr_angle[1] > -100 && power_error == 0) {

                a.Movement1("/data/fliptofront.bin");
                a.Movement1("/data/forward_getup.bin");
                Neutral();
                bot_fall = 1;
                sleep(0.5);
                backflip = 1;
                bot_fall = 0;
                bot_fall_det = 0;
              }

              ALOGE("BOT is in neutral");
              sleep(0.5);
              motion = 0;
              power = motoron;
              bot_fall = 0;
              position = neutral;
              if (i2c_hold == 1) {
                while (i2c_hold == 1){
                  ALOGE("inside i2c_hold while");
                  usleep(100);
                  }
              }
              i2c_hold = 1;
              mpu.reset(gyr_angle);
              last = myclock1();
              mpu.Gyro_data(gyr_data);
              i2c_hold = 0;

              //set_compliance_hmotor_ACW(128);
              //usleep(100000);
              set_compliance_hmotor_CW(128);
              usleep(100000);
            } else if ((fall_check >= 2) && (fall_check < 4)) {
              if (cloud_response == 0 && walkcheck == 0) {
                system("LMPapp play /data/I_am_tired.mp3");
                if (backflip == 1)
                  //a.Movement1("/data/SleeptoSit.bin");
                  backflip = 0;

              }
              fall_check = fall_check + 1;
            } else if (fall_check >= 4) {
              usleep(100000);
              fall_check = fall_check + 1;
              ALOGE("getup Motion is not working %d", fall_check);
              i2c_hold = 1;
              mpu.reset(gyr_angle);
              last = myclock1();
              i2c_hold = 0;
            }
            send_data(0);
          } else {
            bot_getup = 0;
            fall_check = 0;
            if (walkcheck == 1) {
              system("LUCI_local 303 MICON");
              usleep(750000);
              walkcheck = 0;
            }
          }
        }

      } // if condition of Imu_status inside while loop
      else{
        ALOGE("IMU STATUS FALSE");
      }
      if (Imu_status != 0 && Imu_status != 1) {
        usleep(Imu_status * 1000);
        //ALOGE("%dms", Imu_status);
      } else if (Imu_status == 1)
        usleep(50000);
      else
        usleep(25000);
    }
    if (data)
      free(data);
    delete pm_luciHelper;
  } // if condition Imu_status
  ALOGE("********************************************ENDING IMU THREAD********************************************");
  return (0);
}

void ledcolor(uint8_t red, uint8_t blue, uint8_t green) {
  if (i2c_hold == 1) {
    while (i2c_hold == 1)
      usleep(5000);
  }
  i2c_hold = 1;
  if ((fileled = open(i2c, O_RDWR)) < 0)
    ALOGE("error in opening the /dev/i2c file");
  else {

    if (ioctl(fileled, I2C_SLAVE_FORCE, 0x3e) < 0)
      ALOGE("error ");
    else {
      led_init();
      set_colour(red, blue, green);
    }
    close(fileled);
  }
  i2c_hold = 0;
}

void led_initialization() {
  if ((fileled = open(i2c, O_RDWR)) < 0)
    ALOGE("error in opening the /dev/i2c file");
  else {
    if (ioctl(fileled, I2C_SLAVE_FORCE, 0x60) < 0) {
      ALOGE("error in opening the oldled file");
    } else {
      uint8_t buffer1[4] = {
        0x16,
        0x51,
        0x14,
        0x45
      };
      if (write(fileled, buffer1, 4) != 4)
        ALOGE("error");
      else {
        LEDDEVICE = 0;
      }
    }
    close(fileled);
  }

  if (LEDDEVICE != 0) {
    if ((fileled = open(i2c, O_RDWR)) < 0)
      ALOGE("error in opening the /dev/i2c file");
    else {

      if (ioctl(fileled, I2C_SLAVE_FORCE, 0x3e) < 0) {
        ALOGE("error in opening the oldled file");
      } else {
        uint8_t buffer1[3] = {
          0x00,
          0xff,
          0xff
        };
        if (write(fileled, buffer1, 3) != 3)
          ALOGE("error");
        else
          LEDDEVICE = 1;
      }
      close(fileled);
    }
    if (LEDDEVICE != 1) {
      ALOGE("LED DEVICE NOT CONNECTED");
      LEDDEVICE = 2;
    }
  }
  ALOGE("inside init %d", LEDDEVICE);
}

void i2cwrite2byte(uint8_t regaddr, uint8_t data1, uint8_t data2) {
  uint8_t buffer1[3] = {
    regaddr,
    data1,
    data2
  };
  if (write(fileled, buffer1, 3) != 3)
    ALOGE("error");
}

void i2cwrite1byte(uint8_t regaddr, uint8_t data1) {
  uint8_t buffer1[2] = {
    regaddr,
    data1
  };
  if (write(fileled, buffer1, 2) != 2)
    ALOGE("error");
}

void led_init() {
  i2cwrite2byte(0x00, 0xff, 0xff);
  i2cwrite2byte(0x06, 0x00, 0x00);
  i2cwrite2byte(0x08, 0x00, 0x00);
  i2cwrite2byte(0x0a, 0xff, 0xff);
  i2cwrite2byte(0x0e, 0x00, 0x00);
  i2cwrite2byte(0x10, 0xff, 0xff);
  i2cwrite2byte(0x1e, 0x40, 0xc8);
  i2cwrite2byte(0x20, 0xff, 0xff);
  i2cwrite2byte(0x10, 0x00, 0x00);
}

void set_colour_choice(uint8_t red, uint8_t blue, uint8_t green, uint8_t ledchoice) {
  if (i2c_hold == 1) {
    while (i2c_hold == 1)
      usleep(5000);
  }
  i2c_hold = 1;
  if ((fileled = open(i2c, O_RDWR)) < 0)
    ALOGE("error in opening the /dev/i2c file");
  else {
    if (ioctl(fileled, I2C_SLAVE_FORCE, 0x3e) < 0)
      ALOGE("error ");
    else {
      led_init();
      if (ledchoice == 0) {
        i2cwrite1byte(0x2a, red);
        i2cwrite1byte(0x2d, green);
        i2cwrite1byte(0x30, blue);

        i2cwrite1byte(0x36, red);
        i2cwrite1byte(0x3b, green);
        i2cwrite1byte(0x40, blue);
      }

      if (ledchoice == 1) {
        i2cwrite1byte(0x4a, red);
        i2cwrite1byte(0x4d, green);
        i2cwrite1byte(0x50, blue);

        i2cwrite1byte(0x56, red);
        i2cwrite1byte(0x5b, green);
        i2cwrite1byte(0x60, blue);
      }

      if (ledchoice == 2) {
        i2cwrite1byte(0x2a, red);
        i2cwrite1byte(0x2d, green);
        i2cwrite1byte(0x30, blue);

        i2cwrite1byte(0x36, red);
        i2cwrite1byte(0x3b, green);
        i2cwrite1byte(0x40, blue);

        i2cwrite1byte(0x4a, red);
        i2cwrite1byte(0x4d, green);
        i2cwrite1byte(0x50, blue);

        i2cwrite1byte(0x56, red);
        i2cwrite1byte(0x5b, green);
        i2cwrite1byte(0x60, blue);
      }
      //              usleep(20000);
    }
    close(fileled);
  }
  i2c_hold = 0;
}

void set_colour(uint8_t red, uint8_t blue, uint8_t green) {
  i2cwrite1byte(0x2a, red);
  i2cwrite1byte(0x2d, green);
  i2cwrite1byte(0x30, blue);

  i2cwrite1byte(0x36, red);
  i2cwrite1byte(0x3b, green);
  i2cwrite1byte(0x40, blue);

  i2cwrite1byte(0x4a, red);
  i2cwrite1byte(0x4d, green);
  i2cwrite1byte(0x50, blue);

  i2cwrite1byte(0x56, red);
  i2cwrite1byte(0x5b, green);
  i2cwrite1byte(0x60, blue);
}

void * Aque(void * arg) {
  ALOGE("KV:CHECKING 1");
  STEPWALK = 0;
  int mposition, time_stamp, action_no, speed;
  uint8_t ddms_nino;
  char filename[8];
  struct prams action;
  int temp_int = 0;
  while (1) {
    temp_int = temp_int + 1;
    if (temp_int == 1000) {
      ALOGE("Thread check Content:1 ");
      temp_int = 0;
    }

    if (apacket_info.count && !ispaused) {
      // ALOGE("KV:CHECKING 3");
      libreplayer -> getCurrentPosition( & mposition);
      ALOGE("action thread=%d", mposition);
      ALOGE("ddms_nino_state=%d\n", apacket_info.pac_tail -> ddms_nino_state);
      ddms_nino = apacket_info.pac_tail -> ddms_nino_state;
      ALOGE("time_stamp=%d\n", apacket_info.pac_tail -> time_stamp);
      time_stamp = apacket_info.pac_tail -> time_stamp;
      ALOGE("action number=%d\n", apacket_info.pac_tail -> action_no);
      action_no = apacket_info.pac_tail -> action_no;
      ALOGE("speed=%d\n", apacket_info.pac_tail -> speed);
      speed = apacket_info.pac_tail -> speed;

      apacket_info.count--; //reduce the count of packet
      struct Apacket * temp = apacket_info.pac_tail -> into; //store the pointer in temp variable
      free(apacket_info.pac_tail); //free the memory of the packet
      apacket_info.pac_tail = temp; //point he tail to new top of queue

      while ((mposition < time_stamp) && (!ispaused)) {
        //ALOGE("KV:CHECKING 4");
        libreplayer -> getCurrentPosition( & mposition);
        ALOGE("----------------------action time%d", mposition);
        if ((time_stamp - mposition) > 100) {
          //ALOGE("KV:CHECKING 5");
          usleep(100000);
          libreplayer -> getCurrentPosition( & mposition);
          if (mposition == 0) {
            //ALOGE("KV:CHECKING 6");
            zeroposition = 1;
            break;
          }
        } else {
          //ALOGE("KV:CHECKING 7");
          zeroposition = 0;
          usleep(10000);
        }
      }
      if (!ispaused && power != motoroff) {
        //ALOGE("KV:CHECKING 8 ");
        if (zeroposition == 0) {
         // ALOGE("KV:CHECKING 9");
          itoa(action_no, filename, 10);
          ALOGE("Filename:%s", filename);
          ALOGE("Length:%d", strlen(filename));
          ALOGE("buffer:%d", time_stamp);
          ALOGE("position:%d", mposition);
          if (mposition - time_stamp < 200) {
           // ALOGE("KV:CHECKING 10");
            //ALOGE("entered into loop before creating thread Filename:%s",filename);
            motion = 1;
            if (ddms_nino == 2 || ddms_nino == 0) {
              //ALOGE("KV:CHECKING 11");
              libreplayer -> ninofileopen(action_no, speed);
            }

            if ((ddms_nino == 1 || ddms_nino == 0) && (action_no != 250) && (action_no != 251) && (action_no != 252)) //(action_no<220)
            {
              //ALOGE("KV:CHECKING 12");
              if (action_no <= 32768) {


                action.filenu = action_no;
                action.speed = speed;
                action.time_stamp = time_stamp;
                ALOGE("CREATING ACTION THREAD");
                pthread_t action_thread;
                pthread_attr_t tattr2;
                pthread_attr_init( & tattr2);
                pthread_attr_setdetachstate( & tattr2, PTHREAD_CREATE_DETACHED);
                pthread_create( & action_thread, & tattr2, Actionfile, & action);
              }
            } else if ((ddms_nino == 1 || ddms_nino == 0) && (action_no == 250)) {
              walk_stop = 1;
              action.filenu = action_no;
              action.speed = speed;
              pthread_t action_thread;
              pthread_attr_t tattr2;
              pthread_attr_init( & tattr2);
              pthread_attr_setdetachstate( & tattr2, PTHREAD_CREATE_DETACHED);
              if (!bot_getup)
                pthread_create( & action_thread, & tattr2, Walk1, (void * ) NULL);
            } else if ((ddms_nino == 1 || ddms_nino == 0) && (action_no == 251)) {
              walk_stop = 1;
              action.filenu = action_no;
              action.speed = speed;
              pthread_t action_thread;
              pthread_attr_t tattr2;
              pthread_attr_init( & tattr2);
              pthread_attr_setdetachstate( & tattr2, PTHREAD_CREATE_DETACHED);
              if (!bot_getup)
                pthread_create( & action_thread, & tattr2, Walk1, (void * ) NULL);
            } else if ((ddms_nino == 1 || ddms_nino == 0) && (action_no == 252)) {
              walk_stop = 0;
            }

            motion = 0;
          }
        } else {
          usleep(100000);
        } // zeroposition
      } else {

        musicf = true;

      }
    } else if (ispaused) {

      musicf = true;

    }
    usleep(1000);
  }
  return 0;
}
uint8_t getstate(uint8_t * arr, uint8_t value) {
  if (value == 0x00)
    return 1;
  else if (value == 0xff)
    return 0;
  else {
    arr++;
    ALOGE("value=%x", * arr);
    if ( * arr == 0) {
      * arr = value;
      ALOGE("value=%x", * arr);
      return 2;
    } else {
      if ( * arr == value)
        return 2;
      else {
        arr += 2;
        ALOGE("value=%x", * arr);
        if ( * arr == 0) {
          * arr = value;
          ALOGE("value=%x", * arr);
          return 3;
        } else
          return 3;
      }
    }
  }
}
void Led_Pca_setparameter(struct eye * e1, struct eye * e2, uint8_t mode) {
  uint8_t d0, d1, a[10];
  int file;
  memset(a, 0, 10);
  a[0] = 0x12;
  e1 -> rstate = getstate( & a[1], e1 -> red);
  e1 -> gstate = getstate( & a[1], e1 -> green);
  e1 -> bstate = getstate( & a[1], e1 -> blue);
  ALOGE("red led1 state=%x\n", e1 -> rstate);
  ALOGE("greenled1 state=%x\n", e1 -> gstate);
  ALOGE("blue led1 state=%x\n", e1 -> bstate);
  a[1] = 0x00;
  a[2] = 0xff - a[2];
  a[3] = 0x00;
  a[4] = 0xff - a[4];
  switch (mode) {
  case 2:

    a[5] = e1 -> bstate * 64 + e1 -> rstate * 16 + e1 -> gstate * 4 + e1 -> bstate;
    a[6] = e1 -> gstate * 64 + e1 -> bstate * 16 + e1 -> rstate * 4 + e1 -> gstate;
    a[7] = e1 -> rstate * 64 + e1 -> gstate * 16 + e1 -> bstate * 4 + e1 -> rstate;
    break;
  case 1:

    a[5] = e1 -> bstate * 64 + e1 -> rstate * 16 + e1 -> gstate * 4 + e1 -> bstate;
    a[6] = 0x01 * 64 + 0x01 * 16 + e1 -> rstate * 4 + e1 -> gstate;
    a[7] = 0x01 * 64 + 0x01 * 16 + 0x01 * 4 + 0x01;
    break;
  case 0:

    a[5] = 0x01 * 64 + 0x01 * 16 + 0x01 * 4 + 0x01;
    a[6] = e1 -> gstate * 64 + e1 -> bstate * 16 + 0x01 * 4 + 0x01;
    a[7] = e1 -> rstate * 64 + e1 -> gstate * 16 + e1 -> bstate * 4 + e1 -> rstate;
    break;
  }

  for (d0 = 0; d0 < 10; d0++) {
    ALOGE("pca9552 register value[%d]=%x\n", d0 + 2, a[d0]);
  }

  if (i2c_hold == 1) {
    while (i2c_hold == 1)
      usleep(5000);
  }
  i2c_hold = 1;
  if ((file = open(i2c, O_RDWR)) < 0)
    printf("error in opening the /dev/i2c file");
  else {

    if (ioctl(file, I2C_SLAVE_FORCE, 0x60) < 0)
      printf("error ");
    else {

      if (write(file, a, 8) != 8)
        ALOGE("error");
    }
    close(file);
  }
  i2c_hold = 0;
}
void * Lque(void * arg) {

  int lposition, time_stamp, color, led_choice;
  uint8_t ddms_nino;
  while (1) {
    // ALOGE("SUMUKH  led thread=%d",lpacket_info.count);
    if (lpacket_info.count && !ispaused) {
      libreplayer -> getCurrentPosition( & lposition);
      ALOGE("led thread=%d", lposition);
      ALOGE("time_stamp=%d\n", lpacket_info.pac_tail -> time_stamp);
      time_stamp = lpacket_info.pac_tail -> time_stamp;
      ALOGE("color=%d\n", lpacket_info.pac_tail -> color);
      color = lpacket_info.pac_tail -> color;
      ALOGE("led_choice=%d\n", lpacket_info.pac_tail -> led_choice);
      led_choice = lpacket_info.pac_tail -> led_choice;
      ddms_nino = lpacket_info.pac_tail -> ddms_nino_state;
      lpacket_info.count--; //reduce the count of packet
      struct Lpacket * temp = lpacket_info.pac_tail -> into; //store the pointer in temp variable
      free(lpacket_info.pac_tail); //free the memory of the packet
      lpacket_info.pac_tail = temp; //point he tail to new top of queue

      while ((lposition < time_stamp) && (!ispaused)) {
        libreplayer -> getCurrentPosition( & lposition);
        ALOGE("----------------------led_time%d", lposition);
        if ((time_stamp - lposition) > 100) {

          usleep(100000);
        } else {
          usleep(10000);
        }
      }
      if (!ispaused && power != motoroff) {

        if (lposition - time_stamp < 500 && bot_getup == 0) {
          ALOGE("----------------------led_time%d", lposition);
          if (ddms_nino == 2 || ddms_nino == 0)
            //libreplayer->ninoled(color,led_choice);
            if (ddms_nino == 1 || ddms_nino == 0) {
              e1.red = get_color(color) >> 16;
              e1.green = get_color(color) >> 8;
              e1.blue = get_color(color);
              e2 = e1;
              if (LEDDEVICE == 0)
                Led_Pca_setparameter( & e1, & e2, led_choice);
              else if (LEDDEVICE == 1)
                set_colour_choice(e1.red, e1.blue, e1.green, led_choice);

            }
        }
      } else {

        musicf = true;

      }
    } else if (ispaused) {

      musicf = true;

    }
    usleep(1500);
  }
  return 0;
}

void * Power_management(void * arg) {
  usleep(600000);
  return 0;
}

void ENV_Item_initialization() {
  char configbuf[64];
  int status_config = GetEnvItemByID(ENV_ConfigNINO_ID, (unsigned char * ) configbuf);
  if (0 != status_config)
    ALOGE("Envitem returned failed!!!\n");
  Config_value = atoi(configbuf);
  ALOGE("Config_value = %d\n", Config_value);

  char powerbuf[64];
  int status_power = GetEnvItemByID(ENV_PowerManagement_ID, (unsigned char * ) powerbuf);
  if (0 != status_power)
    ALOGE("Envitem returned failed!!!\n");

  Power_status = atoi(powerbuf);
  ALOGE("Power_status = %d\n", Power_status);

  char powervolbuf[64];
  int status_powervol = GetEnvItemByID(ENV_PowerVoltage_ID, (unsigned char * ) powervolbuf);
  if (0 != status_powervol)
    ALOGE("Envitem returned failed!!!\n");

  Powervol = atoi(powervolbuf);
  //ALOGE("Power_voltage = %d\n",Powervol);
  battery_critical_voltage = Powervol;

  char fallprotectbuf[64];
  int status_fallprotect = GetEnvItemByID(ENV_FallProtect_ID, (unsigned char * ) fallprotectbuf);
  if (0 != status_fallprotect)
    ALOGE("Envitem returned failed!!!\n");

  Fall_Protect = atoi(fallprotectbuf);
  ALOGE("Fall_Protection = %d\n", Fall_Protect);

  char pitchoffbuf[64];
  int status_pitchoff = GetEnvItemByID(ENV_PitchOffset_ID, (unsigned char * ) pitchoffbuf);
  if (0 != status_pitchoff)
    ALOGE("Envitem returned failed!!!\n");
  std::vector < string > set_sensi = stringtoken(pitchoffbuf, ",");
  char * pitchoffA = (char * ) set_sensi[0].c_str();
  char * pitchoffB = (char * ) set_sensi[1].c_str();
  pitchoffa = atof(pitchoffA);
  pitchoffb = atof(pitchoffB);
  ALOGE("pitchoffa = %f, pitchoffb = %f \n", pitchoffa, pitchoffb);

  //////////////////////////// sensors /////////////////////////////////////

  // IMU //
  char imubuf[64];
  int status_imu = GetEnvItemByID(ENV_Imu_ID, (unsigned char * ) imubuf);
  if (0 != status_imu)
    ALOGE("Envitem returned failed!!!\n");

  Imu_status = atoi(imubuf);
  if (Imu_status == 0) {
    Kp = 0;
    Ki = 0;
    Kd = 0;
    Kp1 = 0;
    Ki1 = 0;
    Kd1 = 0;
  }

  ALOGE("Imu_status = %d\n", Imu_status);

  // time of flight //
  char tofbuf[64];
  int status_tof = GetEnvItemByID(ENV_Tof_ID, (unsigned char * ) tofbuf);
  if (0 != status_tof)
    ALOGE("Envitem returned failed!!!\n");

  Tof_status = atoi(tofbuf);
  ALOGE("Tof_status = %d\n", Tof_status);

  // touch sensor //
  char touchbuf[64];
  int status_touch = GetEnvItemByID(ENV_Touch_ID, (unsigned char * ) touchbuf);
  if (0 != status_touch)
    ALOGE("Envitem returned failed!!!\n");

  Touch_status = atoi(touchbuf);
  ALOGE("Touch_status = %d\n", Touch_status);

  // sharp sensor //
  char sharpbuf[64];
  int status_sharp = GetEnvItemByID(ENV_Sharp_ID, (unsigned char * ) sharpbuf);
  if (0 != status_sharp)
    ALOGE("Envitem returned failed!!!\n");

  Sharp_status = atoi(sharpbuf);

  //mic//  
  char audiobuf[64];
  int status_audio = GetEnvItemByID(ENV_Mic_ID, (unsigned char * ) audiobuf);
  if (0 != status_audio)
    ALOGE("Envitem returned failed!!!\n");

  if (memcmp(audiobuf, "True", 4) == 0)
    Mic_status = 1;
  else
    Mic_status = 0;

  ALOGE("Mic_status = %s\n", audiobuf);

}

void Device_initialization() {
  led_initialization();

  IMU application;
  int imuvalue;
  imuvalue = application.devicecheck();
  if ((imuvalue == 1) || (imuvalue == 2)) {
    Imu_status = 0;
    Imu_check = 0;
  }

  int touchvalue;
  TOUCH app;
  touchvalue = app.devicecheck();
  if (touchvalue == 1) {
    Touch_status = 0;
    Touch_check = 0;
  }

  VL53L0X tof;
  int tofvalue = tof.devicecheck();
  ALOGE("CHECKED THE TOF DEVICE");
  if (tofvalue < 0) {
     ALOGE("tof  not working");
    Tof_status = 0;
    Tof_check = 0;
  }

  IR ir;
  int sharpvalue = ir.devicecheck();
  ALOGE("SHarp_value %d", sharpvalue);
  ALOGE("Sharp_status %d", sharpvalue);
  if (sharpvalue < 0) {
    Sharp_status = 0;
    Sharp_check = 0;
  }

  ALOGE("After Device Initialization");
  ALOGE("Imu_status = %d\n", Imu_status);
  ALOGE("Touch_status = %d\n", Touch_status);
  ALOGE("Tof_status = %d\n", Tof_status);
  ALOGE("Sharp_status = %d\n", Sharp_status);

}
//////////////////////////////////////////////////////////////////Change start
/*
void cloud_action()
{
	char *data = (char *) malloc(sizeof(char) *10);
	int datalen;
	m_luciHelper->readRemoteMessage(LUCI_MESSAGEBOX_PLAYSTATE,data,datalen);
	ALOGE("in player state message box ");
	if(memcmp(data, "0",1) == 0)
	{
		music_play=0;
		ALOGE(" play in message box ");
	}
	else if(memcmp(data, "2",1) == 0)
	{
		music_play=2;
		ALOGE(" pause in message box ");
	}
	free(data);

}
*/
//////////////////////////////////////////////////////////////////Change stop

int main(int argc, char * argv[]) {

  sigset_t set;
  struct sigaction actions;
  int i;
  memset( & actions, 0, sizeof(actions));

  sigemptyset( & actions.sa_mask);

  actions.sa_flags = 0;
  actions.sa_handler = sig_handler_usr1;
  if (-1 == sigaction(SIGUSR1, & actions, NULL)) {

    ALOGE("failed to register handler");
  }

  sp < DmrStart > service = DmrStart::getInstance();

  if (service == NULL)
    return 1;

  int dmrPId = getpid();
  char pid[5];
  if (dmrPId > 0) {
    sprintf(pid, "%d", dmrPId);
  }
  //SetEnvItemByID(ENV_dmrPId_ID,(unsigned char *)pid);
  property_set("dmrPId", pid);
  ProcessState::self() -> startThreadPool();
  service -> run("DmrStart", ANDROID_PRIORITY_NORMAL);

  ENV_Item_initialization();
  Device_initialization();
  ledgreen();
  //a.getoffset();
  usleep(20000);

  set_compliance_hmotor_ACW(128);
  usleep(500000);
  set_compliance_hmotor_CW(128);
  usleep(500000);
  pthread_t action_thread;

  if (Power_status) {
    pthread_mutex_init( & battery.battery_mutex, NULL);
    int ret = pthread_cond_init( & battery.cond, NULL);
    pthread_attr_t tattr2;
    pthread_attr_init( & tattr2);
    pthread_attr_setdetachstate( & tattr2, PTHREAD_CREATE_DETACHED);
    pthread_create( & action_thread, & tattr2, windowBased_battery_check_voltage, (void * ) NULL);
  }

  if (Imu_status) {
    pthread_attr_t tattr1;
    pthread_attr_init( & tattr1);
    pthread_attr_setdetachstate( & tattr1, PTHREAD_CREATE_DETACHED);
    pthread_create( & action_thread, & tattr1, Imu, (void * ) NULL);
  }

  //////////////////////////////////////////////////////////////////Change start
  /*	
  	cloud_actions=true;
  	if(cloud_actions){
  		pthread_attr_t    tattr8;
  		pthread_attr_init(&tattr8);
  		pthread_attr_setdetachstate(&tattr8,PTHREAD_CREATE_DETACHED);
  		pthread_create(&action_thread,&tattr8,cloud_action,(void *)NULL);
  	}
  	//////////////////////////////////////////////////////////////////Change stop
  */
  if (Tof_status) {
    #ifdef NINOV3

    #else
      pthread_attr_t tattr6;
      pthread_attr_init( & tattr6);
      pthread_attr_setdetachstate( & tattr6, PTHREAD_CREATE_DETACHED);
      pthread_create( & action_thread, & tattr6, Distance, (void * ) NULL);
    #endif
  }

  if (Touch_status) {
    pthread_attr_t tattr5;
    pthread_attr_init( & tattr5);
    pthread_attr_setdetachstate( & tattr5, PTHREAD_CREATE_DETACHED);
    pthread_create( & action_thread, & tattr5, Touch, (void * ) NULL);
  }
  if (Sharp_status) {

    pthread_attr_t tattr7;
    pthread_attr_init( & tattr7);
    pthread_attr_setdetachstate( & tattr7, PTHREAD_CREATE_DETACHED);
    pthread_create( & action_thread, & tattr7, Sharp, (void * ) NULL);
  }
  pthread_attr_t tattr3;
  pthread_attr_init( & tattr3);
  pthread_attr_setdetachstate( & tattr3, PTHREAD_CREATE_DETACHED);
  pthread_create( & action_thread, & tattr3, Aque, (void * ) NULL);

  pthread_attr_t tattr4;
  pthread_attr_init( & tattr4);
  pthread_attr_setdetachstate( & tattr4, PTHREAD_CREATE_DETACHED);
  pthread_create( & action_thread, & tattr4, Lque, (void * ) NULL);

#if ENABLE_ESP_GPIO
  pthread_attr_t tattr9;
  pthread_attr_init( & tattr9);
  pthread_attr_setdetachstate( & tattr9, PTHREAD_CREATE_DETACHED);
  pthread_create( & action_thread, & tattr9, esp_gpio_check, (void * ) NULL);
#endif

  pthread_attr_t tattr10;
  pthread_attr_init( & tattr10);
  pthread_attr_setdetachstate( & tattr10, PTHREAD_CREATE_DETACHED);
  pthread_create( & action_thread, & tattr10, continous_actions, (void * ) NULL);

  IPCThreadState::self() -> joinThreadPool();
  service = NULL;
  DmrStart::deleteInstance();
  ALOGE("Main of DMR process exiting");
  return 0;
}

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void actions1() {
  ALOGE("action1 executed\n");
  uint16_t motorpos[20] = {
    2048,
    2048,
    1991,
    2103,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    512,
    512,
    512,
    512,
    512,
    512,
    512,
    512
  };
  uint16_t velocityn[20];

  for (int ij = 0; ij < 20; ij++)
    *
    (velocityn + ij) = 60;
  sw3(motorpos, velocityn);
  sleep(1);
}

void actions2() {
  ALOGE("action2 executed\n");
  uint16_t motorpos[20] = {
    2048,
    2048,
    1991,
    2103,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    512,
    512,
    204,
    512,
    512,
    512,
    512,
    512
  };
  uint16_t velocityn[20];

  for (int ij = 0; ij < 20; ij++)
    *
    (velocityn + ij) = 60;
  sw3(motorpos, velocityn);
  sleep(1);
}

void actions3() {
  ALOGE("action3 executed\n");
  uint16_t motorpos[20] = {
    2048,
    2048,
    1991,
    2103,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    204,
    852,
    512,
    512,
    512,
    512,
    512,
    512
  };
  uint16_t velocityn[20];

  for (int ij = 0; ij < 20; ij++)
    *
    (velocityn + ij) = 60;
  sw3(motorpos, velocityn);
  sleep(1);
}

void actions4() {
  ALOGE("action4 executed\n");
  uint16_t motorpos[20] = {
    2048,
    2048,
    1991,
    2103,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    512,
    512,
    443,
    512,
    512,
    512,
    512,
    512
  };
  uint16_t velocityn[20];

  for (int ij = 0; ij < 20; ij++)
    *
    (velocityn + ij) = 60;
  sw3(motorpos, velocityn);
  sleep(1);
}

void actions5() {
  ALOGE("action5 executed\n");
  uint16_t motorpos[20] = {
    2048,
    2048,
    1991,
    2103,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    512,
    512,
    512,
    512,
    512,
    512,
    545,
    512
  };
  uint16_t velocityn[20];

  for (int ij = 0; ij < 20; ij++)
    *
    (velocityn + ij) = 60;
  sw3(motorpos, velocityn);
  sleep(1);
}
void actions6() {
  ALOGE("action6 executed\n");
  uint16_t motorpos[20] = {
    2048,
    2048,
    1991,
    2103,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    512,
    512,
    512,
    512,
    512,
    512,
    447,
    512
  };
  uint16_t velocityn[20];

  for (int ij = 0; ij < 20; ij++)
    *
    (velocityn + ij) = 60;
  sw3(motorpos, velocityn);
  sleep(1);
}
void actions7() {
  ALOGE("action7 executed\n");
  uint16_t motorpos[20] = {
    2048,
    2048,
    1991,
    2103,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    512,
    512,
    512,
    512,
    512,
    512,
    512,
    547
  };
  uint16_t velocityn[20];

  for (int ij = 0; ij < 20; ij++)
    *
    (velocityn + ij) = 60;
  sw3(motorpos, velocityn);
  sleep(1);
}
void actions8() {
  ALOGE("action8 executed\n");
  uint16_t motorpos[20] = {
    2048,
    2048,
    1991,
    2103,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    512,
    512,
    512,
    512,
    512,
    512,
    512,
    409
  };
  uint16_t velocityn[20];

  for (int ij = 0; ij < 20; ij++)
    *
    (velocityn + ij) = 60;
  sw3(motorpos, velocityn);
  sleep(1);
}
void actions9() {
  ALOGE("action9 executed\n");
  uint16_t motorpos[20] = {
    2048,
    2048,
    1991,
    2103,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    512,
    512,
    443,
    579,
    716,
    306,
    512,
    512
  };
  uint16_t velocityn[20];

  for (int ij = 0; ij < 20; ij++)
    *
    (velocityn + ij) = 60;
  sw3(motorpos, velocityn);
  sleep(1);
}
void actions10() {
  ALOGE("action10 executed\n");
  uint16_t motorpos[20] = {
    2048,
    2048,
    1991,
    2103,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    512,
    512,
    512,
    512,
    512,
    512,
    512,
    409
  };
  uint16_t velocityn[20];

  for (int ij = 0; ij < 20; ij++)
    *
    (velocityn + ij) = 60;
  sw3(motorpos, velocityn);
  sleep(1);
}



/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
