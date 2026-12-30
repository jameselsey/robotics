// SPDX-License-Identifier: MIT
// VENTUNO Q only. Never flash an UNO Q build onto this board.
#include <Arduino_RouterBridge.h>
#include <zephyr/kernel.h>
#include <zephyr/random/random.h>
#include <math.h>
#include "imu.h"

// Left driver's RPWM signal: Arduino D3/PB1, 3.3 V PWM output.
constexpr int L_RPWM=3;
// Left driver's LPWM signal: Arduino D5/PB5, 3.3 V PWM output.
constexpr int L_LPWM=5;
// Right driver's RPWM signal: Arduino D6/PB2, 3.3 V PWM output.
constexpr int R_RPWM=6;
// Right driver's LPWM signal: Arduino D9/PB7, 3.3 V PWM output.
constexpr int R_LPWM=9;
// Left R_EN/L_EN pair: Arduino D7/PB3; LOW disables the driver.
constexpr int L_EN=7;
// Right R_EN/L_EN pair: Arduino D8/PB4; LOW disables the driver.
constexpr int R_EN=8;
// Common external LED driver brightness: Arduino D11/PB15, 3.3 V PWM output.
constexpr int LED_PIN=11;
// Left encoder A: Arduino D0/PB11, both-edge interrupt, 3.3 V input.
constexpr int L_A=0;
// Left encoder B: Arduino D1/PB10, distinct EXTI line, 3.3 V input.
constexpr int L_B=1;
// Right encoder A: Arduino D2/PB0, distinct EXTI line, 3.3 V input.
constexpr int R_A=2;
// Right encoder B: Arduino D4/PB6, distinct EXTI line, 3.3 V input.
constexpr int R_B=4;
constexpr uint32_t LEASE_MS=250;
K_MUTEX_DEFINE(io_mutex);
K_THREAD_STACK_DEFINE(watchdog_stack, 2048);
struct k_thread watchdog_thread;
uint32_t boot_id, owner=0, sequence=0, deadline=0;
bool enabled=false, leased=false;
volatile uint32_t left_count=0, right_count=0;
volatile int left_phase=0, right_phase=0;
volatile uint8_t left_ab=0, right_ab=0;
uint32_t led_deadline=0;
bool led_active=false;

void zero_outputs() {
  digitalWrite(L_EN, LOW); digitalWrite(R_EN, LOW);
  analogWrite(L_RPWM,0); analogWrite(L_LPWM,0);
  analogWrite(R_RPWM,0); analogWrite(R_LPWM,0);
  enabled=false; leased=false;
}
void wheel(int rpwm,int lpwm,double duty) {
  // Break before make: never apply reverse PWM while forward remains active.
  analogWrite(rpwm,0); analogWrite(lpwm,0);
  analogWrite(duty>=0 ? rpwm : lpwm, (int)lround(fabs(duty)*255));
}
void watchdog_tick() {
  k_mutex_lock(&io_mutex,K_FOREVER);
  uint32_t now=millis();
  if(leased && (int32_t)(now-deadline)>=0) { zero_outputs(); owner=0; }
  if(led_active && (int32_t)(now-led_deadline)>=0) {
    analogWrite(LED_PIN,0); led_active=false;
  }
  k_mutex_unlock(&io_mutex);
}
void watchdog(void*,void*,void*) {
  while(true) { watchdog_tick(); k_msleep(5); }
}
void quadrature(volatile uint8_t &previous, volatile int &phase,
                volatile uint32_t &count, int a,int b) {
  static const int8_t delta[16]={0,-1,1,0,1,0,0,-1,-1,0,0,1,0,1,-1,0};
  uint8_t current=(digitalRead(a)<<1)|digitalRead(b);
  phase+=delta[(previous<<2)|current]; previous=current;
  // A gpiozero RotaryEncoder step was one full quadrature cycle, not each edge.
  if(phase>=4) { count++; phase-=4; }
  if(phase<=-4) { count--; phase+=4; }
}
void left_edge() { quadrature(left_ab,left_phase,left_count,L_A,L_B); }
void right_edge() { quadrature(right_ab,right_phase,right_count,R_A,R_B); }
String state_locked() {
  unsigned int key=irq_lock();
  int32_t l=(int32_t)left_count, r=(int32_t)right_count;
  irq_unlock(key);
  String s="{\"protocol\":1,\"boot\":"+String(boot_id)+",\"session\":"+String(owner);
  s+=",\"ticks_ms\":"+String((uint32_t)millis())+",\"left\":"+String(l)+",\"right\":"+String(r);
  s+=",\"enabled\":"; s+= enabled ? "true" : "false";
  s+=",\"fault\":\"\"}"; return s;
}
String robot_state() {
  k_mutex_lock(&io_mutex,K_FOREVER); String s=state_locked(); k_mutex_unlock(&io_mutex); return s;
}
String robot_begin(uint32_t session) {
  k_mutex_lock(&io_mutex,K_FOREVER);
  zero_outputs(); owner=(session>0 && session<=0x7fffffff) ? session : 0; sequence=0;
  String s=state_locked(); k_mutex_unlock(&io_mutex); return s;
}
bool robot_drive(uint32_t boot,uint32_t session,uint32_t seq,uint32_t expires,double left,double right) {
  k_mutex_lock(&io_mutex,K_FOREVER);
  int32_t remaining=(int32_t)(expires-(uint32_t)millis());
  bool ok=boot==boot_id && session!=0 && session==owner && seq>sequence &&
    remaining>0 && remaining<=(int32_t)LEASE_MS && isfinite(left) && isfinite(right) &&
    fabs(left)<=1 && fabs(right)<=1;
  if(ok) {
    // Drivers are disabled throughout changes to both channels.
    digitalWrite(L_EN,LOW); digitalWrite(R_EN,LOW);
    wheel(L_RPWM,L_LPWM,left); wheel(R_RPWM,R_LPWM,right);
    sequence=seq; deadline=expires; leased=true; enabled=(left!=0 || right!=0);
    digitalWrite(L_EN,enabled ? HIGH : LOW); digitalWrite(R_EN,enabled ? HIGH : LOW);
  }
  k_mutex_unlock(&io_mutex); return ok;
}
bool robot_stop(uint32_t session,uint32_t seq) {
  k_mutex_lock(&io_mutex,K_FOREVER); bool ok=session==owner && seq>sequence;
  if(ok) { sequence=seq; zero_outputs(); }
  k_mutex_unlock(&io_mutex); return ok;
}
bool robot_led(double value) {
  if(!isfinite(value) || value<0 || value>1) return false;
  k_mutex_lock(&io_mutex,K_FOREVER);
  analogWrite(LED_PIN,(int)lround(value*255)); led_active=value>0;
  led_deadline=millis()+1000;
  k_mutex_unlock(&io_mutex); return true;
}
String robot_imu() { return imu::snapshot(boot_id); }
void setup() {
  pinMode(L_EN,OUTPUT); pinMode(R_EN,OUTPUT);
  for(int pin: {L_RPWM,L_LPWM,R_RPWM,R_LPWM,LED_PIN}) pinMode(pin,OUTPUT);
  zero_outputs(); analogWrite(LED_PIN,0);
  for(int pin: {L_A,L_B,R_A,R_B}) pinMode(pin,INPUT_PULLUP);
  left_ab=(digitalRead(L_A)<<1)|digitalRead(L_B);
  right_ab=(digitalRead(R_A)<<1)|digitalRead(R_B);
  attachInterrupt(digitalPinToInterrupt(L_A),left_edge,CHANGE);
  attachInterrupt(digitalPinToInterrupt(L_B),left_edge,CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_A),right_edge,CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_B),right_edge,CHANGE);
  boot_id=(sys_rand32_get() & 0x7fffffff); if(!boot_id) boot_id=1;
  k_thread_create(&watchdog_thread,watchdog_stack,K_THREAD_STACK_SIZEOF(watchdog_stack),
    watchdog,nullptr,nullptr,nullptr,0,0,K_NO_WAIT);
  Bridge.begin();
  Bridge.provide("robot_begin",robot_begin); Bridge.provide("robot_state",robot_state);
  Bridge.provide("robot_drive",robot_drive); Bridge.provide("robot_stop",robot_stop);
  Bridge.provide("robot_led",robot_led);
  Bridge.provide("robot_imu",robot_imu);
}
void loop() { imu::update(); delay(5); }
