"""Compile/run the actual sketch's control logic against fake GPIO/time/RPC APIs.

This verifies firmware logic, not Zephyr scheduling, pin voltage or physical IO.
"""

import subprocess
from pathlib import Path


def test_actual_firmware_expiry_replay_gpio_and_quadrature(tmp_path):
    root = Path(__file__).resolve().parents[2]
    for folder in ("zephyr", "zephyr/random"):
        (tmp_path / folder).mkdir(exist_ok=True, parents=True)
    (tmp_path / "zephyr/kernel.h").write_text("#pragma once\n")
    (tmp_path / "zephyr/random/random.h").write_text("#pragma once\n")
    (tmp_path / "Arduino_RouterBridge.h").write_text(r"""
#pragma once
#include <cstdint>
#include <string>
#include <initializer_list>
#include <cassert>
#include <vector>
using String = std::string;
// Arduino's String numeric constructors are supplied by replacing the typedef below.
class ArduinoString : public std::string {
public:
  using std::string::string;
  ArduinoString(const std::string &s): std::string(s) {}
  ArduinoString(uint32_t n): std::string(std::to_string(n)) {}
  ArduinoString(int32_t n): std::string(std::to_string(n)) {}
};
#define String ArduinoString
uint32_t fake_ms=1000;
int pins[100]={};
std::vector<std::pair<int,int>> writes;
uint32_t millis() { return fake_ms; }
void digitalWrite(int p,int v) { pins[p]=v; writes.emplace_back(p,v); }
void analogWrite(int p,int v) { pins[p]=v; writes.emplace_back(p,v); }
int digitalRead(int p) { return pins[p]; }
void pinMode(int,int) {}
int digitalPinToInterrupt(int p) { return p; }
void attachInterrupt(int,void(*)(),int) {}
void delay(int) {}
#define LOW 0
#define HIGH 1
#define OUTPUT 1
#define INPUT_PULLUP 2
#define CHANGE 3
#define K_FOREVER 0
#define K_NO_WAIT 0
#define K_MUTEX_DEFINE(x) int x=0
#define K_THREAD_STACK_DEFINE(x,n) char x[n]
#define K_THREAD_STACK_SIZEOF(x) sizeof(x)
struct k_thread {};
void k_mutex_lock(int*,int) {}
void k_mutex_unlock(int*) {}
void k_msleep(int) {}
void k_thread_create(k_thread*,char*,size_t,void(*)(void*,void*,void*),void*,void*,void*,int,int,int) {}
unsigned int irq_lock() { return 0; }
void irq_unlock(unsigned int) {}
uint32_t sys_rand32_get() { return 42; }
struct FakeBridge { void begin() {} template<class T> void provide(const char*,T) {} } Bridge;
""")
    (tmp_path / "Wire.h").write_text(r"""
struct FakeWire {
  uint8_t regs[256]={}, reg=0, addr=0;
  int count=0, writes=0, starts=0;
  bool short_read=false;
  void begin() { ++starts; }
  void beginTransmission(uint8_t a) { addr=a; count=0; }
  void write(uint8_t v) {
    if (count++==0) reg=v;
    else { regs[reg]=v; ++writes; }
  }
  int endTransmission(bool=true) { return addr!=0x69; }
  size_t requestFrom(uint8_t, size_t n) { return short_read ? n-1 : n; }
  int read() { return regs[reg++]; }
} Wire;
""")
    source = tmp_path / "control.cpp"
    source.write_text(
        '#include "'
        + str(root / "firmware/robot_io/sketch/sketch.ino")
        + '"\n'
        + r"""
int main() {
  setup();
  assert(!enabled && pins[L_EN]==0 && pins[R_EN]==0);
  loop(); assert(!Wire.starts);
  assert(robot_imu()=="null");
  Wire.regs[0x75]=0x10; loop(); assert(!Wire.writes);
  assert(robot_imu()=="{\"unsupported\":16}");
  Wire.regs[0x75]=0x71;
  Wire.regs[0x3a]=1; Wire.regs[0x3b]=0xff; Wire.regs[0x3c]=0xfe;
  Wire.regs[0x3f]=0x40; Wire.regs[0x41]=0x55; Wire.regs[0x48]=131;
  loop(); assert(robot_imu()=="[1,42,1000,113,-2,0,16384,0,0,131]");
  Wire.regs[0x3a]=0; fake_ms+=51; loop(); assert(robot_imu()=="null");
  Wire.short_read=true; loop(); assert(robot_imu()=="null");
  fake_ms+=1001; loop(); assert(!imu::active);
  assert(!enabled && !owner);
  fake_ms=1000;
  robot_begin(7);
  assert(robot_drive(42,7,1,1250,0.5,-0.5));
  assert(enabled && pins[L_RPWM]>0 && pins[L_LPWM]==0);
  assert(pins[R_RPWM]==0 && pins[R_LPWM]>0);
  assert(!robot_drive(42,7,1,1250,1,1)); // Replay.
  assert(!robot_drive(43,7,2,1250,1,1)); // Reset identity.
  assert(!robot_drive(42,8,2,1250,1,1)); // Wrong owner.
  assert(!robot_drive(42,7,2,1000,1,1)); // Expired.
  assert(!robot_drive(42,7,2,1251,1,1)); // Excess lease.
  assert(!robot_drive(42,7,2,1250,NAN,1));
  fake_ms=1250; watchdog_tick();
  assert(!enabled && owner==0 && pins[L_EN]==0 && pins[R_EN]==0);
  assert(pins[L_RPWM]==0 && pins[R_LPWM]==0);
  assert(!robot_drive(42,7,3,1500,1,1)); // Cannot replay after timeout.
  robot_begin(9);
  assert(robot_drive(42,9,1,1500,-0.5,0.5));
  robot_stop(9,2);
  assert(!robot_drive(42,9,1,1500,0.5,0.5));
  assert(!enabled);
  // Full quadrature cycle is one encoder count; bouncing does not multiply it.
  pins[L_A]=1; left_edge(); pins[L_B]=1; left_edge();
  pins[L_A]=0; left_edge(); pins[L_B]=0; left_edge();
  assert(left_count==1);
  pins[L_A]=1; left_edge(); pins[L_A]=0; left_edge();
  assert(left_count==1);
  robot_led(0.5); assert(pins[LED_PIN]>0);
  fake_ms+=1000; watchdog_tick(); assert(pins[LED_PIN]==0);
  // Unsigned millis rollover must not extend a lease forever.
  fake_ms=0xfffffff0; robot_begin(10);
  assert(robot_drive(42,10,1,0x80,0.2,0.2));
  fake_ms=0x80; watchdog_tick(); assert(!enabled && owner==0);
}
"""
    )
    binary = tmp_path / "control"
    subprocess.run(
        ["g++", "-std=c++17", "-I", str(tmp_path), str(source), "-o", str(binary)],
        check=True,
        capture_output=True,
        text=True,
    )
    subprocess.run([str(binary)], check=True, capture_output=True, text=True)
