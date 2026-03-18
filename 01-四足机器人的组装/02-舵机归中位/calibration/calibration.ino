#include <servo_A15_ST_LC_arduino_lib_DR.h> // 包含舵机库头文件
A15_ST_LC se(0);  // 引入舵机库

void setup()
{
  Serial.begin(115200);  // 打开串口，设置波特率为115200 bps

  se.set_angle(121, 135, 1);  // 将所有舵机角度归中位标定，舵机角度范围为0°-270°，所以中位为135°
}
 
void loop()//Arduino的循环语句
{
} 
