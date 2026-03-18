#include <servo_A15_ST_LC_arduino_lib_DR.h> // 包含舵机库头文件
A15_ST_LC se(0);  // 引入舵机库

void setup()
{
  Serial.begin(115200);  // 打开串口，设置波特率为115200 bps
  int id = 1;
  se.set_id(121, id);  // 将舵机的id号改为设定的标号（这里改为了1号）
  delay(100);
  
  //测试程序
  se.set_angle(id, 0, 10);  // 控制修改id号后的舵机转动到0度，步数为10表示以较快速度转动
  delay(1000);
  se.set_angle(id, 100, 10);  // 控制修改id号后的舵机转动到100度，步数为10表示以较快速度转动
  delay(1000);
  float angle;
  angle = se.get_state(id, 2, 0);  // 读取修改id号后的舵机的当前角度
  Serial.println(angle);
}
 
void loop()//Arduino的循环语句
{
} 
