#include <servo_A15_ST_LC_arduino_lib_DR.h> // 包含舵机库头文件
A15_ST_LC se(0);  // 引入舵机库

void setup()
{
  Serial.begin(115200);  // 打开串口，设置波特率为115200 bps
  int idlist[12] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};   //定义id号列表
  float L[3] = {36.5, 100, 123};  //初始化尺寸参数
  float angle_0[12] = {150.1, 129, 138.1, 134.6, 137.8, 137.8, 135, 137.2, 127.4, 124.2, 128, 141}; //初始姿态角度
  int a = 110;
  int b = 110;
  float B = 2 * atan2(a,b);   //中间变量赋值
  float TOi0[4][4] = {{-cos(B / 2),-sin(B / 2),0, -b / 2},{sin(B / 2),-cos(B / 2),0, a / 2},{0,0,1,0},{0,0,0,1}};   //第一条腿变换矩阵
  float TOi1[4][4] = {{cos(B / 2),-sin(B / 2),0, b / 2},{sin(B / 2),cos(B / 2),0, a / 2},{0,0,1,0},{0,0,0,1}};  //第二条腿变换矩阵
  float TOi2[4][4] = {{-cos(B / 2),sin(B / 2),0, -b / 2},{-sin(B / 2),-cos(B / 2),0, -a / 2},{0,0,1,0},{0,0,0,1}};  //第三条腿变换矩阵
  float TOi3[4][4] = {{cos(B / 2),sin(B / 2),0, b / 2},{-sin(B / 2),cos(B / 2),0, -a / 2},{0,0,1,0},{0,0,0,1}}; //第四条腿变换矩阵

  for(int k=0;k<4;k++)
  {
    Serial.print("{");
    delay(100);
    for (int i = 0;i<4;i++)
    {
      Serial.print("{");
      for(int j = 0;j<4;j++)
      {
        if(k==0)
        {
          Serial.print(TOi0[i][j]);     //串口打印第一条腿变换矩阵参数
          delay(100);
        }
        else if(k==1)
        {
          Serial.print(TOi1[i][j]);     //串口打印第二条腿变换矩阵参数
          delay(100);
        }
        else if(k==2)
        {
          Serial.print(TOi2[i][j]);     //串口打印第三条腿变换矩阵参数
          delay(100);
        }
        else if(k==3)
        {
          Serial.print(TOi3[i][j]);     //串口打印第四条腿变换矩阵参数
          delay(100);
        }
        if(j < 3)
        {
          Serial.print(",");
        }
      }
      if(i<3)
      {
        Serial.print("},");
        delay(100);
      }
      else
      {
        Serial.print("}");
      }
    }
    Serial.println("}");
  }
  delay(100);
}
 
void loop()//Arduino的循环语句
{
} 
