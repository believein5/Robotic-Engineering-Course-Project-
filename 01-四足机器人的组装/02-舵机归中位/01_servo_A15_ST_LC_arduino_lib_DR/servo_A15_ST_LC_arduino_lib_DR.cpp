/****
servo_A15_ST_LC_arduino_lib_DR.cpp
天津市大然科技有限公司-总线舵机库

舵机型号：大然A15-ST型舵机
适用平台：micropython平台（pyboard等）
库版本号：v1.0
测试主控版本：标准pyboard舵机主控板 v2.0
******************/

#include"servo_A15_ST_LC_arduino_lib_DR.h"
#include"Arduino.h"

int servo_sdata[10]={ 0x7b,0x79,0,0,0,0,0x10,0x10,0x10,0x7d };  //发送数组  10bit
int servo_sdata1[4]={0x7E,0,0,0};
int i,id_num,steps,rn,n,rem_step,id_number;
float  angle;
static char flag_Serial = 0;
double cur_angle=0; //返回 舵机实际角度
double exp_angle;   //返回 期望角度
int cur_mode;       //返回 当前模式
int run_time;       //返回 运行时长
String data;

double servo_rpara[10];  //返回参数数组
int servo_recvdata[16];
int u_numm;


A15_ST_LC::A15_ST_LC(byte p = 0):choose(1)
{
	Serial.begin(115200); 
   flag_Serial = p;
}

A15_ST_LC::~A15_ST_LC()
{
//    disattach();
	Serial.begin(115200); 
} 

void A15_ST_LC::senddata(char kk)	{
    char i;
	if(kk==10)
	{
	for(i=0;i<kk;i++)
	  {
		Serial.write(servo_sdata[i]);
	  } 
  }
	  else if(kk==4)	{
	  for(i=0;i<kk;i++)
	  {
		Serial.write(servo_sdata1[i]);
	  } 
	  }

}

void A15_ST_LC::set_angle(int id_num, float  angle, int steps)
 {
    if(steps<=0)    steps=1;
     //目前不支持负角度
    if(angle<0)    angle=0;
    if(angle>275)  angle=275;
    servo_sdata[0] = 123;
    servo_sdata[1] = id_num;
    servo_sdata[2] = (int)((int)(angle/10))%100;
    servo_sdata[3] = ((int)(angle * 10)) % 100;
    servo_sdata[4] = (int)(steps/100);
    servo_sdata[5] = (int)((int)steps% 100);
    servo_sdata[7] = 16;
    servo_sdata[8] = 1;
    servo_sdata[9] = 125;
	  servo_sdata[6] = (servo_sdata[1]+servo_sdata[2]+servo_sdata[3]+servo_sdata[4]+servo_sdata[5]+servo_sdata[7]+servo_sdata[8])%100;
	  senddata(10);
    delay(2);
		servo_sdata[7]=17;
		servo_sdata[6] = (servo_sdata[1]+servo_sdata[2]+servo_sdata[3]+servo_sdata[4]+servo_sdata[5]+servo_sdata[7]+servo_sdata[8])%100;
		//串口发送
		senddata(10);
   delay(2);
}

//多个舵机
void A15_ST_LC::set_angles(int id_list[20], float angle_list[20], int step,int n) 
{
    for(int i=0;i<n;i++)
	{
		preset_angle(id_list[i],angle_list[i],step,1);
	}
	//多舵机同时开始转动
	servo_sdata[1]=121; //0x79广播模式
	servo_sdata[7]=17;  //0x11
	servo_sdata[8]=16;
	servo_sdata[6] = (servo_sdata[1]+servo_sdata[2]+servo_sdata[3]+servo_sdata[4]+servo_sdata[5]+servo_sdata[7]+servo_sdata[8])%100;
    senddata(10);
}


//设置舵机模式
void A15_ST_LC::change_mode(int id_num, int mode_num)
{
    servo_sdata[0] = 123;
    servo_sdata[1] = id_num;
    servo_sdata[7] = 22;
    servo_sdata[8] = 16 + mode_num;
    servo_sdata[9] = 125;
	  servo_sdata[6] = (servo_sdata[1]+servo_sdata[2]+servo_sdata[3]+servo_sdata[4]+servo_sdata[5]+servo_sdata[7]+servo_sdata[8])%100;

	  senddata(10);
    delay(2);
}

//设置舵机编号

void A15_ST_LC::set_id(int id_num, int id_new)
{
	  servo_sdata[0] = 123;
    servo_sdata[1] = id_num;
	  servo_sdata[2] = 0;
    servo_sdata[7] = 0x42;
    servo_sdata[8] = 0; 
    servo_sdata[9] = 125;
	  servo_sdata[6] = (servo_sdata[1]+servo_sdata[2]+servo_sdata[3]+servo_sdata[4]+servo_sdata[5]+servo_sdata[7]+servo_sdata[8])%100;
	  senddata(10);
	  delay(2);
    servo_sdata[0] = 123;
    servo_sdata[1] = id_num;
	  servo_sdata[2] = id_new;
    servo_sdata[7] = 0x44;
    servo_sdata[8] = 0;  //ID号在E2中的地址为0
    servo_sdata[9] = 125;
	  servo_sdata[6] = (servo_sdata[1]+servo_sdata[2]+servo_sdata[3]+servo_sdata[4]+servo_sdata[5]+servo_sdata[7]+servo_sdata[8])%100;
    senddata(10);
	  delay(2);
}   

//设置PID  P参数
void A15_ST_LC::set_pid(int id_num,int pid)
{
	  servo_sdata[0] = 123;
    servo_sdata[1] = id_num;
	  servo_sdata[2] = 0;
    servo_sdata[7] = 0x42;
    servo_sdata[8] = 0; 
    servo_sdata[9] = 125;
	  servo_sdata[6] = (servo_sdata[1]+servo_sdata[2]+servo_sdata[3]+servo_sdata[4]+servo_sdata[5]+servo_sdata[7]+servo_sdata[8])%100;
	  senddata(10);
	  delay(2);
	
    servo_sdata[0] = 123;
    servo_sdata[1] = id_num;
	  servo_sdata[2] = pid;
    servo_sdata[7] = 0x44;
    servo_sdata[8] = 3;
    servo_sdata[9] = 125;
	  servo_sdata[6] = (servo_sdata[1]+servo_sdata[2]+servo_sdata[3]+servo_sdata[4]+servo_sdata[5]+servo_sdata[7]+servo_sdata[8])%100;

	  senddata(10);
	  delay(2);
}

//设置轮子模式下速度
void A15_ST_LC::set_speed(int id_num,int speed)
{
   servo_sdata[0] = 123;
    servo_sdata[1] = id_num;
    servo_sdata[7] = 22;
    servo_sdata[8] = 16 + 4;
    servo_sdata[9] = 125;
   servo_sdata[6] = (servo_sdata[1]+servo_sdata[2]+servo_sdata[3]+servo_sdata[4]+servo_sdata[5]+servo_sdata[7]+servo_sdata[8])%100;

    senddata(10);
    delay(2);
    servo_sdata[0] = 123;
    servo_sdata[1] = id_num;
    if(speed > 0)
        servo_sdata[2] = 33;
    else if(speed < 0)
        {servo_sdata[2] = 34;    speed = -speed;}
    else
        servo_sdata[2] = 32;
    speed=speed+150;   
    servo_sdata[4] = (int)(speed / 10);
    servo_sdata[5] = (int)((speed) % 10);
    servo_sdata[7] = 32;
    servo_sdata[8] = 1;
    servo_sdata[9] = 125;
	  servo_sdata[6] = (servo_sdata[1]+servo_sdata[2]+servo_sdata[3]+servo_sdata[4]+servo_sdata[5]+servo_sdata[7]+servo_sdata[8])%100;
    
    senddata(10);
	  delay(2);
}

//舵机返回值

float A15_ST_LC::get_state(int id_num, int para_num,int o_m)   //特别注意 不能多个舵机同时返回数据 即除使用一个舵机外、不允许使用广播模式（121）
{
  if (id_num == 121 && o_m == 0)
  {
    return 0; 
  }
  else if(id_num == 121 && o_m > 1)
  {
    return 0; 
  }
  else
  {
    servo_sdata[0] = 123;
    servo_sdata[1] = id_num;
    servo_sdata[7] = 0x13;
    servo_sdata[9] = 125;
		servo_sdata[6] = (servo_sdata[1]+servo_sdata[2]+servo_sdata[3]+servo_sdata[4]+servo_sdata[5]+servo_sdata[7]+servo_sdata[8])%100;
    
    u_numm=0;
    senddata(10);
    char i=0;
    int t=1000;
    bool n_s = 1;
    char num =16;
   while (Serial.available()<num&&t>0)
   {
     t-=1;
     if(Serial.available()>0&&n_s)
     {
       if(Serial.read()==123)
       {
         n_s=0;
         servo_recvdata[0] = 123;
         u_numm = 1;
       }
     }
   }
   while(Serial.available()>0)
   {
      servo_recvdata[u_numm] = (int)Serial.read();
      u_numm ++;
   }
   if(u_numm==num)
   {
      id_number = servo_recvdata[1];
      cur_angle = (double)(servo_recvdata[2] * 10 + servo_recvdata[3] * 0.1);
      exp_angle = servo_recvdata[4] * 10 + servo_recvdata[5] * 0.1;
      run_time = servo_recvdata[6] * 100 + servo_recvdata[7];
      servo_rpara[0]=id_number;
      servo_rpara[1]=cur_angle;
      servo_rpara[2]=exp_angle;
      servo_rpara[3]=run_time;      
      if(para_num==1)
        return id_number;
      else if(para_num == 2)
          return cur_angle;
      else if(para_num == 3)
          return exp_angle;
      else if(para_num == 4)
          return run_time;
      else if(para_num == 0)
      {
          cur_mode = servo_recvdata[8];
          servo_rpara[4]= cur_mode; 
      }   
   }
   else return -1;  //返回数据失败  可做读取失败标志位
  }
}
//写E2PROM
void A15_ST_LC::write_e2(int id_num, int address, int value)
{
    servo_sdata[0] = 123;
    servo_sdata[1] = id_num;
    servo_sdata[2] = 0;
    servo_sdata[7] = 0x42;
    servo_sdata[8] = 0; 
    servo_sdata[9] = 125;
    servo_sdata[6] = (servo_sdata[1]+servo_sdata[2]+servo_sdata[3]+servo_sdata[4]+servo_sdata[5]+servo_sdata[7]+servo_sdata[8])%100;
    /*for(i=0;i<10;i++) 
    {
      Serial.write(servo_sdata[i]);
    }*/
    senddata(10);
    delay(2);
    servo_sdata[0] = 123;
    servo_sdata[1] = id_num;
    servo_sdata[2] = value;
    servo_sdata[7] = 0x44;
    servo_sdata[8] = address;  //E2中的地址
    servo_sdata[9] = 125;
    servo_sdata[6] = (servo_sdata[1]+servo_sdata[2]+servo_sdata[3]+servo_sdata[4]+servo_sdata[5]+servo_sdata[7]+servo_sdata[8])%100;
    senddata(10);
    delay(2);
}
//读E2PROM指定地址的参数值
int A15_ST_LC::read_e2(int id_num, int address)
{
    servo_sdata[0] = 123;
    servo_sdata[1] = id_num;
    servo_sdata[2] = 0;
    servo_sdata[3] = 0;
    servo_sdata[4] = 0;
    servo_sdata[5] = 0;
    servo_sdata[7] = 0x45;
    servo_sdata[8] = address; 
    servo_sdata[9] = 125;
    servo_sdata[6] = (servo_sdata[1]+servo_sdata[2]+servo_sdata[3]+servo_sdata[4]+servo_sdata[5]+servo_sdata[7]+servo_sdata[8])%100;
    
    u_numm=0;
    senddata(10);
    char i=0;
    int t=1000;
    bool n_s = 1;
    char num =16;
   while (Serial.available()<num&&t>0)
   {
     t-=1;
     if(Serial.available()>0&&n_s)
     {
       if(Serial.read()==123)
       {
         n_s=0;
         servo_recvdata[0] = 123;
         u_numm = 1;
       }
     }
   }
   while(Serial.available()>0)
   {
      servo_recvdata[u_numm] = (int)Serial.read();
      u_numm ++;
   }
   if(u_numm==num)
   {
     return servo_recvdata[3];
   }
    else return -1;  //返回数据失败  可做读取失败标志位
    
}
//返回E2PROM的全部参数值
void A15_ST_LC::read_e2_all(int id_num)
{
    servo_sdata[0] = 123;
    servo_sdata[1] = id_num;
    servo_sdata[2] = 0;
    servo_sdata[3] = 0;
    servo_sdata[4] = 0;
    servo_sdata[5] = 0;
    servo_sdata[7] = 0x46;
    servo_sdata[8] = 0; 
    servo_sdata[9] = 125;
    servo_sdata[6] = (servo_sdata[1]+servo_sdata[2]+servo_sdata[3]+servo_sdata[4]+servo_sdata[5]+servo_sdata[7]+servo_sdata[8])%100;
    u_numm=0;
    senddata(10);
    char i=0;
    int t=1000;
    bool n_s = 1;
    char num =16;
   while (Serial.available()<num&&t>0)
   {
     t-=1;
     if(Serial.available()>0&&n_s)
     {
       if(Serial.read()==123)
       {
         n_s=0;
         servo_recvdata[0] = 123;
         u_numm = 1;
       }
     }
   }
   while(Serial.available()>0)
   {
      servo_recvdata[u_numm] = (int)Serial.read();
      u_numm ++;
   }
   if(u_numm==num)
   {
     //接收到的数据保存在servo_recvdata[]中
   }
}
//解锁电机保护状态
void A15_ST_LC::unlock_stall(int id_num)
{
		servo_sdata[0] = 123;  //0x7B
		servo_sdata[1] = id_num;
		servo_sdata[2] = 13;
		servo_sdata[3] = 50;
		servo_sdata[4] = 0;
		servo_sdata[5] = 1;
		servo_sdata[7] = 0x30;  
		servo_sdata[8] = 0;   
		servo_sdata[9] = 125; //0x7D
		servo_sdata[6] = (servo_sdata[1]+servo_sdata[2]+servo_sdata[3]+servo_sdata[4]+servo_sdata[5]+servo_sdata[7]+servo_sdata[8])%100;
		//发送数组
		senddata(10);
		delay(20);
}
//E2PROM初始化
void A15_ST_LC::e2_init(int id_num)
{
    servo_sdata[0] = 123;
    servo_sdata[1] = id_num;
    servo_sdata[2] = 0;
    servo_sdata[3] = 0;
    servo_sdata[4] = 0;
    servo_sdata[5] = 0;
    servo_sdata[7] = 0x43;
    servo_sdata[8] = 0; 
    servo_sdata[9] = 125;
    servo_sdata[6] = (servo_sdata[1]+servo_sdata[2]+servo_sdata[3]+servo_sdata[4]+servo_sdata[5]+servo_sdata[7]+servo_sdata[8])%100;
    
    senddata(10);
    delay(2);
}
void A15_ST_LC::preset_angle(int id_num, float  angle, int steps, int rn)
 {
    if(steps<=0)    steps=1;
     //目前不支持负角度
    if(angle<0)    angle=0;
    if(angle>275)  angle=275;
    servo_sdata[0] = 123;
    servo_sdata[1] = id_num;
    servo_sdata[2] = (int)((int)(angle/10))%100;
    servo_sdata[3] = ((int)(angle * 10)) % 100;
    servo_sdata[4] = (int)(steps/100);
    servo_sdata[5] = (int)((int)steps% 100);
    servo_sdata[7] = 16;
    servo_sdata[8] = 1;
    servo_sdata[9] = 125;
    servo_sdata[6] = (servo_sdata[1]+servo_sdata[2]+servo_sdata[3]+servo_sdata[4]+servo_sdata[5]+servo_sdata[7]+servo_sdata[8])%100;
    senddata(10);
    delay(2);
    if(rn == 0)
    {
      servo_sdata[7] = 17;
      servo_sdata[6] = (servo_sdata[1]+servo_sdata[2]+servo_sdata[3]+servo_sdata[4]+servo_sdata[5]+servo_sdata[7]+servo_sdata[8])%100;
      senddata(10);
      delay(2);
      }
    
}
