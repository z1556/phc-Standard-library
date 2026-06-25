#include "stm32f10x.h"
#include "delay.h"
#include "timer.h"
#include "LED.h"
#include "Key.h"
#include "Oled.h"
#include "PID.h"
#include "Motor.h"
#include "BlueSerial.h"
#include "to_esp.h"


#include <math.h>
#include <string.h>
#include <stdlib.h>
/*角度环PID参数*/
PID_t AnglePID = {	
	.Kp = 3.6,
	.Ki = 0.2,
	.Kd = 3,
	
	.OutMax = 100,
	.OutMin = -100,
	
	.OutOffset = 3,
};

/*速度环PID参数*/
PID_t SpeedPID = {	
	.Kp = 2,
	.Ki = 0.05,
	.Kd = 0,
	
	.OutMax = 10,
	.OutMin = -10,
};

/*转向环PID参数*/
PID_t TurnPID = {	
	.Kp = 2,
	.Ki = 1,
	.Kd = 0,
	
	.OutMax = 30,
	.OutMin = -30,
};


uint8_t KeyNum , RunFlag, Serial_Send_Flag;

int16_t AX, AY, AZ, GX, GY, GZ;
uint8_t TimerErrorFlag;
uint16_t TimerCount;

int16_t GY_Cali;

float AngleAcc;
float AngleAcc_Offset;
float AngleAcc_Cali;
float AngleAcc_Filter;
float AngleDelta;
float Angle = 0.0;

float GY_Offset = 45.0;

float SpeedLeft, SpeedRight;
float AveSpeed, DifSpeed;

float AvePWM, DifPWM;
int16_t PWML, PWMR;

uint8_t OneTime_Flag;

#define ANGLE_T				10
#define SPEED_T				50
#define SEND_T				200


int main(void)
{
	OLED_Init();
	MPU6050_Init();
	LED_Init();
	Timer_Init();
	Key_Init();
	BlueSerial_Init();
	Motor_Init();
	Encoder_Init();
	esp_Init();
	
	Timer_Init();
	
	OLED_Clear();
	BlueSerial_ClearBuffer();
	
	
	while(1)
	{
		if(RunFlag){LED_ON();} else {LED_OFF();}
		if(Key_Check(KEY_1, KEY_SINGLE))
		{
			if(RunFlag == 0)
			{
				PID_Init(&AnglePID);
				PID_Init(&SpeedPID);
				PID_Init(&TurnPID);
				RunFlag = 1;
			}
			else 
			{
				RunFlag = 0;
			}
		}
		OLED_Clear();
		if(RunFlag)
		{
			
			if(Key_Check(KEY_2, KEY_SINGLE))
			{
				AnglePID.Kp += 0.1;
			}
			if(Key_Check(KEY_3, KEY_SINGLE))
			{
				AnglePID.Ki += 0.1;
			}
			if(Key_Check(KEY_4, KEY_SINGLE))
			{
				AnglePID.Kd += 0.1;
			}
		
			if(Serial_Send_Flag == 1)
			{
				Serial_Send_Flag = 0;
				Serial_Printf("Angle = %.2f\r\n", Angle);
				if(!OneTime_Flag)
				{
					OneTime_Flag = 1;
					Serial_Printf("AnglePID.Kp = %.2f\r\n", AnglePID.Kp);
					Serial_Printf("AnglePID.Ki = %.2f\r\n", AnglePID.Ki);
					Serial_Printf("AnglePID.Kd = %.2f\r\n", AnglePID.Kd);
				}
				
			}
		
		
			/*蓝牙串口*/
			if (BlueSerial_ReceiveFlag())	//判断是否收到蓝牙数据包
			{
				BlueSerial_Receive();		//收到数据包，接收并解析数据包
				
				/*摇杆数据包，格式为：[joystick,LH,LV,RH,RV]*/
				if (strcmp(BlueSerial_StringArray[0], "joystick") == 0)
				{
					/*得到摇杆数据，转换为数值*/
					int8_t LH = atoi(BlueSerial_StringArray[1]);
					int8_t LV = atoi(BlueSerial_StringArray[2]);
					int8_t RH = atoi(BlueSerial_StringArray[3]);
					int8_t RV = atoi(BlueSerial_StringArray[4]);
					
					static float lastSpeedTarget = 0;
					float newSpeedTarget = (float)LV / 50;
					newSpeedTarget = fmaxf(fminf(newSpeedTarget, 5.0), -5.0);
					SpeedPID.Target = 0.8f * lastSpeedTarget + 0.2f * newSpeedTarget;
					lastSpeedTarget = SpeedPID.Target;
					
					// 转向环也需要同样处理（可选）
					static float lastTurnTarget = 0;
					float newTurnTarget = (float)RH / 50;
					newTurnTarget = fmaxf(fminf(newTurnTarget, 30.0), -30.0);
					TurnPID.Target = 0.8f * lastTurnTarget + 0.2f * newTurnTarget;
					lastTurnTarget = TurnPID.Target;
				}
				/*按键数据包，格式为：[key,按键名称,down/up]*/
				else if (strcmp(BlueSerial_StringArray[0], "key") == 0)
				{
					if (strcmp(BlueSerial_StringArray[1], "1") == 0 
					 && strcmp(BlueSerial_StringArray[2], "up") == 0)		//收到数据包[key,1,up]
					{
						Key_Flag[KEY_1] |= KEY_SINGLE;		//触发平衡车K1键按下
					}
					else if (strcmp(BlueSerial_StringArray[1], "2") == 0 
							&& strcmp(BlueSerial_StringArray[2], "up") == 0)	//收到数据包[key,2,up]
					{
						Key_Flag[KEY_2] |= KEY_SINGLE;		//触发平衡车K2键按下
					}
					else if (strcmp(BlueSerial_StringArray[1], "3") == 0 
							&& strcmp(BlueSerial_StringArray[2], "up") == 0)	//收到数据包[key,3,up]
					{
						Key_Flag[KEY_3] |= KEY_SINGLE;		//触发平衡车K3键按下
					}
					else if (strcmp(BlueSerial_StringArray[1], "4") == 0 
							&& strcmp(BlueSerial_StringArray[2], "up") == 0)	//收到数据包[key,3,up]
					{
						Key_Flag[KEY_4] |= KEY_SINGLE;		//触发平衡车K3键按下
					}
				}
			}
			//测试
			
			OLED_Printf(0, 0, OLED_6X8, "Angle  AveSp  DifSp");
			OLED_Printf(0, 10, OLED_6X8, "%+06.1f %+06.1f %+06.1f", Angle, AveSpeed, DifSpeed);
			OLED_Printf(0, 18, OLED_6X8, "POut   IOut   DOut");
			OLED_Printf(0, 26, OLED_6X8, "%+06.1f %+06.1f %+06.1f", AnglePID.POut, AnglePID.IOut, AnglePID.DOut);
			
			OLED_DrawLine(0, 36, 127, 36);
			
			OLED_Printf(0, 40, OLED_6X8, "PWML:%+05d PWMR:%+05d", PWML, PWMR);
			OLED_Printf(0, 48, OLED_6X8, "SpdL:%+05.1f SpdR:%+05.1f", SpeedLeft, SpeedRight);
			OLED_Printf(0, 56, OLED_6X8, "%+06.1f %+06.1f %+06.1f", AnglePID.Kp, AnglePID.Ki, AnglePID.Kd);
			OLED_Update();
		}
		else
		{
			OLED_ShowString(0, 0,  "    肥仔毕设    ", OLED_8X16);
			OLED_ShowString(4, 16, " 平衡车测试程序 ", OLED_8X16);
			OLED_Printf(0, 32, OLED_6X8, "SpdL:%+05.1f SpdR:%+05.1f", SpeedLeft, SpeedRight);
			OLED_Update();
			OneTime_Flag = 0;
		}
	}
}
void TIM1_UP_IRQHandler(void)//1ms进行一次
{
	
	static uint16_t SensorCount0, SensorCount1, SensorCount2;
	static uint16_t RunCount0, RunCount1;
	
	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
	{
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
		
		/*定时器定时中断，每隔1ms自动执行一次*/
		
		/*驱动非阻塞式按键*/
		Key_Tick();
		
		SensorCount0 ++;
		if (SensorCount0 >= ANGLE_T)		//每隔ANGLE_T定义的时间执行一次
		{
			SensorCount0 = 0;
			
			/*姿态解析，得到平衡车角度*/
			
			/*获取陀螺仪加速度计原始数据*/
			MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
			
			/*陀螺仪数据校准*/
			GY_Cali = GY + GY_Offset;
			
			/*计算加速度计角度*/
			AngleAcc = -atan2(AX, AZ) / 3.1415926535 * 180;
			
			/*计算陀螺仪角度增量*/
			AngleDelta = GY_Cali / 32768.0 * 2000.0 * (ANGLE_T / 1000.0);
			
			/*中心角度校准*/
			AngleAcc_Cali = AngleAcc + AngleAcc_Offset;
			
			/*对加速度计角度进行一阶低通滤波，使其更平滑*/
			float Alpha0 = 0.8;
			AngleAcc_Filter = Alpha0 * AngleAcc_Filter + (1 - Alpha0) * AngleAcc_Cali;
			
			/*角度累加陀螺仪角度增量，得到新的角度值*/
			Angle += AngleDelta;
			
			/*新的角度值与加速度计角度进行互补滤波，抑制漂移*/
			float Alpha1 = fabs(DifSpeed) / 5.0 * 0.02 + 0.005;		//根据差速动态调整滤波参数
			if (Alpha1 > 0.02) {Alpha1 = 0.02;}						//参数限幅
			Angle = Alpha1 * AngleAcc_Filter + (1 - Alpha1) * Angle;//互补滤波得到角度值
			
			/*平衡车倒地后，自动停止*/
			if (Angle > 50 || Angle < -50)
			{
				if (RunFlag)
				{
					RunFlag = 0;
				}
			}
		}
		
		SensorCount1 ++;
		if (SensorCount1 >= SPEED_T)		//每隔SPEED_T定义的时间执行一次
		{
			SensorCount1 = 0;
			
			/*通过编码器获取电机旋转速度*/
			SpeedLeft = Encoder_Get(1) / 408.0 / (SPEED_T / 1000.0);
			SpeedRight = Encoder_Get(2) / 408.0 / (SPEED_T / 1000.0);
			
			/*获取均速和差速*/
			AveSpeed = (SpeedLeft + SpeedRight) / 2.0;
			DifSpeed = SpeedLeft - SpeedRight;
		}
		
		//测试发送数据
		SensorCount2++;
		if (SensorCount2 >= SEND_T)
		{
			SensorCount2 = 0;  
			Serial_Send_Flag = 1; // 只标记，不发送
		}
		
		/*PID控制*/
		if (RunFlag)
		{
			RunCount0 ++;
			if (RunCount0 >= ANGLE_T)		//每隔ANGLE_T定义的时间执行一次
			{
				RunCount0 = 0;
				
				/*角度环PID计算*/
				AnglePID.Actual = Angle;
				PID_Update(&AnglePID);
				AvePWM = -AnglePID.Out;		//角度环输出作用于平均PWM
				
				/*平均PWM和差分PWM，合成左轮PWM和右轮PWM*/
				PWML = AvePWM + DifPWM;
				PWMR = AvePWM - DifPWM;
				
				/*PWM限幅*/
				if (PWML > 100) {PWML = 100;} else if (PWML < - 100) {PWML = -100;}
				if (PWMR > 100) {PWMR = 100;} else if (PWMR < - 100) {PWMR = -100;}
				
				/*PWM输出至电机*/
				Motor_SetPWM(1, PWML);
				Motor_SetPWM(2, PWMR);
			}
			
			RunCount1 ++;
			if (RunCount1 >= SPEED_T)		//每隔SPEED_T定义的时间执行一次
			{
				RunCount1 = 0;
				
				/*速度环PID计算*/
				SpeedPID.Actual = AveSpeed;
				PID_Update(&SpeedPID);
				AnglePID.Target = SpeedPID.Out;	//速度环输出作用于角度环输入
				
				/*转向环PID计算*/
				TurnPID.Actual = DifSpeed;
				PID_Update(&TurnPID);
				DifPWM = TurnPID.Out;		//转向环输出作用于差分PWM
			}
		}
		else
		{
			Motor_SetPWM(1, 0);				//RunFlag为0时，电机停止
			Motor_SetPWM(2, 0);
		}
	}
}