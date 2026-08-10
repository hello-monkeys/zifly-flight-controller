/**************************************************************

 ***************************************************************/
#include "ALL_DEFINE.h"
#include "spl06.h"
#include "Uart1.h"


volatile uint32_t SysTick_count; //系统时间计数
volatile uint8_t spl_flag; //系统时间计数
_st_Mpu MPU6050;   //MPU6050原始数据
_st_Mag AK8975;
_st_AngE Angle;    //当前角度姿态值
_st_Remote Remote; //遥控通道值


_st_ALL_flag ALL_flag; //系统标志位，包含解锁标志位等

_st_FlightData FlightData;
st_Command Command;
PidObject pidRateX; //内环PID数据
PidObject pidRateY;
PidObject pidRateZ;

PidObject pidPitch; //外环PID数据
PidObject pidRoll;
PidObject pidYaw;

PidObject pidHeightRate;
PidObject pidHeightHigh;

PidObject Flow_PosPid_x;    //外环光流
PidObject Flow_PosPid_y;

PidObject Flow_SpeedPid_x;  //内环光流
PidObject Flow_SpeedPid_y;

void pid_param_Init(void); //PID控制参数初始化，改写PID并不会保存数据，请调试完成后直接在程序里更改 再烧录到飞控


/**************************************************************
 *  整个系统外设和传感器初始化
 * @param[in] 
 * @param[out] 
 * @return     
 ***************************************************************/
void ALL_Init(void)
{
	float STBy;
	IIC_Init();             //I2C初始化

	pid_param_Init();       //PID参数初始化
	 
	LEDInit();              //LED闪灯初始化
USART3_Config();

	MpuInit();              //MPU6050初始化
ANO_Uart1_Init(19200);   //接光流模块
	NRF24L01_init();				//2.4G遥控通信初始化
	
	TIM2_PWM_Config();			//4路PWM初始化
	
	if(spl0601_init() >=1)	 //气压计初始化
	{	  	
		  while(1)
			{ 
				STBy++;
			//	GPIOB->BSRR = GPIO_Pin_9;  //亮一个LED
				if(STBy>=100000)
				{
						spl_flag=0; 
					//	SPL_Err = 1;
					  break;
				}								
			}
			Serial_SendString("SPL06 IS READY!\r\n");
	}
	else
	{
			spl_flag=1;
		//  SPL_Err = 0;
	}
	
	delay_ms(5000);         //延时等待输出气压计稳定，避免刚上电前几秒会有温升问题，海拔气压高度计模块会延迟几秒输出
	
	//TIM3_Config();					//系统工作周期初始化 w 
	
}


/**************************************************************
 *  初始化PID参数
 * @param[in] 
 * @param[out] 
 * @return     
 ***************************************************************/
void pid_param_Init(void)
{
	
//////////////////内环速度PID///////////////////////	
	
	pidRateX.kp = 2.0f;
	pidRateY.kp = 2.0f;
	pidRateZ.kp = 4.0f;
	
	pidRateX.ki = 0.0f;
	pidRateY.ki = 0.0f;
	pidRateZ.ki = 0.0f;	
	
	pidRateX.kd = 0.08f;
	pidRateY.kd = 0.08f;
	pidRateZ.kd = 0.5f;	
	
/////////////外环角度PID///////////////////////////
	
	pidPitch.kp = 7.0f;
	pidRoll.kp = 7.0f;
	pidYaw.kp = 7.0f;	
	
	pidPitch.ki = 0.0f;
	pidRoll.ki = 0.0f;
	pidYaw.ki = 0.0f;	
	
	pidPitch.kd = 0.0f;
	pidRoll.kd = 0.0f;
	pidYaw.kd = 0.0f;	
	
	
//	pidHeightRate.kp = 1.3f; //0.5f
//	pidHeightRate.kd = 0.35f;
//	
//	pidHeightHigh.ki = 0.05f;
//	pidHeightHigh.kp = 0.3f;//0.32f


		//内环PID参数 速度
	pidHeightRate.kp = 1.2f; //1.2f
	pidHeightRate.ki = 0.04f;
	pidHeightRate.kd = 0.085f;
		//外环PID参数
	pidHeightHigh.kp = 1.2f;//1.2f
	pidHeightHigh.ki = 0.00f;
	pidHeightHigh.kd = 0.085f;//0.085f
	
	
/////////////////////////////////////////////////////////////////////

	//X内环光流PID参数  速度
	
	Flow_SpeedPid_x.kp = 0.610f;//比例  0.600f
	Flow_SpeedPid_x.ki = 0.000f;//积分
	Flow_SpeedPid_x.kd = 0.400f;//微分
	
	//X外环光流PID参数  位置
	
	Flow_PosPid_x.kp = 2.200f;//比例  2.000f
	Flow_PosPid_x.ki = 0.000f;//积分
	Flow_PosPid_x.kd = 0.006f;//微分
	
	//////////////////////////////////////////////////////////
	
		//Y内环光流PID参数 速度
	
	Flow_SpeedPid_y.kp = 0.610f;//比例
	Flow_SpeedPid_y.ki = 0.000f;//积分
	Flow_SpeedPid_y.kd = 0.400f;//微分
	
	//Y外环光流PID参数 位置 
	
	Flow_PosPid_y.kp = 2.200f;//比例
	Flow_PosPid_y.ki = 0.00f;//积分
	Flow_PosPid_y.kd = 0.006f;//微分

///////////////////////////////////////////////////////////////////
	


	Command.FlightMode = NORMOL;  //初始化为姿态飞行模式
}















