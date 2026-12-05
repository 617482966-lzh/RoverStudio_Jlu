#include "usartx.h"
#include "can_telemetry.h"
SEND_DATA Send_Data;
RECEIVE_DATA Receive_Data;
SEND_AutoCharge_DATA Send_AutoCharge_Data;
/**************************************************************************
Function: Usartx3, Usartx1,Usartx5 and CAN send data task 
Input   : none
Output  : none
函数功能：串口3、串口1、串口5、CAN发送数据任务
入口参数：无
返回  值：无
**************************************************************************/
void data_task(void *pvParameters)
{
	 u32 lastWakeTime = getSysTickCnt();
	
   while(1)
    {	
			//The task is run at 20hz
			//此任务以20Hz的频率运行
			vTaskDelayUntil(&lastWakeTime, F2T(RATE_20_HZ));
			if(Check==0)
			{
				//Assign the data to be sent
				//对要进行发送的数据进行赋值
				data_transition(); 
				USART1_SEND();     //Serial port 1 sends data //串口1发送数据
				USART3_SEND();     //Serial port 3 (ROS) sends data  //串口3(ROS)发送数据
				USART5_SEND();		 //Serial port 5 sends data //串口5发送数据
				CAN_Telemetry_Send(); // Independent motor feedback extension.
			}
		}
}
/**************************************************************************
Function: The data sent by the serial port is assigned
Input   : none
Output  : none
函数功能：串口发送的数据进行赋值
入口参数：无
返回  值：无
**************************************************************************/
void data_transition(void)
{
	Send_Data.Sensor_Str.Frame_Header = FRAME_HEADER; //Frame_header //帧头
	Send_Data.Sensor_Str.Frame_Tail = FRAME_TAIL;     //Frame_tail //帧尾
	float angleA;
	float angleB;
	int32_t speed_diffA;
	int32_t speed_diffB;
	/* Always pack telemetry; only Ackermann odometry needs steering origins. */
	Send_Data.Sensor_Str.X_speed = 0;
	Send_Data.Sensor_Str.Y_speed = 0;
	Send_Data.Sensor_Str.Z_speed = 0;
	//According to different vehicle types, different kinematics algorithms were selected to carry out the forward kinematics solution, 
	//and the three-axis velocity was obtained from each wheel velocity
	//根据不同车型选择不同运动学算法进行运动学正解，从各车轮速度求出三轴速度
	switch(Car_Mode)
	{	
		case Mec_Car:case Mec_Car_V550:
			Send_Data.Sensor_Str.X_speed = ((MOTOR_A.Encoder+MOTOR_B.Encoder+MOTOR_C.Encoder+MOTOR_D.Encoder)/4)*1000;
	    Send_Data.Sensor_Str.Y_speed = ((MOTOR_A.Encoder-MOTOR_B.Encoder+MOTOR_C.Encoder-MOTOR_D.Encoder)/4)*1000; 
	    Send_Data.Sensor_Str.Z_speed = ((-MOTOR_A.Encoder-MOTOR_B.Encoder+MOTOR_C.Encoder+MOTOR_D.Encoder)/4/(Axle_spacing+Wheel_spacing))*1000;         
		  break; 
		
    case Omni_Car:      
			Send_Data.Sensor_Str.X_speed = ((MOTOR_C.Encoder-MOTOR_B.Encoder)/2/X_PARAMETER)*1000; 
	    Send_Data.Sensor_Str.Y_speed = ((MOTOR_A.Encoder*2-MOTOR_B.Encoder-MOTOR_C.Encoder)/3)*1000; 
	    Send_Data.Sensor_Str.Z_speed = ((MOTOR_A.Encoder+MOTOR_B.Encoder+MOTOR_C.Encoder)/3/Omni_turn_radiaus)*1000;      
		  break; 
    
		case Akm_Car:
            if(start_position_flagLB != 1 || start_position_flagRA != 1)
            {
                /* Keep zero velocity until both steering origins are known. */
                break;
            }
			speed_diffA = (int32_t)MOTOR_A.position-(int32_t)start_position_motorRA;
			speed_diffB = (int32_t)MOTOR_B.position-(int32_t)start_position_motorRA;
			angleA=(float)((speed_diffA)*2.0f*3.14f)/81.0f/32768.0f;
			angleB=(float)((speed_diffB)*2.0f*3.14f)/81.0f/32768.0f;
			float A=angleA;
			float B=angleB;
			if(fabsf(A)<0.01 || fabsf(B)<0.01)
			{
				int32_t speed_diff = (int32_t)MOTOR_C.speed - (int32_t)MOTOR_D.speed;
				Send_Data.Sensor_Str.X_speed=(float)((speed_diff)*3.14f*0.3f*1000.0f)/(2.0f*60.0f*81.0f);
				Send_Data.Sensor_Str.Y_speed = 0;
				Send_Data.Sensor_Str.Z_speed = 0;
			}
			else
			{
				float RA,RB,R;
				float VA,VB;
				float speedA,speedB;
				float Ang;
				RA=(Axle_spacing/A-0.5f*Wheel_spacing);
				RB=(Axle_spacing/B+0.5f*Wheel_spacing);
				R=((RA+RB)*0.5f);//计算平均半径
				Ang=(atanf(Axle_spacing/(R+0.5f*Wheel_spacing)));//计算转向倾度
				int32_t speed_diff=(int32_t)MOTOR_C.speed;
				speedA=((speed_diff)*3.14f*0.3f*1000.0f)/(60.0f*81.0f);
				speed_diff=(int32_t)(0-(int32_t)MOTOR_D.speed);
				speedB=(speed_diff*3.14f*0.3f*1000.0f)/(60.0f*81.0f);
				VA=(float)(speedA*R/((sqrtf(Axle_spacing*Axle_spacing+((R+0.5*Wheel_spacing)*(R+0.5*Wheel_spacing)))+ETS)));
				VB=(float)(speedB*R/((sqrtf(Axle_spacing*Axle_spacing+((R-0.5*Wheel_spacing)*(R-0.5*Wheel_spacing)))-ETS)));
				int32_t vlast = (int32_t)((VA+VB)/2.0f);
				int32_t vang = (int32_t)(Ang*1000);
				Send_Data.Sensor_Str.X_speed = (float)vlast; 
				Send_Data.Sensor_Str.Y_speed = 0;
				Send_Data.Sensor_Str.Z_speed = (float)vang;
			}
//			Send_Data.Sensor_Str.X_speed = 100; 
//			Send_Data.Sensor_Str.Y_speed = 0;
//			Send_Data.Sensor_Str.Z_speed = 50;
		  break; 
		
		case Diff_Car: 
			Send_Data.Sensor_Str.X_speed = ((MOTOR_A.Encoder+MOTOR_B.Encoder)/2)*1000; 
			Send_Data.Sensor_Str.Y_speed = 0;
			Send_Data.Sensor_Str.Z_speed = ((MOTOR_B.Encoder-MOTOR_A.Encoder)/Wheel_spacing)*1000;
			break; 
		
		case FourWheel_Car:case FourWheel_Car_V550:
      Send_Data.Sensor_Str.X_speed = ((MOTOR_A.Encoder+MOTOR_B.Encoder+MOTOR_C.Encoder+MOTOR_D.Encoder)/4)*1000; 
	    Send_Data.Sensor_Str.Y_speed = 0;
	    Send_Data.Sensor_Str.Z_speed = ((-MOTOR_B.Encoder-MOTOR_A.Encoder+MOTOR_C.Encoder+MOTOR_D.Encoder)/2/(Axle_spacing+Wheel_spacing))*1000;
		 break; 
		
		case Tank_Car:   
			Send_Data.Sensor_Str.X_speed = ((MOTOR_A.Encoder+MOTOR_B.Encoder)/2)*1000; 
			Send_Data.Sensor_Str.Y_speed = 0;
			Send_Data.Sensor_Str.Z_speed = ((MOTOR_B.Encoder-MOTOR_A.Encoder)/(Wheel_spacing)*1000);
			break; 
	}
	
	//The acceleration of the triaxial acceleration //加速度计三轴加速度
	Send_Data.Sensor_Str.Accelerometer.X_data= imu.accel.y; //The accelerometer Y-axis is converted to the ros coordinate X axis //加速度计Y轴转换到ROS坐标X轴
	Send_Data.Sensor_Str.Accelerometer.Y_data=-imu.accel.x; //The accelerometer X-axis is converted to the ros coordinate y axis //加速度计X轴转换到ROS坐标Y轴
	Send_Data.Sensor_Str.Accelerometer.Z_data= imu.accel.z; //The accelerometer Z-axis is converted to the ros coordinate Z axis //加速度计Z轴转换到ROS坐标Z轴
	
	//The Angle velocity of the triaxial velocity //角速度计三轴角速度
	Send_Data.Sensor_Str.Gyroscope.X_data= imu.gyro.y; //The Y-axis is converted to the ros coordinate X axis //角速度计Y轴转换到ROS坐标X轴
	Send_Data.Sensor_Str.Gyroscope.Y_data=-imu.gyro.x; //The X-axis is converted to the ros coordinate y axis //角速度计X轴转换到ROS坐标Y轴
	if(Flag_Stop==0) 
		//If the motor control bit makes energy state, the z-axis velocity is sent normall
	  //如果电机控制位使能状态，那么正常发送Z轴角速度
		Send_Data.Sensor_Str.Gyroscope.Z_data=imu.gyro.z;  
	else  
		//If the robot is static (motor control dislocation), the z-axis is 0
    //如果机器人是静止的（电机控制位失能），那么发送的Z轴角速度为0		
		Send_Data.Sensor_Str.Gyroscope.Z_data=0;        
	
	//Battery voltage (this is a thousand times larger floating point number, which will be reduced by a thousand times as well as receiving the data).
	//电池电压(这里将浮点数放大一千倍传输，相应的在接收端在接收到数据后也会缩小一千倍)
	Send_Data.Sensor_Str.Power_Voltage = Voltage*1000; 
	
	Send_Data.buffer[0]=Send_Data.Sensor_Str.Frame_Header; //Frame_heade //帧头
  Send_Data.buffer[1]=Flag_Stop; //Car software loss marker //小车软件失能标志位
	
	//The three-axis speed of / / car is split into two eight digit Numbers
	//小车三轴速度,各轴都拆分为两个8位数据再发送
	Send_Data.buffer[2]=Send_Data.Sensor_Str.X_speed >>8; 
	Send_Data.buffer[3]=Send_Data.Sensor_Str.X_speed ;    
	Send_Data.buffer[4]=Send_Data.Sensor_Str.Y_speed>>8;  
	Send_Data.buffer[5]=Send_Data.Sensor_Str.Y_speed;     
	Send_Data.buffer[6]=Send_Data.Sensor_Str.Z_speed >>8; 
	Send_Data.buffer[7]=Send_Data.Sensor_Str.Z_speed ;    
	
	//The acceleration of the triaxial axis of / / imu accelerometer is divided into two eight digit reams
	//IMU加速度计三轴加速度,各轴都拆分为两个8位数据再发送
	Send_Data.buffer[8]=Send_Data.Sensor_Str.Accelerometer.X_data>>8; 
	Send_Data.buffer[9]=Send_Data.Sensor_Str.Accelerometer.X_data;   
	Send_Data.buffer[10]=Send_Data.Sensor_Str.Accelerometer.Y_data>>8;
	Send_Data.buffer[11]=Send_Data.Sensor_Str.Accelerometer.Y_data;
	Send_Data.buffer[12]=Send_Data.Sensor_Str.Accelerometer.Z_data>>8;
	Send_Data.buffer[13]=Send_Data.Sensor_Str.Accelerometer.Z_data;
	
	//The axis of the triaxial velocity of the / /imu is divided into two eight digits
	//IMU角速度计三轴角速度,各轴都拆分为两个8位数据再发送
	Send_Data.buffer[14]=Send_Data.Sensor_Str.Gyroscope.X_data>>8;
	Send_Data.buffer[15]=Send_Data.Sensor_Str.Gyroscope.X_data;
	Send_Data.buffer[16]=Send_Data.Sensor_Str.Gyroscope.Y_data>>8;
	Send_Data.buffer[17]=Send_Data.Sensor_Str.Gyroscope.Y_data;
	Send_Data.buffer[18]=Send_Data.Sensor_Str.Gyroscope.Z_data>>8;
	Send_Data.buffer[19]=Send_Data.Sensor_Str.Gyroscope.Z_data;
	
	//Battery voltage, split into two 8 digit Numbers
	//电池电压,拆分为两个8位数据发送
	Send_Data.buffer[20]=Send_Data.Sensor_Str.Power_Voltage >>8; 
	Send_Data.buffer[21]=Send_Data.Sensor_Str.Power_Voltage; 

  //Data check digit calculation, Pattern 1 is a data check
  //数据校验位计算，模式1是发送数据校验
	Send_Data.buffer[22]=Check_Sum(22,1); 
	
	Send_Data.buffer[23]=Send_Data.Sensor_Str.Frame_Tail; //Frame_tail //帧尾

	///////////////////////自动回充相关变量赋值/////////////////////
	Send_AutoCharge_Data.AutoCharge_Str.Frame_Header = AutoCharge_HEADER;   //帧头赋值0x7C
	Send_AutoCharge_Data.AutoCharge_Str.Frame_Tail = AutoCharge_TAIL;		//帧尾赋值0x7F
	Send_AutoCharge_Data.AutoCharge_Str.Charging_Current = (short)Charging_Current;//充电电流赋值
	
	Send_AutoCharge_Data.AutoCharge_Str.RED = RED_STATE; //红外标志位赋值
	Send_AutoCharge_Data.AutoCharge_Str.Charging = Charging; //是否在充电标志位赋值

	Send_AutoCharge_Data.buffer[0] = Send_AutoCharge_Data.AutoCharge_Str.Frame_Header;		//帧头0x7C
	Send_AutoCharge_Data.buffer[1] = Send_AutoCharge_Data.AutoCharge_Str.Charging_Current>>8;//充电电流高8位
	Send_AutoCharge_Data.buffer[2] = Send_AutoCharge_Data.AutoCharge_Str.Charging_Current;	//充电电流低8位
	Send_AutoCharge_Data.buffer[3] = Send_AutoCharge_Data.AutoCharge_Str.RED;				//是否接收到红外标志位
	Send_AutoCharge_Data.buffer[4] = Send_AutoCharge_Data.AutoCharge_Str.Charging;			//是否在充电标志位
	Send_AutoCharge_Data.buffer[5] = Allow_Recharge;										//是否开启自动回充
	Send_AutoCharge_Data.buffer[6] = Check_Sum_AutoCharge(6,1);								//校验位
	Send_AutoCharge_Data.buffer[7] = Send_AutoCharge_Data.AutoCharge_Str.Frame_Tail;		//帧尾0x7F
	///////////////////////自动回充相关变量赋值/////////////////////
	
}
/**************************************************************************
Function: Serial port 1 sends data
Input   : none
Output  : none
函数功能：串口1发送数据
入口参数：无
返回  值：无
**************************************************************************/
void USART1_SEND(void)//修改
{
  unsigned char i = 0;	
	
	for(i=0; i<24; i++)
	{
		usart1_send(Send_Data.buffer[i]);
	}	 
}
//void USART1_SEND(void)//修改
//{	
//	uint8_t data[16];
//	int32_t speed_diff = (int32_t)MOTOR_C.speed - (int32_t)MOTOR_D.speed;
//	float P=(float)((speed_diff)*3.14f*0.305f*1000.0f)/(2.0f*60.0f*81.0f);
//	int32_t ps=(int32_t)(P);
//	int32_t moto[4]={MOTOR_C.speed,MOTOR_D.speed,speed_diff,ps};
//	int num=0;
//	for(int i=0;i<4;i++)
//	{
//		if (moto[i]>0)
//		{
//			data[num]=moto[i]>>24;
//			usart1_send(data[num]);
//			num++;
//			data[num]=moto[i]>>16;
//			usart1_send(data[num]);
//			num++;
//			data[num]=moto[i]>>8;
//			usart1_send(data[num]);
//			num++;
//			data[num]=moto[i];
//			usart1_send(data[num]);
//			num++;
//		}
//		else
//		{
//			data[num] = ((moto[i] >> 24) & 0xFF);  // 最高字节
//			usart1_send(data[num]);
//			num++;
//			data[num] = ((moto[i] >> 16) & 0xFF);  // 最高字节
//			usart1_send(data[num]);
//			num++;
//			data[num] = ((moto[i] >> 8) & 0xFF);  // 最高字节
//			usart1_send(data[num]);
//			num++;
//			data[num] = ((moto[i]) & 0xFF);  // 最高字节
//			usart1_send(data[num]);
//			num++;     
//		}
//			
//	}
//}
/**************************************************************************
Function: Serial port 3 sends data
Input   : none
Output  : none
函数功能：串口3发送数据
入口参数：无
返回  值：无
//**************************************************************************/
void USART3_SEND(void)
{
  unsigned char i = 0;	
	for(i=0; i<24; i++)
	{
		usart3_send(Send_Data.buffer[i]);
	}	 
}
//void USART3_SEND(void)//修改
//{	
//	uint8_t data[16];
//	uint32_t moto[4]={MOTOR_A.position,MOTOR_B.position,MOTOR_C.speed,MOTOR_D.speed};
//	int num=0;
//	for(int i=0;i<4;i++)
//	{
//		for (unsigned char j=24;j>0; j=j-8)
//		{
//			data[num]=moto[i]>>j;
//			usart1_send(data[num]);
//			num++;
//		}
//	}
//}
void USART3_Return(void)
{
	for(int i=0; i<message_count; i++)
	{
		usart3_send(uart3_receive_message[i]);
	}
	usart3_send('\r');
	usart3_send('\n');
}
void USART2_Return(void)
{
	printf("{#");
	for(int i=0; i<app_count; i++)
	{
		printf("%c",uart2_receive_message[i]);
	}
	printf("}$");
	printf("\r\n");
}
/**************************************************************************
Function: Serial port 5 sends data
Input   : none
Output  : none
函数功能：串口5发送数据
入口参数：无
返回  值：无
**************************************************************************/
void USART5_SEND(void)
{
  unsigned char i = 0;	
	for(i=0; i<24; i++)
	{
		usart5_send(Send_Data.buffer[i]);
	}	 
}
//void USART5_SEND(void)//修改
//{
//  unsigned char i = 0;	
//	uint8_t data[24];
//	int num=0;
//	for (i=0;i<6; i++)
//	{
//		for (unsigned char j=24;j>0; j=j-8)
//		{
//			data[num]=p_motor.Encoder[i]>>j;
//			usart1_send(data[num]);
//			num++;
//		}
//	} 
//	if(Get_Charging_HardWare==1)
//	{
//		//存在回充装备时，向上层发送自动回充相关变量
//		for(i=0; i<8; i++)
//		{
//			usart1_send(0x00);
//		}	
//	}	
//}
/**************************************************************************
Function: Serial port 1 initialization
Input   : none
Output  : none
函数功能：串口1初始化
入口参数：无
返 回 值：无
**************************************************************************/
void uart1_init(u32 bound)
{  	 
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);	 //Enable the gpio clock //使能GPIO时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE); //Enable the Usart clock //使能USART时钟

	GPIO_PinAFConfig(GPIOA,GPIO_PinSource9,GPIO_AF_USART1);	
	GPIO_PinAFConfig(GPIOA,GPIO_PinSource10 ,GPIO_AF_USART1);	 
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9|GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF;            //输出模式
	GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;          //推挽输出
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;       //高速50MHZ
	GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;            //上拉
	GPIO_Init(GPIOA, &GPIO_InitStructure);  		          //初始化
	
  //UsartNVIC configuration //UsartNVIC配置
	NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
	//Preempt priority //抢占优先级
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 6;
	//Subpriority //子优先级
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;		
	//Enable the IRQ channel //IRQ通道使能
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;	
  //Initialize the VIC register with the specified parameters 
	//根据指定的参数初始化VIC寄存器	
	NVIC_Init(&NVIC_InitStructure);	
	
  //USART Initialization Settings 初始化设置
	USART_InitStructure.USART_BaudRate = bound; //Port rate //串口波特率
	USART_InitStructure.USART_WordLength = USART_WordLength_8b; //The word length is 8 bit data format //字长为8位数据格式
	USART_InitStructure.USART_StopBits = USART_StopBits_1; //A stop bit //一个停止位
	USART_InitStructure.USART_Parity = USART_Parity_No; //Prosaic parity bits //无奇偶校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //No hardware data flow control //无硬件数据流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//Sending and receiving mode //收发模式
	USART_Init(USART1, &USART_InitStructure); //Initialize serial port 1 //初始化串口1
	
	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE); //Open the serial port to accept interrupts //开启串口接受中断
	USART_Cmd(USART1, ENABLE);                     //Enable serial port 1 //使能串口1
}
/**************************************************************************
Function: Serial port 2 initialization
Input   : none
Output  : none
函数功能：串口2初始化
入口参数：无
返回  值：无
**************************************************************************/
void uart2_init(u32 bound)
{  	 
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);	 //Enable the gpio clock  //使能GPIO时钟
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE); //Enable the Usart clock //使能USART时钟
	
	GPIO_PinAFConfig(GPIOD,GPIO_PinSource5,GPIO_AF_USART2);	
	GPIO_PinAFConfig(GPIOD,GPIO_PinSource6 ,GPIO_AF_USART2);	 
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5|GPIO_Pin_6;
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF;            //输出模式
	GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;          //推挽输出
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;       //高速50MHZ
	GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;            //上拉
	GPIO_Init(GPIOD, &GPIO_InitStructure);  		          //初始化
	
	//UsartNVIC configuration //UsartNVIC配置
	NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
	//Preempt priority //抢占优先级
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 6;
	//Subpriority //子优先级
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;	
  //Enable the IRQ channel //IRQ通道使能	
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
  //Initialize the VIC register with the specified parameters 
	//根据指定的参数初始化VIC寄存器		
	NVIC_Init(&NVIC_InitStructure);	
	
	//USART Initialization Settings 初始化设置
	USART_InitStructure.USART_BaudRate = bound; //Port rate //串口波特率
	USART_InitStructure.USART_WordLength = USART_WordLength_8b; //The word length is 8 bit data format //字长为8位数据格式
	USART_InitStructure.USART_StopBits = USART_StopBits_1; //A stop bit //一个停止
	USART_InitStructure.USART_Parity = USART_Parity_No; //Prosaic parity bits //无奇偶校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //No hardware data flow control //无硬件数据流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//Sending and receiving mode //收发模式
	USART_Init(USART2, &USART_InitStructure);      //Initialize serial port 2 //初始化串口2
	
	USART_ITConfig(USART2, USART_IT_RXNE, ENABLE); //Open the serial port to accept interrupts //开启串口接受中断
	USART_Cmd(USART2, ENABLE);                     //Enable serial port 2 //使能串口2 
}
/**************************************************************************
Function: Serial port 3 initialization
Input   : none
Output  : none
函数功能：串口3初始化
入口参数：无
返回  值：无
**************************************************************************/
void uart3_init(u32 bound)
{  	 
  GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);	 //Enable the gpio clock  //使能GPIO时钟
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE); //Enable the Usart clock //使能USART时钟
	
	GPIO_PinAFConfig(GPIOD,GPIO_PinSource8,GPIO_AF_USART3);	
	GPIO_PinAFConfig(GPIOD,GPIO_PinSource9,GPIO_AF_USART3);	 
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8|GPIO_Pin_9;
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF;            //输出模式
	GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;          //推挽输出
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;       //高速50MHZ
	GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;            //上拉
	GPIO_Init(GPIOD, &GPIO_InitStructure);  		          //初始化
	
  //UsartNVIC configuration //UsartNVIC配置
  NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
	//Preempt priority //抢占优先级
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 6;
	//Preempt priority //抢占优先级
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;		
	//Enable the IRQ channel //IRQ通道使能	
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;	
  //Initialize the VIC register with the specified parameters 
	//根据指定的参数初始化VIC寄存器		
	NVIC_Init(&NVIC_InitStructure);
	
  //USART Initialization Settings 初始化设置
	USART_InitStructure.USART_BaudRate = bound; //Port rate //串口波特率
	USART_InitStructure.USART_WordLength = USART_WordLength_8b; //The word length is 8 bit data format //字长为8位数据格式
	USART_InitStructure.USART_StopBits = USART_StopBits_1; //A stop bit //一个停止
	USART_InitStructure.USART_Parity = USART_Parity_No; //Prosaic parity bits //无奇偶校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //No hardware data flow control //无硬件数据流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//Sending and receiving mode //收发模式
  USART_Init(USART3, &USART_InitStructure);      //Initialize serial port 3 //初始化串口3
	
  USART_ITConfig(USART3, USART_IT_RXNE, ENABLE); //Open the serial port to accept interrupts //开启串口接受中断
  USART_Cmd(USART3, ENABLE);                     //Enable serial port 3 //使能串口3 
}
/**************************************************************************
Function: Serial port 5 initialization
Input   : none
Output  : none
函数功能：串口5初始化
入口参数：无
返回  值：无
**************************************************************************/
void uart5_init(u32 bound)
{  	 
  GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	
	//PC12 TX
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);	 //Enable the gpio clock  //使能GPIO时钟
		//PD2 RX
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);	 //Enable the gpio clock  //使能GPIO时钟
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART5, ENABLE); //Enable the Usart clock //使能USART时钟

	GPIO_PinAFConfig(GPIOC,GPIO_PinSource12,GPIO_AF_UART5);	
	GPIO_PinAFConfig(GPIOD,GPIO_PinSource2 ,GPIO_AF_UART5);	 
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12;
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF;            //输出模式
	GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;          //推挽输出
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;       //高速50MHZ
	GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;            //上拉
	GPIO_Init(GPIOC, &GPIO_InitStructure);  		          //初始化

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF;            //输出模式
	GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;          //推挽输出
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;       //高速50MHZ
	GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;            //上拉
	GPIO_Init(GPIOD, &GPIO_InitStructure);  		          //初始化
	
  //UsartNVIC configuration //UsartNVIC配置
  NVIC_InitStructure.NVIC_IRQChannel = UART5_IRQn;
	//Preempt priority //抢占优先级
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 6;
	//Preempt priority //抢占优先级
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;		
	//Enable the IRQ channel //IRQ通道使能	
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;	
  //Initialize the VIC register with the specified parameters 
	//根据指定的参数初始化VIC寄存器		
	NVIC_Init(&NVIC_InitStructure);
	
  //USART Initialization Settings 初始化设置
	USART_InitStructure.USART_BaudRate = bound; //Port rate //串口波特率
	USART_InitStructure.USART_WordLength = USART_WordLength_8b; //The word length is 8 bit data format //字长为8位数据格式
	USART_InitStructure.USART_StopBits = USART_StopBits_1; //A stop bit //一个停止
	USART_InitStructure.USART_Parity = USART_Parity_No; //Prosaic parity bits //无奇偶校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //No hardware data flow control //无硬件数据流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//Sending and receiving mode //收发模式
  USART_Init(UART5, &USART_InitStructure);      //Initialize serial port 5 //初始化串口5
  USART_ITConfig(UART5, USART_IT_RXNE, ENABLE); //Open the serial port to accept interrupts //开启串口接受中断
  USART_Cmd(UART5, ENABLE);                     //Enable serial port 5 //使能串口5
}
/**************************************************************************
Function: Serial port 1 receives interrupted
Input   : none
Output  : none
函数功能：串口1接收中断
入口参数：无
返 回 值：无
**************************************************************************/
/* Input bytes are sampled by IRQs; only Balance_task calls the parsers below. */
typedef enum {
    INPUT_NONE, INPUT_UART1, INPUT_APP, INPUT_UART3, INPUT_UART5,
    INPUT_REMOTE, INPUT_PS2, INPUT_RECHARGE
} ControlSource;

typedef struct {
    TickType_t tick;
    u8 data;
} InputByte;

typedef struct {
    u8 frame[RECEIVE_DATA_SIZE];
    u8 count;
    TickType_t last_tick;
} InputParser;

static QueueHandle_t input_uart[4];
static QueueHandle_t input_ps2;
static InputParser input_parser[4];
static ControlSource input_source = INPUT_NONE;
static TickType_t input_last_command;
static u8 input_command_valid;
static volatile u8 input_rx_error[4];
volatile u32 Control_UartDropCount[4];
volatile u32 Control_UartErrorCount[4];
static ControlPS2Sample ps2_sample;
static u8 ps2_armed, ps2_neutral_seen, ps2_previous_forward, ps2_previous_start;
/* Producer-side Start edges survive the latest-value snapshot overwrite. */
static u8 ps2_published_start;
static volatile u32 ps2_start_sequence;
static u32 ps2_seen_start_sequence;
static volatile TickType_t ps2_start_event_tick;
static u8 ps2_takeover_pending;
static u8 remote_previous_forward, remote_neutral_seen;
static u8 app_previous_byte, app_parameter_count, app_parameter_active;
static u8 app_parameter[50];

static void Input_ClearMotion(void)
{
    Move_X = 0; Move_Y = 0; Move_Z = 0;
    memset(&smooth_control, 0, sizeof(smooth_control));
    Zero_radius_Turn = 0;
    Flag_Direction = 0; Flag_Left = 0; Flag_Right = 0;
}

static void Input_Select(ControlSource source)
{
    if(input_source != source) Input_ClearMotion();
    input_source = source;
    PS2_ON_Flag = (source == INPUT_PS2);
    Remote_ON_Flag = (source == INPUT_REMOTE);
    APP_ON_Flag = (source == INPUT_APP);
    Usart1_ON_Flag = (source == INPUT_UART1);
    Usart5_ON_Flag = (source == INPUT_UART5);
    if(source != INPUT_RECHARGE) {
        Allow_Recharge = 0;
        nav_walk = 0;
    }
}

static void Input_Stop(void)
{
    Input_Select(INPUT_NONE);
    Input_ClearMotion();
    Recharge_UP_Move_X = 0; Recharge_UP_Move_Y = 0; Recharge_UP_Move_Z = 0;
    Recharge_Red_Move_X = 0; Recharge_Red_Move_Y = 0; Recharge_Red_Move_Z = 0;
}

BaseType_t Control_InputInit(void)
{
    u8 i;
    for(i = 0; i < 4; ++i) {
        input_uart[i] = xQueueCreate(i == 1 ? 128 : 256, sizeof(InputByte));
        if(input_uart[i] == NULL) break;
    }
    if(i == 4) input_ps2 = xQueueCreate(1, sizeof(ControlPS2Sample));
    if(i != 4 || input_ps2 == NULL) {
        while(i > 0) { --i; vQueueDelete(input_uart[i]); input_uart[i] = NULL; }
        return pdFAIL;
    }
    return pdPASS;
}

void Control_PS2Publish(const ControlPS2Sample *sample)
{
    u8 start;
    if(input_ps2 == NULL || sample == NULL) return;
    start = sample->connected && sample->key == PSB_START;
    /* Publish event and snapshot atomically relative to Balance_task. */
    taskENTER_CRITICAL();
    if(start && !ps2_published_start) {
        ++ps2_start_sequence;
        ps2_start_event_tick = sample->report_tick;
    }
    ps2_published_start = start;
    xQueueOverwrite(input_ps2, sample);
    taskEXIT_CRITICAL();
}
static void Input_UART_IRQHandler(USART_TypeDef *uart, u8 port)
{
    u32 status = uart->SR;
    InputByte sample;
    BaseType_t wake = pdFALSE;
    if(status & (USART_SR_RXNE | USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) {
        /* Reading SR then DR clears RXNE, ORE, framing, noise and parity errors. */
        sample.data = (u8)uart->DR;
        if(status & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) {
            ++Control_UartErrorCount[port];
            input_rx_error[port] = 1;
            return;
        }
        if(xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) return;
        sample.tick = xTaskGetTickCountFromISR();
        if(input_uart[port] != NULL &&
           xQueueSendFromISR(input_uart[port], &sample, &wake) != pdPASS) {
            ++Control_UartDropCount[port];
            input_rx_error[port] = 1;
        }
        portYIELD_FROM_ISR(wake);
    }
}

void USART1_IRQHandler(void) { Input_UART_IRQHandler(USART1, 0); }
void USART2_IRQHandler(void) { Input_UART_IRQHandler(USART2, 1); }
void USART3_IRQHandler(void) { Input_UART_IRQHandler(USART3, 2); }
void UART5_IRQHandler(void)  { Input_UART_IRQHandler(UART5, 3); }

static void Input_CommitFrame(u8 port, const u8 *frame, TickType_t tick)
{
    float x, y, z;
    if(input_command_valid && (int32_t)(tick - input_last_command) < 0) return;
    ControlSource source = port == 0 ? INPUT_UART1 : (port == 3 ? INPUT_UART5 : INPUT_UART3);
    x = XYZ_Target_Speed_transition(frame[3], frame[4]);
    y = XYZ_Target_Speed_transition(frame[5], frame[6]);
    z = XYZ_Target_Speed_transition(frame[7], frame[8]);
    if(Car_Mode == Akm_Car) z = Vz_to_Akm_Angle(x, z);
    if(port == 2 && frame[1] == 3) {
        Red_Docker_X = x; Red_Docker_Y = y;
        Red_Docker_Z = XYZ_Target_Speed_transition(frame[7], frame[8]);
        return;
    }
    if(port == 2 && (frame[1] == 1 || frame[1] == 2)) {
        Input_Select(INPUT_RECHARGE);
        Allow_Recharge = 1;
        if(frame[1] == 1 && RED_STATE == 0) nav_walk = 1;
        Recharge_UP_Move_X = x; Recharge_UP_Move_Y = y; Recharge_UP_Move_Z = z;
    } else {
        if(port == 2 && frame[1] != 0) return;
        Input_Select(source);
        Move_X = x; Move_Y = y; Move_Z = z;
    }
    input_last_command = tick; input_command_valid = 1;
    command_lost_count = 0;
}

static void Input_BinaryByte(u8 port, const InputByte *sample)
{
    InputParser *parser = &input_parser[port];
    u8 i, checksum = 0;
    if((TickType_t)(sample->tick - parser->last_tick) > M2T(CONTROL_SERIAL_TIMEOUT_MS)) parser->count = 0;
    parser->last_tick = sample->tick;
    if(parser->count == 0 && sample->data != FRAME_HEADER) return;
    if(parser->count >= RECEIVE_DATA_SIZE) parser->count = 0;
    parser->frame[parser->count++] = sample->data;
    if(parser->count < RECEIVE_DATA_SIZE) return;
    for(i = 0; i < 9; ++i) checksum ^= parser->frame[i];
    if(parser->frame[10] == FRAME_TAIL && parser->frame[9] == checksum) {
        Input_CommitFrame(port, parser->frame, sample->tick);
        parser->count = 0;
    } else {
        /* Keep a possible header within a damaged frame for resynchronisation. */
        for(i = 1; i < RECEIVE_DATA_SIZE && parser->frame[i] != FRAME_HEADER; ++i) { }
        parser->count = RECEIVE_DATA_SIZE - i;
        if(parser->count) memmove(parser->frame, parser->frame + i, parser->count);
    }
}

static void Input_AppParameter(void)
{
    u8 i;
    float value = 0;
    if(app_parameter_count < 4) return;
    if(app_parameter[3] == 'P') { PID_Send = 1; return; }
    if(app_parameter[1] == '#') return;
    for(i = 3; i < app_parameter_count; ++i) {
        if(app_parameter[i] < '0' || app_parameter[i] > '9') return;
        value = value * 10 + (app_parameter[i] - '0');
        if(value > 100000.0f) return;
    }
    switch(app_parameter[1]) {
        case '0': RC_Velocity = value; break;
        case '1': Velocity_KP = value; break;
        case '2': Velocity_KI = value; break;
        default: break;
    }
}

static void Input_AppByte(const InputByte *sample)
{
    u8 data = sample->data;
    if(AT_Command_Capture(data)) return;
    _System_Reset_(data);
    if(input_command_valid && (int32_t)(sample->tick - input_last_command) < 0) return;
    if(Check) {
        if(data == 0x41) uart2_send_flag = 1;
        else if(data == 0x43) uart2_send_flag = 2;
        else if(data == 0x45) uart2_send_flag = 3;
        else if(data == 0x47) uart2_send_flag = 4;
        else if(data == 0x5A) uart2_send_flag = 5;
        return;
    }
    if(data == '{') {
        app_parameter_active = 1; app_parameter_count = 0;
    }
    if(app_parameter_active) {
        if(data == '}') {
            if(app_parameter_active == 1) Input_AppParameter();
            app_parameter_active = 0; app_parameter_count = 0;
        } else if(app_parameter_active == 1) {
            if(app_parameter_count < sizeof(app_parameter)) app_parameter[app_parameter_count++] = data;
            else { app_parameter_active = 2; app_parameter_count = 0; }
        }
        return;
    }
    if(data == 0x41 && app_previous_byte == 0x41) Input_Select(INPUT_APP);
    app_previous_byte = data;
    if(data == 0x4B) Turn_Flag = 1;
    else if(data == 0x49 || data == 0x4A) Turn_Flag = 0;
    if(input_source == INPUT_APP) {
        if(!Turn_Flag) {
            if(data >= 0x41 && data <= 0x48) Flag_Direction = data - 0x40;
            else if(data <= 8) Flag_Direction = data;
            else Flag_Direction = 0;
        } else {
            Flag_Left = (data == 0x47); Flag_Right = (data == 0x43);
            Flag_Direction = (data == 0x41 || data == 0x45) ? data - 0x40 : 0;
        }
        input_last_command = sample->tick; input_command_valid = 1;
    }
    if(data == 0x58) RC_Velocity += 100;
    if(data == 0x59) RC_Velocity = RC_Velocity > 100 ? RC_Velocity - 100 : 0;
    if(data == 'b') {
        if(Allow_Recharge) Input_Stop();
        else { Input_Select(INPUT_RECHARGE); Allow_Recharge = 1; input_last_command = sample->tick; input_command_valid = 1; }
    }
}

static void Input_ProcessPS2(TickType_t now)
{
    ControlPS2Sample sample;
    TickType_t start_tick;
    u32 sequence;
    u8 forward, start, start_event;
    taskENTER_CRITICAL();
    if(xQueueReceive(input_ps2, &sample, 0) == pdPASS) ps2_sample = sample;
    sequence = ps2_start_sequence;
    start_tick = ps2_start_event_tick;
    taskEXIT_CRITICAL();
    start_event = sequence != ps2_seen_start_sequence;
    ps2_seen_start_sequence = sequence;
    if(!ps2_sample.connected || (TickType_t)(now - ps2_sample.tick) > M2T(CONTROL_REMOTE_TIMEOUT_MS)) {
        if(input_source == INPUT_PS2) Input_Stop();
        ps2_armed = 0; ps2_neutral_seen = 0; ps2_takeover_pending = 0;
        ps2_previous_forward = 0; ps2_previous_start = 0;
        PS2_KEY = 0; PS2_LX = 128; PS2_LY = 128; PS2_RX = 128; PS2_RY = 128;
        return;
    }
    if((TickType_t)(now - ps2_sample.report_tick) > M2T(CONTROL_REMOTE_TIMEOUT_MS)) {
        /* A healthy USB NAK is not a disconnect. Keep Start authorization,
         * but never drive indefinitely from an old wireless report. Do not
         * manufacture a neutral/forward edge from these synthetic zeros. */
        PS2_KEY = 0; PS2_LX = 128; PS2_LY = 128; PS2_RX = 128; PS2_RY = 128;
        if(input_source == INPUT_PS2) {
            Move_X = 0; Move_Y = 0; Move_Z = 0;
            memset(&smooth_control, 0, sizeof(smooth_control));
        }
        return;
    }
    PS2_KEY = ps2_sample.key;
    PS2_LX = ps2_sample.lx; PS2_LY = ps2_sample.ly;
    PS2_RX = ps2_sample.rx; PS2_RY = ps2_sample.ry;
    forward = (ps2_sample.ly < 118);
    start = (ps2_sample.key == PSB_START);
    if(start_event && (TickType_t)(now - start_tick) <= M2T(CONTROL_REMOTE_TIMEOUT_MS)) {
        ps2_armed = 1;
        ps2_takeover_pending = 1;
        if(!forward) ps2_neutral_seen = 1;
    }
    if(!forward) ps2_neutral_seen = 1;
    if(!Check && SysVal.Time_count >= CONTROL_DELAY && ps2_armed && forward &&
       (ps2_takeover_pending || (ps2_neutral_seen && !ps2_previous_forward))) {
        Input_Select(INPUT_PS2);
        input_last_command = now; input_command_valid = 1;
        ps2_neutral_seen = 0;
        ps2_takeover_pending = 0;
    }
    ps2_previous_start = start;
    ps2_previous_forward = forward;
}
static void Input_ProcessRemote(TickType_t now)
{
    int channel[4];
    TickType_t tick[4];
    u8 i, valid = 1, forward;
    taskENTER_CRITICAL();
    channel[0] = Remoter_Ch1; channel[1] = Remoter_Ch2;
    channel[2] = Remoter_Ch3; channel[3] = Remoter_Ch4;
    for(i = 0; i < 4; ++i) tick[i] = Remote_LastCapture[i];
    taskEXIT_CRITICAL();
    now = xTaskGetTickCount();
    for(i = 0; i < 4; ++i) {
        if(channel[i] < 1000 || channel[i] > 2000 ||
           (TickType_t)(now - tick[i]) > M2T(CONTROL_REMOTE_TIMEOUT_MS)) valid = 0;
    }
    if(!valid) {
        if(input_source == INPUT_REMOTE) Input_Stop();
        remote_previous_forward = 0; remote_neutral_seen = 0;
        return;
    }
    forward = (channel[1] > 1600);
    if(!forward) remote_neutral_seen = 1;
    if(!Check && SysVal.Time_count >= CONTROL_DELAY && remote_neutral_seen && forward && !remote_previous_forward) {
        Input_Select(INPUT_REMOTE); input_last_command = now; input_command_valid = 1;
    }
    remote_previous_forward = forward;
}

void Control_InputProcess(void)
{
    TickType_t now = xTaskGetTickCount();
    InputByte sample;
    u8 port, error;
    unsigned int remaining;
    for(port = 0; port < 4; ++port) {
        taskENTER_CRITICAL();
        error = input_rx_error[port]; input_rx_error[port] = 0;
        if(error) xQueueReset(input_uart[port]);
        taskEXIT_CRITICAL();
        if(error) {
            input_parser[port].count = 0;
            if(port == 1) { app_parameter_count = 0; app_parameter_active = 0; app_previous_byte = 0; }
        }
        remaining = port == 1 ? 128 : 256;
        while(remaining-- && xQueueReceive(input_uart[port], &sample, 0) == pdPASS) {
            if((TickType_t)(xTaskGetTickCount() - sample.tick) > M2T(CONTROL_SERIAL_TIMEOUT_MS)) {
                input_parser[port].count = 0; continue;
            }
            /* AT status and bootloader reset remain available during startup. */
            if(port == 1 && SysVal.Time_count < CONTROL_DELAY) {
                if(!AT_Command_Capture(sample.data)) _System_Reset_(sample.data);
                continue;
            }
            if(SysVal.Time_count < CONTROL_DELAY) continue;
            if(port == 1) Input_AppByte(&sample);
            else if(Check && port == 2) {
                if(uart3_send_flag) continue;
                if(sample.data == '#') {
                    uart3_receive_message[message_count] = 0; uart3_send_flag = 1;
                } else if(message_count < sizeof(uart3_receive_message) - 1) {
                    uart3_receive_message[message_count++] = sample.data;
                } else { message_count = 0; uart3_receive_message[0] = 0; }
            } else if(!Check) Input_BinaryByte(port, &sample);
        }
    }
    now = xTaskGetTickCount();
    Input_ProcessPS2(now);
    Input_ProcessRemote(now);
    if((input_source == INPUT_UART1 || input_source == INPUT_UART3 || input_source == INPUT_UART5 ||
        input_source == INPUT_RECHARGE || input_source == INPUT_APP) &&
       (TickType_t)(now - input_last_command) > M2T(CONTROL_SERIAL_TIMEOUT_MS)) Input_Stop();
}

float Vz_to_Akm_Angle(float Vx, float Vz)
{
	float R, AngleR, Min_Turn_Radius;
	//float AngleL;
	
	//Ackermann car needs to set minimum turning radius
	//If the target speed requires a turn radius less than the minimum turn radius,
	//This will greatly improve the friction force of the car, which will seriously affect the control effect
	//阿克曼小车需要设置最小转弯半径
	//如果目标速度要求的转弯半径小于最小转弯半径，
	//会导致小车运动摩擦力大大提高，严重影响控制效果
	Min_Turn_Radius=MINI_AKM_MIN_TURN_RADIUS;
	
	if(Vz!=0 && Vx!=0)
	{
		//If the target speed requires a turn radius less than the minimum turn radius
		//如果目标速度要求的转弯半径小于最小转弯半径
		if(float_abs(Vx/Vz)<=Min_Turn_Radius)
		{
			//Reduce the target angular velocity and increase the turning radius to the minimum turning radius in conjunction with the forward speed
			//降低目标角速度，配合前进速度，提高转弯半径到最小转弯半径
			if(Vz>0)
				Vz= float_abs(Vx)/(Min_Turn_Radius);
			else	
				Vz=-float_abs(Vx)/(Min_Turn_Radius);	
		}		
		R=Vx/Vz;
		//AngleL=atan(Axle_spacing/(R-0.5*Wheel_spacing));
		AngleR=atan(Axle_spacing/(R+0.5f*Wheel_spacing));
	}
	else
	{
		AngleR=0;
	}
	
	return AngleR;
}
/**************************************************************************
Function: After the top 8 and low 8 figures are integrated into a short type data, the unit reduction is converted
Input   : 8 bits high, 8 bits low
Output  : The target velocity of the robot on the X/Y/Z axis
函数功能：将上位机发过来的高8位和低8位数据整合成一个short型数据后，再做单位还原换算
入口参数：高8位，低8位
返回  值：机器人X/Y/Z轴的目标速度
**************************************************************************/
float XYZ_Target_Speed_transition(u8 High,u8 Low)
{
	//Data conversion intermediate variable
	//数据转换的中间变量
	short transition; 
	
	//将高8位和低8位整合成一个16位的short型数据
	//The high 8 and low 8 bits are integrated into a 16-bit short data
	transition=((High<<8)+Low); 
	return 
		transition/1000+(transition%1000)*0.001; //Unit conversion, mm/s->m/s //单位转换, mm/s->m/s						
}
/**************************************************************************
Function: Serial port 1 sends data
Input   : The data to send
Output  : none
函数功能：串口1发送数据
入口参数：要发送的数据
返回  值：无
**************************************************************************/
/* Task-context UART output: bounded polling, yielding on a slow/faulted port. */
static void Input_UARTSend(USART_TypeDef *uart, u8 data)
{
    unsigned int attempt, poll;
    if(__get_IPSR() != 0) return;
    for(attempt = 0; attempt < 10; ++attempt) {
        for(poll = 0; poll < 10000; ++poll) {
            if(uart->SR & USART_SR_TXE) { uart->DR = data; return; }
        }
        if(xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) vTaskDelay(1);
    }
}

void usart1_send(u8 data)
{
    Input_UARTSend(USART1, data);
}
/**************************************************************************
Function: Serial port 2 sends data
Input   : The data to send
Output  : none
函数功能：串口2发送数据
入口参数：要发送的数据
返回  值：无
**************************************************************************/
void usart2_send(u8 data)
{
    Input_UARTSend(USART2, data);
}
/**************************************************************************
Function: Serial port 3 sends data
Input   : The data to send
Output  : none
函数功能：串口3发送数据
入口参数：要发送的数据
返回  值：无
**************************************************************************/
void usart3_send(u8 data)
{
    Input_UARTSend(USART3, data);
}

/**************************************************************************
Function: Serial port 5 sends data
Input   : The data to send
Output  : none
函数功能：串口5发送数据
入口参数：要发送的数据
返回  值：无
**************************************************************************/
void usart5_send(u8 data)
{
    Input_UARTSend(UART5, data);
}
/**************************************************************************
Function: Calculates the check bits of data to be sent/received
Input   : Count_Number: The first few digits of a check; Mode: 0-Verify the received data, 1-Validate the sent data
Output  : Check result
函数功能：计算要发送/接收的数据校验结果
入口参数：Count_Number：校验的前几位数；Mode：0-对接收数据进行校验，1-对发送数据进行校验
返回  值：校验结果
**************************************************************************/
u8 Check_Sum(unsigned char Count_Number,unsigned char Mode)
{
	unsigned char check_sum=0,k;
	
	//Validate the data to be sent
	//对要发送的数据进行校验
	if(Mode==1)
	for(k=0;k<Count_Number;k++)
	{
	check_sum=check_sum^Send_Data.buffer[k];
	}
	
	//Verify the data received
	//对接收到的数据进行校验
	if(Mode==0)
	for(k=0;k<Count_Number;k++)
	{
	check_sum=check_sum^Receive_Data.buffer[k];
	}
	return check_sum;
}

//自动回充发送字节专用校验函数
u8 Check_Sum_AutoCharge(unsigned char Count_Number,unsigned char Mode)
{
	unsigned char check_sum=0,k;
	
	//Validate the data to be sent
	//对要发送的数据进行校验
	if(Mode==1)
	for(k=0;k<Count_Number;k++)
	{
	check_sum=check_sum^Send_AutoCharge_Data.buffer[k];
	}
	
	return check_sum;	
}


//蓝牙AT指令抓包，防止指令干扰到机器人正常的蓝牙通信
/* Bluetooth status is line based; bounded capture cannot index invalid pointers. */
u8 AT_Command_Capture(u8 uart_recv)
{
    static u8 capturing, count;
    static TickType_t previous;
    TickType_t now = xTaskGetTickCount();
    if((TickType_t)(now - previous) > M2T(100)) { capturing = 0; count = 0; }
    previous = now;
    if(uart_recv == '+') { capturing = 1; count = 0; return 1; }
    if(!capturing) return 0;
    if(uart_recv == '\n' || ++count >= 64) { capturing = 0; count = 0; }
    return 1;
}

void _System_Reset_(u8 uart_recv)
{
	static u8 res_buf[5];
	static u8 res_count=0;
	
	res_buf[res_count]=uart_recv;
	
	if( uart_recv=='r'||res_count>0 )
		res_count++;
	else
		res_count = 0;
	
	if(res_count==5)
	{
		res_count = 0;
		//接受到上位机请求的复位字符“reset”，执行软件复位
		if( res_buf[0]=='r'&&res_buf[1]=='e'&&res_buf[2]=='s'&&res_buf[3]=='e'&&res_buf[4]=='t' )
		{
			NVIC_SystemReset();//进行软件复位，复位后执行 BootLoader 程序
		}
	}
}
