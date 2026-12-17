#include "pid.h"
//下面的pid为了好调,都放到100倍了
//The PID below has been increased to 100 times for easy tuning
//直立环PD控制参数
//Vertical loop PD control parameters
float Balance_Kp =950;
float Balance_Kd =6;
//速度环PI控制参数
//Vertical loop PD control parameters
float Velocity_Kp=400;
float Velocity_Ki=3.8;  //kp/200

//转向环PD控制参数
//PI control parameters for speed loop
float Turn_Kp=100; //这个根据自己的需求调，只是平衡可以不调 This can be adjusted according to one's own needs, but the balance can be left unadjusted, depending on the rotation speed
float Turn_Kd=8; 

float Mid_Angle = 0;

//前进速度 Forward speed
float Car_Target_Velocity=150; //0-50
//旋转速度 Rotation speed
float Car_Turn_Amplitude_speed=30; //0-70
float Move_X,Move_Z; //Move_X:前进速度  Move_Z：转向速度  //Move_X: Forward speed Move_Z: Steering speed


///**************************************************************************
//Function: Absolute value function 
//Input   : a：Number to be converted
//Output  : unsigned int
//函数功能：绝对值函数
//入口参数：a：需要计算绝对值的数
//返回  值：无符号整型
//**************************************************************************/	
int myabs(int a)
{ 		   
	int temp;
	if(a<0)  temp=-a;  
	else temp=a; 
	return temp;
}


///**************************************************************************
//Function: Vertical PD control
//Input   : Angle:angle；Gyro：angular velocity
//Output  : balance：Vertical control PWM
//函数功能：直立PD控制		
//入口参数：Angle:角度；Gyro：角速度
//返回  值：balance：直立控制PWM
//**************************************************************************/	
int Balance_PD(float Angle,float Gyro)
{  
   float Angle_bias,Gyro_bias;
	 int balance;
	 Angle_bias=Mid_Angle-Angle;                       				//求出平衡的角度中值 和机械相关 Find the median angle and mechanical correlation for equilibrium
	 Gyro_bias=0-Gyro; 
	 balance=-Balance_Kp*Angle_bias-Gyro_bias*Balance_Kd; //计算平衡控制的电机PWM  PD控制   kp是P系数 kd是D系数  Calculate the motor PWM PD control for balance control kp is the P coefficient kd is the D coefficient
	
	 return balance;
}


///**************************************************************************
//Function: Speed PI control
//Input   : encoder_left：Left wheel encoder reading；encoder_right：Right wheel encoder reading
//Output  : Speed control PWM
//函数功能：速度控制PWM		
//入口参数：encoder_left：左轮编码器读数；encoder_right：右轮编码器读数
//返回  值：速度控制PWM
//**************************************************************************/
////修改前进后退速度，请修改Target_Velocity，比如，改成60
int Velocity_PI(int encoder_left,int encoder_right)
{  
    static float velocity,Encoder_Least,Encoder_bias,Movement;
	  static float Encoder_Integral;

	
		if(g_newcarstate==enRUN)    	Movement=Car_Target_Velocity;	  //遥控前进信号 Remote control forward signal
		else if(g_newcarstate==enBACK)	Movement=-Car_Target_Velocity;  //遥控后退信号 Remote control back signal
		else		Movement=Move_X;
			
   //================速度PI控制器 Speed PI controller=====================//	
		Encoder_Least =0-(encoder_left+encoder_right);                    //获取最新速度偏差=目标速度（此处为零）-测量速度（左右编码器之和）  //Obtain the latest speed deviation=target speed (here zero) - measured speed (sum of left and right encoders) 
		Encoder_bias *= 0.84f;		                                          //一阶低通滤波器     //First order low-pass filter     
		Encoder_bias += Encoder_Least*0.16f;	                              //一阶低通滤波器，减缓速度变化  //First order low-pass filter to slow down speed changes
		Encoder_Integral +=Encoder_bias;                                  //积分出位移 积分时间：5ms //Integral offset time: 5ms
		Encoder_Integral=Encoder_Integral+Movement;                       //接收遥控器数据，控制前进后退 //Receive remote control data and control forward and backward movement
		if(Encoder_Integral>20000)  	Encoder_Integral=16000;             //积分限幅 //Integral limit
		if(Encoder_Integral<-20000)	  Encoder_Integral=-16000;            //积分限幅	 //Integral limit
		velocity=-Encoder_bias*Velocity_Kp-Encoder_Integral*Velocity_Ki;     //速度控制	 //Speed control
		
//		if(Turn_Off(Angle_Balance,battery)==1) Encoder_Integral=0;//电机关闭后清除积分 //Clear points after motor shutdown 

		
	  return velocity;
} 



///**************************************************************************
//Function: Turn control
//Input   : Z-axis angular velocity
//Output  : Turn control PWM
//函数功能：转向控制 
//入口参数：Z轴陀螺仪
//返回  值：转向控制PWM
//**************************************************************************/
// ? pid.c ????? Turn_PD ?????????
// ?????????????
// ???:15-20 ???? 10?,??????? Car_Turn_Amplitude_speed ????
// 转向控制相关宏定义
// 10度点动周期：15-40 (取决于摩擦力和速度)
#define TURN_STEP_CYCLES  20  
// 掉头周期：180度大约需要 18倍于10度的时间，建议从 360 开始调试
#define TURN_AROUND_CYCLES  200

/**
 * 转向控制函数：包含点动和掉头功能
 */
int Turn_PD(float gyro)
{
    static float Turn_Target, turn_PWM;
    float Kp = Turn_Kp, Kd = Turn_Kd;
    
    // 静态变量用于计时
    static int Turn_Count = 0;      
    static enCarState Last_State = enSTOP; 

    // 1. 状态切换检测：如果状态改变，重置计数器
    if (g_newcarstate != Last_State)
    {
        Turn_Count = 0; 
        Last_State = g_newcarstate;
    }

    // 2. 逻辑分支处理
    if (g_newcarstate == enLEFT) // 左转点动
    {
        if (Turn_Count < TURN_STEP_CYCLES) 
        {
            Turn_Target = -Car_Turn_Amplitude_speed;
            Turn_Count++; 
        }
        else 
        {
            Turn_Target = 0; 
        }
    }
    else if (g_newcarstate == enRIGHT) // 右转点动
    {
        if (Turn_Count < TURN_STEP_CYCLES) 
        {
            Turn_Target = Car_Turn_Amplitude_speed;
            Turn_Count++; 
        }
        else 
        {
            Turn_Target = 0; 
        }
    }
    // ============== 新增：掉头功能 (Turn Around) ==============
    else if (g_newcarstate == enTurnAround) 
    {
        if (Turn_Count < TURN_AROUND_CYCLES) 
        {
            // 设置为最大转向速度或固定值，这里使用左转掉头
            // 如果觉得太慢，可以把 Car_Turn_Amplitude_speed 乘以一个系数，例如 * 1.5
            Turn_Target = -Car_Turn_Amplitude_speed; 
            Turn_Count++;
        }
        else
        {
            Turn_Target = 0; // 完成 180 度后停止旋转
        }
    }
    // ========================================================
    else if (g_newcarstate == enTLEFT) // 原地左旋 (持续)
    {
        Turn_Target = -50; 
    }
    else if (g_newcarstate == enTRIGHT) // 原地右旋 (持续)
    {
        Turn_Target = 50;  
    }
    else
    {
        Turn_Target = 0;
        Turn_Count = 0; 
    }

    // 3. 直线行驶时的陀螺仪修正 (Kd)
    if (g_newcarstate == enRUN || g_newcarstate == enBACK)
    {
        Kd = Turn_Kd; 
    } 
    else 
    {
        Kd = 0; 
    } 

    // 4. 计算最终 PWM
    turn_PWM = Turn_Target * Kp + gyro * Kd; 
    
    return turn_PWM;
}










































