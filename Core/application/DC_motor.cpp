#include "DC_motor.h"
#include "stm32f1xx_hal_gpio.h"
#include "stm32f1xx_hal_tim.h"
#include "tim.h"
#include <cstdint>
#include "usart.h"
#include "stdlib.h"
extern "C" volatile int32_t encoder;


//转一圈encode加10
#define ENCODE_PER_ROTATION 13
#define GEAR_RATIO 20.4f
volatile int32_t dif_encoder;
volatile float ring_per_loop ;
volatile float rps ;
static int32_t last_encode;

//以下是实现PID设置的变量
volatile float target_rps;//要在-12 ~ +12之间
//volatile float now_rps就是rps;
volatile float error=0;//比例误差
volatile float last_error=0;
volatile float delta_error=0;//除以10ms就是微分误差kd；
volatile float all_error=0;//积分误差
volatile float kp = 0.3;
volatile float ki = 0.1;
volatile float kd = 0;
volatile float pid_value;


uint8_t rxbuf[32];//这个是为了将target传入而设



DC_motor::DC_motor(){};
DC_motor::~DC_motor(){};
void DC_motor::attach(Pin_t in1, Pin_t in2)
{
   _in1 = in1;
   _in2 = in2;
};
void DC_motor::run(uint16_t pwm_value)
{
    _pwm_value = pwm_value;
    
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, _pwm_value);
    //HAL_GPIO_WritePin(_in1.port, _in1.pin, GPIO_PIN_SET);
    //HAL_GPIO_WritePin(_in2.port, _in2.pin, GPIO_PIN_RESET);
    //32,33行在DC_motor::direction这个函数中已经把_in1和_in2的值设置好了
}
void DC_motor::direction(bool direction)
{
    if (direction)
    {
        HAL_GPIO_WritePin(_in1.port, _in1.pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(_in2.port, _in2.pin, GPIO_PIN_RESET);
    }
    else
    {
        HAL_GPIO_WritePin(_in1.port, _in1.pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(_in2.port, _in2.pin, GPIO_PIN_SET);
    }
}
void DC_motor::stop()
{
    HAL_GPIO_WritePin(_in1.port, _in1.pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(_in2.port, _in2.pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
}
void DC_motor::brake()
{
    HAL_GPIO_WritePin(_in1.port, _in1.pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(_in2.port, _in2.pin, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
}

extern "C" void motor_test()
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rxbuf, sizeof(rxbuf));
    DC_motor motor1;
    motor1.attach(Pin_t{GPIOA, GPIO_PIN_7}, Pin_t{GPIOB, GPIO_PIN_1});
while (1)
{
    
  
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_8, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
    
    
    /*motor1.direction(true);
    
    motor1.run(1000);
    HAL_Delay(1000);

    motor1.stop();

    motor1.direction(false);
    motor1.run(2000);
    HAL_Delay(1000);
    
    motor1.brake();
    */

    //以下是PID测试
    if(pid_value > 12)
    {
        pid_value = 12;
    }
    else if (pid_value <-12) 
    {
        pid_value = -12;
    }
    int tmp_pwm_value = 7200 / 15 * pid_value;
    if(pid_value > 0)
    {
        motor1.run(0);
        motor1.direction(true);
        motor1.run(tmp_pwm_value);
        
    }
    else
    {
        motor1.run(0);
        motor1.direction(false);
        motor1.run(-tmp_pwm_value);
       
    };
    

    /*//这段是灯
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);

    HAL_Delay(1000);
    */
}


}

extern "C" void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM4)
    {//tim4的中断周期为10ms
    {   
        dif_encoder = (encoder - last_encode);
        ring_per_loop = (float)dif_encoder / ENCODE_PER_ROTATION / GEAR_RATIO; //在10ms中转的圈数（一个小数）
        rps = ring_per_loop * 100;//一次tim中断时间为10ms，*100就是1秒转的圈数      
        last_encode = encoder;
        //以下是PID
        error =target_rps - rps;
        delta_error = (error - last_error) / 0.01;
        all_error += error * 0.01;
        last_error = error;
        if (all_error > 20)
        {
            pid_value = kp * error + kd * delta_error + ki * 20;
        }
        else if (all_error < -20) 
        {
            pid_value = kp * error + kd * delta_error + ki * -20;
        }
        else
        {
        pid_value = kp * error + kd * delta_error + ki * all_error;
        }
    }
    }
}




//以下是为了通过串口设置target_rps，就是将串口接收的值传入变量
extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart,uint16_t Size)
{
  if (huart->Instance == USART1)
  {
    if (Size < sizeof(rxbuf))
    {
      rxbuf[Size] = '\0';
      target_rps = atof((char *)rxbuf);
    }
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rxbuf, sizeof(rxbuf));
  }
}