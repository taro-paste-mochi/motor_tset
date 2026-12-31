#include "DC_motor.h"
#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_gpio.h"
#include "stm32f1xx_hal_tim.h"
#include "tim.h"
#include <cstdint>
#include <stdint.h>
#include <sys/_intsup.h>
#include "usart.h"
#include "stdlib.h"



//转一圈encode加10
#define ENCODE_PER_ROTATION 1060.8//x4 (13 *20.4 *4)
#define GEAR 20.4f
volatile int pid_pwm_value;
volatile bool direction = 1;
volatile int target_rps;
volatile float i_limit = 1;
float kp = 0.1;
float ki = 0.01;
float kd;

/*
volatile int32_t dif_encoder;
volatile float ring_per_loop ;
volatile float rps ;
static int16_t last_encode;

//以下是实现PID设置的变量
volatile float target_rps;//要在-12 ~ +12之间
//volatile float now_rps就是rps;
volatile float error=0;//比例误差
volatile float last_error=0;
volatile float delta_error=0;//除以10ms就是微分误差kd；
volatile float all_error=0;//积分误差
volatile float kp = 1;
volatile float ki = 0.1;
volatile float kd = 0;
volatile float pid_value;
int tmp_pwm_value;
*/

/* 
uint8_t rxbuf[32];//这个是为了将target传入而设
*/



/*   -----以下是DC_motor这个类内的函数定义-----   */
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

/*   -----以下是PID这个类的类内函数定义-----   */
PID::PID(){};
PID::~PID(){};
void PID::receive_data()
{
    _encoder = __HAL_TIM_GET_COUNTER(&htim2);//encoder/4 才是真正的一个码
}
void PID::receive_target_rps(int a)
{
    _target_rps = a;
    if(_last_target_rps != _target_rps)
    {
        _all_error = 0;
    }
    _last_target_rps = _target_rps;
}
void PID::calculate_all_kinds_of_error()
{
    _dif_encoder = (float)(int16_t)(_encoder - _last_encode)/4;
    _rps = ((_dif_encoder / GEAR) /13) / 0.01;//编码器值除以减速比再除以13为真实转的圈数，再除以时间10ms就得到rps
    _last_encode = _encoder;

    _error = _target_rps - _rps;
    _all_error += _error;
    _delta_error = _error - _last_error; 
    _last_error = _error;
}
void PID::limit_i_s(int a,float b)//a属于+-3
{
    _ki = b;
    _i_limit = a;
    _i_value = _ki * _all_error;
    if(b == 0)
    {
        _all_error = 0;
    }
    if(_i_value >= _i_limit && _i_value > 0)
    {
        _i_value = _i_limit;
        _all_error = _i_limit / _ki;
    }
    else if(_i_value <= -_i_limit && _i_value < 0)
    {
        _i_value = -_i_limit;
        _all_error = -_i_limit / _ki;
    }
}
void PID::set_pid_num(float a, float c)
{
    _kp = a;

    _kd = c;
    _pid_value = _kp * _error + _ki * _all_error + _kd * _delta_error;
    direction = 1;
    if(_pid_value < 0)
    {
        _pid_value = -_pid_value;
        direction =0;
    }
    if(_pid_value > 13)
    {
        _pid_value = 13;
    }
}
int PID::get_pwm_value()
{
    _tmp_pwm_value = 7200 / 15 * _pid_value;
    return _tmp_pwm_value;
}


/*   -----以下是主函数的代码-----   */
DC_motor motor1;
PID motor1_pid;
extern "C" void motor_test()
{
    /*HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rxbuf, sizeof(rxbuf));*/
    
    motor1.attach(Pin_t{GPIOA, GPIO_PIN_7}, Pin_t{GPIOB, GPIO_PIN_1});
while (1)
{
    //令stby为高电平，并让灯亮起。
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

    //以下是PID测试(正式代码区)
    motor1.direction(direction);
    motor1.run(pid_pwm_value);


    //(正式代码结束)


    /*if(pid_value > 12)
    {
        pid_value = 12;
    }
    else if (pid_value <-12) 
    {
        pid_value = -12;
    }
    tmp_pwm_value = 7200 / 15 * pid_value;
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
       
    };*/
    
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
        /*正式代码区*/
        motor1_pid.receive_target_rps(target_rps);
        motor1_pid.receive_data();
        motor1_pid.calculate_all_kinds_of_error();
        motor1_pid.limit_i_s(i_limit, ki);
        motor1_pid.set_pid_num(kp, kd);
        pid_pwm_value = motor1_pid.get_pwm_value();

        /*正式代码结束*/

        
        /*{   float i_value = ki * all_error ;
            encoder = (int16_t)__HAL_TIM_GET_COUNTER(&htim2);
            dif_encoder = (int32_t)(encoder - last_encode);
            ring_per_loop = (float)dif_encoder / ENCODE_PER_ROTATION ; //在10ms中转的圈数（一个小数）
            rps = ring_per_loop * 100 *4;//一次tim中断时间为10ms，*100就是1秒转的圈数      
            last_encode = encoder;
            //以下是PID
            error =target_rps - rps;
            delta_error = (error - last_error) / 0.01;
            all_error += error;
            last_error = error;
            if (i_value > i_limit)
            {    
                all_error = 20;
                i_value = i_limit;
            }
            else if (i_value < -i_limit)
            {
               
                i_value = -i_limit;
            }
            if (all_error > 3) 
            {
                all_error = 3;
            }
            else if (all_error<-3) 
            {
                all_error = -3;
            }
              pid_value = kp * error + kd * delta_error + ki * all_error;
        }*/
    }
}



/*
//以下是为了通过串口设置target_rps，就是将串口接收的值传入变量
extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart,uint16_t Size)
{
  if (huart->Instance == USART1)
  {
    if (Size < sizeof(rxbuf))
    {
      rxbuf[Size] = '\0';
      target_rps = atof((char *)rxbuf);
      all_error = 0;
      last_error =0;
    }
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rxbuf, sizeof(rxbuf));
  }
}*/