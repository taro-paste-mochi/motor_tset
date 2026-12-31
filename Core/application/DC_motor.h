#ifndef DC_MOTOR_H
#define DC_MOTOR_H
#include "main.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
} Pin_t;

class DC_motor
{
public:
    DC_motor();
    ~DC_motor();
    void attach(Pin_t _in1, Pin_t _in2);
    void run(uint16_t _pwm_value);
    void direction(bool _direction);

    void stop();
    void brake();

private:
    Pin_t _in1;
    Pin_t _in2;
    uint16_t _pwm_value;


};
/*   ---while里的---
   //以下是PID测试
    if(pid_value > 12)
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
       
    };
*/

/*  ---tim4中段回调函数中的---
extern "C" void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM4)
    {//tim4的中断周期为10ms
        {   float i_value = ki * all_error ;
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
        }
    }
}
*/



class PID
{
public:
    PID();
    ~PID();
    void receive_data();
    void receive_target_rps(int a);
    void calculate_all_kinds_of_error();
    void set_pid_num(float a, float c);
    void limit_i_s(int a ,float b);
    int get_pwm_value();

private:
    volatile int16_t _encoder;
    volatile float _dif_encoder;
    //volatile float _ring_per_loop ;
    volatile float _rps ;
    volatile int16_t _last_encode =  0 ;
    
    //以下是实现PID设置的变量
    volatile float _target_rps;//要在-12 ~ +12之间
    //volatile float now_rps就是rps;
    volatile float _error=0;//比例误差
    volatile float _last_error=0;
    volatile float _delta_error=0;//除以10ms就是微分误差kd；
    volatile float _all_error=0;//积分误差
    volatile float _kp = 1;
    volatile float _ki = 0.1;
    volatile float _kd = 0;
    volatile float _pid_value;
    
    int _tmp_pwm_value;
    
    float _i_limit;
    float _i_value;
    int _last_target_rps;


};
#endif