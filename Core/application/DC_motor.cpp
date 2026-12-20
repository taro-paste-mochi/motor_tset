#include "DC_motor.h"
#include "stm32f1xx_hal_gpio.h"
#include "stm32f1xx_hal_tim.h"
#include "tim.h"
#include <cstdint>
extern "C" volatile int32_t encoder;


//转一圈encode加10
#define ENCODE_PER_ROTATION 10
volatile int32_t de;
volatile float deg ;
volatile float rpm ;
static uint32_t last_time;
static int32_t last_encode;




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
    DC_motor motor1;
    motor1.attach(Pin_t{GPIOA, GPIO_PIN_7}, Pin_t{GPIOB, GPIO_PIN_1});
while (1)
{

  
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_8, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
    
    
    motor1.direction(true);
    
    motor1.run(1000);
    HAL_Delay(1000);

    motor1.stop();

    motor1.direction(false);
    motor1.run(2000);
    HAL_Delay(1000);
    
    motor1.brake();

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);

    HAL_Delay(1000);
    
}
}

extern "C" void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM4)
    {
    {   
        volatile uint32_t now_time = HAL_GetTick();
        de = encoder - last_encode;
        deg = de * 360.0f/ENCODE_PER_ROTATION; 
        rpm = deg / (now_time - last_time) * 1000.0f ;
        last_time = now_time;
        last_encode = encoder;
    }
    }
}