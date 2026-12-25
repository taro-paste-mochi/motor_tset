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
#endif