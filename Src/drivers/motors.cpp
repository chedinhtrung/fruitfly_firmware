#include "motors.hpp"
#include "stm32f4xx_hal_tim.h"

extern TIM_HandleTypeDef htim8;

Motors::Motors(){
    FL = 0;
    FR = 0; 
    BL = 0;
    BR = 0;
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1); 
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1); 
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1); 
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1); 
}