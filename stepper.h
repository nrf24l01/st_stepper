#ifndef STEPPER_H
#define STEPPER_H

#include "stm32f411xe.h"
#include <stdint.h>
#include <stdbool.h>
#include "stm32f4xx_hal.h"

// Stepper modes
typedef enum {
    STEPPER_MODE_KEEP_SPEED = 0,
    STEPPER_MODE_FOLLOW_POSE = 1
} Stepper_Mode;

// Stepper movement types
typedef enum {
  STEPPER_ABSOLUTE = 0,
  STEPPER_RELATIVE = 1
} Stepper_MovementType;

typedef enum {
  STEPPER_NORMAL_EN = 0,
  STEPPER_INVERT_EN = 1
} Stepper_EnMode;

// Main stepper struct with all required to work data
typedef struct Stepper Stepper;

// Stepper struct create functions
Stepper *
stepper_create_2wire(uint16_t steps_per_revolution,
                     GPIO_TypeDef *step_pin_GPIOx, uint16_t step_pin_Pin,
                     GPIO_TypeDef *dir_pin_GPIOx, uint16_t dir_pin_Pin,
                     TIM_HandleTypeDef *htim, uint32_t timer_frequency);
Stepper *
stepper_create_2wire_en(uint16_t steps_per_revolution,
                        GPIO_TypeDef *step_pin_GPIOx, uint16_t step_pin_Pin,
                        GPIO_TypeDef *dir_pin_GPIOx, uint16_t dir_pin_Pin,
                        GPIO_TypeDef *enable_pin_GPIOx, uint16_t enable_pin_Pin,
                        TIM_HandleTypeDef *htim, uint32_t timer_frequency, Stepper_EnMode en_mode);

Stepper *
stepper_create_4wire(uint16_t steps_per_revolution,
                     GPIO_TypeDef *step1_pin_GPIOx, uint16_t step1_pin_Pin,
                     GPIO_TypeDef *step2_pin_GPIOx, uint16_t step2_pin_Pin,
                     GPIO_TypeDef *step3_pin_GPIOx, uint16_t step3_pin_Pin,
                     GPIO_TypeDef *step4_pin_GPIOx, uint16_t step4_pin_Pin,
                     TIM_HandleTypeDef *htim, uint32_t timer_frequency);
Stepper *
stepper_create_4wire_en(uint16_t steps_per_revolution,
                        GPIO_TypeDef *step1_pin_GPIOx, uint16_t step1_pin_Pin,
                        GPIO_TypeDef *step2_pin_GPIOx, uint16_t step2_pin_Pin,
                        GPIO_TypeDef *step3_pin_GPIOx, uint16_t step3_pin_Pin,
                        GPIO_TypeDef *step4_pin_GPIOx, uint16_t step4_pin_Pin,
                        GPIO_TypeDef *enable_pin_GPIOx, uint16_t enable_pin_Pin,
                        TIM_HandleTypeDef *htim, uint32_t timer_frequency, Stepper_EnMode en_mode);

// Core functions
bool stepper_tick(Stepper *stepper);
uint32_t stepper_step_interval(Stepper *stepper); // in us
bool stepper_get_state(Stepper *stepper);

// Stepper odometry functions
void stepper_set_current(Stepper *stepper, int32_t position);
void stepper_set_current_deg(Stepper *stepper, float deg);
int32_t stepper_get_current(Stepper *stepper);
float stepper_get_current_deg(Stepper *stepper);

// Stepper mode set function
void stepper_set_mode(Stepper *stepper, Stepper_Mode mode);

// Stepper KEEP_SPEED mode functions
void stepper_set_speed(Stepper *stepper, uint32_t speed);
void stepper_set_speed_deg(Stepper *stepper, float speed_deg);
uint32_t stepper_get_speed(Stepper *stepper);
float stepper_get_speed_deg(Stepper *stepper);

// Stepper FOLLOW_POSE mode functions
void stepper_set_target(Stepper *stepper, int32_t target, Stepper_MovementType mode);
void stepper_set_target_deg(Stepper *stepper, float target_deg, Stepper_MovementType mode);
int32_t stepper_get_target(Stepper *stepper);
float stepper_get_target_deg(Stepper *stepper);

// Stepper FOLLOW_POSE speed functions
void stepper_set_max_speed(Stepper *stepper, uint32_t max_speed);
void stepper_set_max_speed_deg(Stepper *stepper, float max_speed_deg);
void stepper_set_acceleration(Stepper *stepper, uint32_t acceleration);
void stepper_set_acceleration_deg(Stepper *stepper, float acceleration_deg);

// Stepper power(enable/disable) functions, will do smth only if enable pin was defined
void stepper_enable(Stepper *stepper);
void stepper_disable(Stepper *stepper);
void stepper_auto_power(Stepper *stepper, bool enable);

// Stepper stop functions
void stepper_stop(Stepper *stepper);
void stepper_immediate_stop(Stepper *stepper);
void stepper_reset(Stepper *stepper); // stepper immediate stop + set current to 0

#endif /* STEPPER_H */