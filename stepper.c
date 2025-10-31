#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include "stepper.h"

typedef enum { STEPPER_FORWARD = 1, STEPPER_BACKWARD = -1 } Stepper_Direction;
typedef enum { STEPPER_STEP_LOW = 0, STEPPER_STEP_HIGH = 1 } Stepper_StepState;

typedef enum {
  STEPPER_DRIVER_2_WIRE = 2,
  STEPPER_DRIVER_4_WIRE = 4
} Stepper_DriverType;

typedef struct StepperPin {
    GPIO_TypeDef *GPIOx;
    uint16_t Pin;
} StepperPin;

typedef struct Stepper_2WireState {
  Stepper_Direction last_dir;
  Stepper_StepState last_step_state;
} Stepper_2WireState;

typedef enum {
  WAITING = 0,
  ACCELERATING = 1,
  CRUISING = 2,
  DECELERATING = 3
} Stepper_FollowPosePhase;

typedef struct Stepper_FollowPosePlan {
    int32_t accel_distance;   // In steps
    int32_t cruise_distance;  // In steps
    Stepper_FollowPosePhase phase;
    uint32_t accel_interval; // Interval between accel++
    uint32_t last_accel_time; // Last time acceleration step was taken
    uint32_t accel_time;      // Duration of acceleration phase
    int32_t start_distance;   // Starting position for the movement
} Stepper_FollowPosePlan;

typedef struct Stepper {
    // Configuration
    uint16_t steps_per_revolution;
    TIM_HandleTypeDef *htim;
    uint32_t timer_frequency;

    // Main Pins
    StepperPin step_pins[4];
    Stepper_DriverType driver_type;

    // Enable Pin
    StepperPin enable_pin;
    uint8_t has_enable_pin;
    Stepper_EnMode en_mode;
    bool auto_power;

    // State
    Stepper_Mode mode;
    int32_t current; // in steps
    int32_t target;  // in steps
    Stepper_FollowPosePlan motion_plan;
    int32_t current_speed; // in steps per second
    uint32_t max_speed;  // in steps per second
    uint32_t acceleration; // in steps per second squared

    // Driver control variables
    uint32_t step_interval;   // in microseconds
    uint32_t last_step_time;  // in timer ticks
    uint8_t last_step_index;  // for 4-wire drivers
    Stepper_2WireState state; // for 2-wire drivers
} Stepper;

static const uint8_t steps_4_wire[] = {
    0b1000,
    0b1100,
    0b0100,
    0b0110,
    0b0010,
    0b0011,
    0b0001,
    0b1001
};

void stepper_apply_base_config(Stepper *stepper, uint16_t steps_per_revolution,
                               TIM_HandleTypeDef *htim,
                               uint32_t timer_frequency) {
  // Initialize values
  stepper->steps_per_revolution = steps_per_revolution;
  stepper->htim = htim;
  stepper->timer_frequency = timer_frequency;
  
  // Set initial state
  stepper->mode = STEPPER_MODE_KEEP_SPEED;
  stepper->current = 0;
  stepper->target = 0;
  stepper->max_speed = 0;
  stepper->acceleration = 0;
  stepper->step_interval = 0;
  stepper->last_step_time = 0;
  stepper->last_step_index = 0;
  stepper->state.last_dir = 0;
  stepper->state.last_step_state = STEPPER_STEP_LOW;
  stepper->current_speed = 0;
  stepper->auto_power = false;

  stepper->motion_plan.accel_distance = 0;
  stepper->motion_plan.cruise_distance = 0;
  stepper->motion_plan.phase = WAITING;
  stepper->motion_plan.accel_interval = 0;
  stepper->motion_plan.last_accel_time = 0;
  stepper->motion_plan.accel_time = 0;
  stepper->motion_plan.start_distance = 0;
}

/* Create stepper struct for 2-wire driver(step and dir) without enable pin */
Stepper *stepper_create_2wire(uint16_t steps_per_revolution,
                              GPIO_TypeDef *step_pin_GPIOx,
                              uint16_t step_pin_Pin,
                              GPIO_TypeDef *dir_pin_GPIOx, uint16_t dir_pin_Pin,
                              TIM_HandleTypeDef *htim,
                              uint32_t timer_frequency) {
  // Allocate for struct
  Stepper *stepper = (Stepper *)malloc(sizeof(Stepper));

  // Apply base configuration
  stepper_apply_base_config(stepper, steps_per_revolution, htim, timer_frequency);

  // Configure pins
  stepper->step_pins[0].GPIOx = step_pin_GPIOx;
  stepper->step_pins[0].Pin = step_pin_Pin;
  stepper->step_pins[1].GPIOx = dir_pin_GPIOx;
  stepper->step_pins[1].Pin = dir_pin_Pin;
  stepper->enable_pin.GPIOx = NULL;
  stepper->enable_pin.Pin = 0;
  stepper->driver_type = STEPPER_DRIVER_2_WIRE;
  stepper->has_enable_pin = 0;
  stepper->en_mode = STEPPER_NORMAL_EN;

  return stepper;
}


/* Create stepper struct for 2-wire driver(step and dir) with enable pin */
Stepper *
stepper_create_2wire_en(uint16_t steps_per_revolution,
                        GPIO_TypeDef *step_pin_GPIOx, uint16_t step_pin_Pin,
                        GPIO_TypeDef *dir_pin_GPIOx, uint16_t dir_pin_Pin,
                        GPIO_TypeDef *enable_pin_GPIOx, uint16_t enable_pin_Pin,
                        TIM_HandleTypeDef *htim, uint32_t timer_frequency, Stepper_EnMode en_mode) {
  // Allocate for struct
  Stepper *stepper = (Stepper *)malloc(sizeof(Stepper));

  // Apply base configuration
  stepper_apply_base_config(stepper, steps_per_revolution, htim, timer_frequency);

  // Configure pins
  stepper->step_pins[0].GPIOx = step_pin_GPIOx;
  stepper->step_pins[0].Pin = step_pin_Pin;
  stepper->step_pins[1].GPIOx = dir_pin_GPIOx;
  stepper->step_pins[1].Pin = dir_pin_Pin;
  stepper->enable_pin.GPIOx = NULL;
  stepper->enable_pin.Pin = 0;
  stepper->driver_type = STEPPER_DRIVER_2_WIRE;

  // Enable pin
  stepper->has_enable_pin = 1;
  stepper->enable_pin.GPIOx = enable_pin_GPIOx;
  stepper->enable_pin.Pin = enable_pin_Pin;
  stepper->en_mode = en_mode;

  return stepper;
}

/* Create stepper struct for 4-wire driver(one pin per coil) without enable pin */
Stepper *
stepper_create_4wire(uint16_t steps_per_revolution,
                     GPIO_TypeDef *step1_pin_GPIOx, uint16_t step1_pin_Pin,
                     GPIO_TypeDef *step2_pin_GPIOx, uint16_t step2_pin_Pin,
                     GPIO_TypeDef *step3_pin_GPIOx, uint16_t step3_pin_Pin,
                     GPIO_TypeDef *step4_pin_GPIOx, uint16_t step4_pin_Pin,
                     TIM_HandleTypeDef *htim, uint32_t timer_frequency) {
  // Allocate for struct
  Stepper *stepper = (Stepper *)malloc(sizeof(Stepper));

  // Apply base configuration
  stepper_apply_base_config(stepper, steps_per_revolution, htim, timer_frequency);

  // Configure pins
  stepper->step_pins[0].GPIOx = step1_pin_GPIOx;
  stepper->step_pins[0].Pin = step1_pin_Pin;
  stepper->step_pins[1].GPIOx = step2_pin_GPIOx;
  stepper->step_pins[1].Pin = step2_pin_Pin;
  stepper->step_pins[2].GPIOx = step3_pin_GPIOx;
  stepper->step_pins[2].Pin = step3_pin_Pin;
  stepper->step_pins[3].GPIOx = step4_pin_GPIOx;
  stepper->step_pins[3].Pin = step4_pin_Pin;
  stepper->enable_pin.GPIOx = NULL;
  stepper->enable_pin.Pin = 0;
  stepper->driver_type = STEPPER_DRIVER_4_WIRE;
  stepper->has_enable_pin = 0;
  stepper->en_mode = STEPPER_NORMAL_EN;

  return stepper;
}

/* Create stepper struct for 4-wire driver(one pin per coil) with enable pin */
Stepper *
stepper_create_4wire_en(uint16_t steps_per_revolution,
                        GPIO_TypeDef *step1_pin_GPIOx, uint16_t step1_pin_Pin,
                        GPIO_TypeDef *step2_pin_GPIOx, uint16_t step2_pin_Pin,
                        GPIO_TypeDef *step3_pin_GPIOx, uint16_t step3_pin_Pin,
                        GPIO_TypeDef *step4_pin_GPIOx, uint16_t step4_pin_Pin,
                        GPIO_TypeDef *enable_pin_GPIOx, uint16_t enable_pin_Pin,
                        TIM_HandleTypeDef *htim, uint32_t timer_frequency, Stepper_EnMode en_mode) {
    // Allocate for struct
    Stepper *stepper = (Stepper *)malloc(sizeof(Stepper));

    // Apply base configuration
    stepper_apply_base_config(stepper, steps_per_revolution, htim, timer_frequency);

    // Configure pins
    stepper->step_pins[0].GPIOx = step1_pin_GPIOx;
    stepper->step_pins[0].Pin = step1_pin_Pin;
    stepper->step_pins[1].GPIOx = step2_pin_GPIOx;
    stepper->step_pins[1].Pin = step2_pin_Pin;
    stepper->step_pins[2].GPIOx = step3_pin_GPIOx;
    stepper->step_pins[2].Pin = step3_pin_Pin;
    stepper->step_pins[3].GPIOx = step4_pin_GPIOx;
    stepper->step_pins[3].Pin = step4_pin_Pin;
    stepper->enable_pin.GPIOx = enable_pin_GPIOx;
    stepper->enable_pin.Pin = enable_pin_Pin;
    stepper->driver_type = STEPPER_DRIVER_4_WIRE;
    stepper->has_enable_pin = 1;
    stepper->en_mode = en_mode;

    return stepper;
}

// Some helper functions for unit conversion
int32_t stepper_from_step_to_deg(Stepper *stepper, float deg) {
  return (int32_t)((deg / 360.0f) * stepper->steps_per_revolution);
}
float stepper_from_deg_to_step(Stepper *stepper, int32_t steps) {
  return ((float)steps / (float)stepper->steps_per_revolution) * 360.0f;
}

// Stepper odometry functions
void stepper_set_current(Stepper *stepper, int32_t position) {
  stepper->current = position;
}
void stepper_set_current_deg(Stepper *stepper, float deg) {
  stepper->current = stepper_from_step_to_deg(stepper, deg);
}
int32_t stepper_get_current(Stepper *stepper) {
  return stepper->current;
}
float stepper_get_current_deg(Stepper *stepper) {
  return stepper_from_deg_to_step(stepper, stepper->current);
}

// Stepper mode set function
void stepper_set_mode(Stepper *stepper, Stepper_Mode mode) {
  stepper->mode = mode;
}

// Stepper KEEP_SPEED mode functions
void stepper_set_speed(Stepper *stepper, uint32_t speed) {
  stepper->max_speed = speed;
}
void stepper_set_speed_deg(Stepper *stepper, float speed_deg) {
  stepper->max_speed = stepper_from_step_to_deg(stepper, speed_deg);
}
uint32_t stepper_get_speed(Stepper *stepper) {
  return stepper->max_speed;
}
float stepper_get_speed_deg(Stepper *stepper) {
  return stepper_from_deg_to_step(stepper, stepper->max_speed);
}

// Stepper FOLLOW_POSE mode functions
void stepper_set_target(Stepper *stepper, int32_t target, Stepper_MovementType mode) {
  if (mode == STEPPER_ABSOLUTE) {
    stepper->target = target;
  } else if (mode == STEPPER_RELATIVE) {
    stepper->target = stepper->current + target;
  }
}
void stepper_set_target_deg(Stepper *stepper, float target_deg, Stepper_MovementType mode) {
  int32_t target_steps = stepper_from_step_to_deg(stepper, target_deg);
  stepper_set_target(stepper, target_steps, mode);
}
int32_t stepper_get_target(Stepper *stepper) {
  return stepper->target;
}
float stepper_get_target_deg(Stepper *stepper) {
  return stepper_from_deg_to_step(stepper, stepper->target);
}

// Stepper FOLLOW_POSE speed functions
void stepper_set_max_speed(Stepper *stepper, uint32_t max_speed) {
    stepper->max_speed = max_speed;
}
void stepper_set_max_speed_deg(Stepper *stepper, float max_speed_deg) {
    stepper->max_speed = stepper_from_step_to_deg(stepper, max_speed_deg);
}
void stepper_set_acceleration(Stepper *stepper, uint32_t acceleration) {
    stepper->acceleration = acceleration;
}
void stepper_set_acceleration_deg(Stepper *stepper, float acceleration_deg) {
    stepper->acceleration = stepper_from_step_to_deg(stepper, acceleration_deg);
}

// Stepper power functions, only if enable pin is available
void stepper_enable(Stepper *stepper) {
  if (stepper->has_enable_pin) {
    HAL_GPIO_WritePin(stepper->enable_pin.GPIOx, stepper->enable_pin.Pin, stepper->en_mode == STEPPER_NORMAL_EN ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }
}
void stepper_disable(Stepper *stepper) {
  if (stepper->has_enable_pin) {
    HAL_GPIO_WritePin(stepper->enable_pin.GPIOx, stepper->enable_pin.Pin, stepper->en_mode == STEPPER_NORMAL_EN ? GPIO_PIN_RESET : GPIO_PIN_SET);
  }
}
void stepper_auto_power(Stepper *stepper, bool enable) {
  stepper->auto_power = enable;
}

// Stepper stop functions
void stepper_stop(Stepper *stepper) {
  stepper->target = stepper->current;
  stepper->max_speed = 0;
}
void stepper_immediate_stop(Stepper *stepper) {
  stepper->target = stepper->current;
  stepper->current_speed = 0;
  stepper->max_speed = 0;
}
void stepper_reset(Stepper *stepper) {
  stepper_immediate_stop(stepper);
  stepper->current = 0;
}

uint32_t stepper_sleep_interval(Stepper *stepper, int32_t target_speed) {
  uint32_t tgs = (uint32_t)abs(target_speed);
  if (tgs == 0) {
    return 0;
  }
  return (uint32_t)(1000000 / tgs)*stepper->timer_frequency;
}

uint8_t stepper_get_current_step_index(Stepper *stepper, int8_t direction) {
  int8_t index = stepper->last_step_index + direction;
  if (index < 0) {
      index = 7;
  } else if (index > 7) {
      index = 0;
  }
  return (uint8_t)index;
}

void stepper_step(Stepper *stepper, Stepper_Direction direction) {
  switch (stepper->driver_type) {
  case STEPPER_DRIVER_2_WIRE:
    if (direction != stepper->state.last_dir) {
      switch (direction) {
      case STEPPER_FORWARD:
        HAL_GPIO_WritePin(stepper->step_pins[1].GPIOx, stepper->step_pins[1].Pin, GPIO_PIN_SET);
        break;
      case STEPPER_BACKWARD:
        HAL_GPIO_WritePin(stepper->step_pins[1].GPIOx, stepper->step_pins[1].Pin, GPIO_PIN_RESET);
        break;
      }
    }
    switch (stepper->state.last_step_state) {
    case STEPPER_STEP_LOW:
      HAL_GPIO_WritePin(stepper->step_pins[0].GPIOx, stepper->step_pins[0].Pin, GPIO_PIN_SET);
      stepper->state.last_step_state = STEPPER_STEP_HIGH;
      break;
    case STEPPER_STEP_HIGH:
      HAL_GPIO_WritePin(stepper->step_pins[0].GPIOx, stepper->step_pins[0].Pin, GPIO_PIN_RESET);
      stepper->state.last_step_state = STEPPER_STEP_LOW;
      stepper->current += direction;
      break;
    }
    break;
  case STEPPER_DRIVER_4_WIRE: {
    uint8_t step_pattern = steps_4_wire[stepper->last_step_index];
    for (uint8_t i = 0; i < 4; i++) {
      HAL_GPIO_WritePin(stepper->step_pins[i].GPIOx, stepper->step_pins[i].Pin,
                        (step_pattern & (1 << (3 - i))) ? GPIO_PIN_SET
                                        : GPIO_PIN_RESET);
    }
    stepper->last_step_index =
        stepper_get_current_step_index(stepper, direction);
    stepper->current += direction;
    break;
  }
  }
}

uint32_t stepper_accel_interval(Stepper *stepper) {
  return stepper->acceleration == 0 ? 0 : (uint32_t)(stepper->motion_plan.accel_time / stepper->acceleration)*stepper->timer_frequency;
}

void stepper_create_movement_plan(Stepper *stepper) {
  uint32_t to_move = abs(stepper->target - stepper->current);
  if ((stepper->max_speed * stepper->max_speed) / stepper->acceleration >
      to_move) {
    stepper->motion_plan.accel_distance = to_move / 2;
    stepper->motion_plan.cruise_distance = 0;
    stepper->motion_plan.accel_time = (uint32_t)(sqrt((double)to_move / stepper->acceleration)*1000000);
  } else {
    stepper->motion_plan.accel_distance = (stepper->max_speed * stepper->max_speed) / (2 * stepper->acceleration);
    stepper->motion_plan.cruise_distance = to_move - 2 * stepper->motion_plan.accel_distance;
    stepper->motion_plan.accel_time = (uint32_t)(sqrt((stepper->motion_plan.accel_distance*2.0f) / stepper->acceleration)*1000000);
  }
  stepper->motion_plan.accel_interval = stepper_accel_interval(stepper);
}

void stepper_apply_accel(Stepper *stepper) {
  if (stepper->acceleration >= stepper->max_speed) {
    stepper->current_speed = stepper->max_speed;
    stepper->step_interval =
        stepper_sleep_interval(stepper, stepper->current_speed);
    stepper->motion_plan.accel_interval = 10*1000*1000*stepper->timer_frequency; // 10 ms
    return;
  }
  if (stepper->current_speed == stepper->max_speed) {
    return;
  }
  switch (stepper->motion_plan.phase) {
  case ACCELERATING: {
    uint32_t current_tick = stepper->htim->Instance->CNT;
    int8_t direction = stepper->target > stepper->current ? 1 : -1;
    if (stepper->current_speed < (int32_t)stepper->max_speed) {
      if (current_tick - stepper->motion_plan.last_accel_time >=
          stepper->motion_plan.accel_interval) {;
        stepper->current_speed += direction;
        if (stepper->current_speed > (int32_t)stepper->max_speed) {
          stepper->current_speed = (int32_t)stepper->max_speed;
        }
        stepper->motion_plan.last_accel_time = current_tick;
        stepper->step_interval =
            stepper_sleep_interval(stepper, stepper->current_speed);
      }
    }
    break;
  }
  case DECELERATING: {
    uint32_t current_tick = stepper->htim->Instance->CNT;
    int8_t direction = stepper->target > stepper->current ? 1 : -1;
    if (stepper->current_speed > 0) {
      if (current_tick - stepper->motion_plan.last_accel_time >=
          stepper->motion_plan.accel_interval) {
        stepper->current_speed -= direction;
        if (stepper->current_speed < 0) {
          stepper->current_speed = 0;
        }
        stepper->motion_plan.last_accel_time = current_tick;
        stepper->step_interval =
            stepper_sleep_interval(stepper, stepper->current_speed);
      }
    }
    break;
  }
  default:
    break;
  }
}

// Stepper core functions
bool stepper_tick(Stepper * stepper) {
  if (stepper->driver_type == STEPPER_DRIVER_2_WIRE && stepper->state.last_step_state == STEPPER_STEP_HIGH) {
    // Complete the last step
    HAL_GPIO_WritePin(stepper->step_pins[0].GPIOx, stepper->step_pins[0].Pin, GPIO_PIN_RESET);
    stepper->state.last_step_state = STEPPER_STEP_LOW;  // Reset pin state
    stepper->last_step_time = stepper->htim->Instance->CNT; // Update last step time
    return true;
  }
  switch (stepper->mode) {
  case STEPPER_MODE_KEEP_SPEED:
    if (stepper->current_speed == 0) {
      stepper->step_interval =
          stepper_sleep_interval(stepper, stepper->max_speed);
      stepper->current_speed = stepper->max_speed;
    }
    if (stepper->step_interval != 0) {
      if (stepper->htim->Instance->CNT - stepper->last_step_time >=
          stepper->step_interval) {
        stepper->last_step_time = stepper->htim->Instance->CNT;
        stepper_step(stepper, stepper->current_speed > 0 ? STEPPER_FORWARD : STEPPER_BACKWARD);
        return true;
      }
    }
    break;
  case STEPPER_MODE_FOLLOW_POSE:
    if (stepper->current == stepper->target) {
      // Reached target
      stepper->current_speed = 0;
      stepper->motion_plan.accel_interval = 0;
      stepper->step_interval = 0;
      return false;
    }
    if (stepper->motion_plan.phase == WAITING) {
      stepper_create_movement_plan(stepper);
      stepper->current_speed = stepper->target > stepper->current ? 1 : -1;
      stepper->motion_plan.phase = ACCELERATING;
      stepper->motion_plan.start_distance = stepper->current;
    }
    switch (stepper->motion_plan.phase) {
    case ACCELERATING:
      stepper_apply_accel(stepper);
      if (stepper->htim->Instance->CNT - stepper->last_step_time >=
          stepper->step_interval) {
        stepper_step(stepper, stepper->target > stepper->current
                                  ? STEPPER_FORWARD
                                  : STEPPER_BACKWARD);
        stepper->last_step_time = stepper->htim->Instance->CNT;
      }
      if (abs(stepper->current - stepper->motion_plan.start_distance) >= stepper->motion_plan.accel_distance) {
        stepper->motion_plan.start_distance = stepper->current;
        if (stepper->motion_plan.cruise_distance == 0) {
          stepper->motion_plan.phase = DECELERATING;
        } else {
          stepper->motion_plan.phase = CRUISING;
        }
      }
      return true;
    case CRUISING:
      if (stepper->htim->Instance->CNT - stepper->last_step_time >=
          stepper->step_interval) {
        stepper_step(stepper, stepper->target > stepper->current
                                  ? STEPPER_FORWARD
                                  : STEPPER_BACKWARD);
        stepper->last_step_time = stepper->htim->Instance->CNT;
      }
      if (abs(stepper->current - stepper->motion_plan.start_distance) >= stepper->motion_plan.cruise_distance) {
        stepper->motion_plan.phase = DECELERATING;
        stepper->motion_plan.start_distance = stepper->current;
      }
      return true;
    case DECELERATING:
      stepper_apply_accel(stepper);
      if (stepper->htim->Instance->CNT - stepper->last_step_time >=
          stepper->step_interval) {
        stepper_step(stepper, stepper->target > stepper->current
                                  ? STEPPER_FORWARD
                                  : STEPPER_BACKWARD);
        stepper->last_step_time = stepper->htim->Instance->CNT;
      }
      if (abs(stepper->current - stepper->motion_plan.start_distance) >= stepper->motion_plan.accel_distance) {
        stepper->motion_plan.phase = WAITING;
      }
      return true;
    case WAITING:
      if (stepper->target != stepper->current) {
        stepper_create_movement_plan(stepper);
        stepper->motion_plan.phase = ACCELERATING;
      }
      break;
    break;
    }
  }
  return false;
}

bool stepper_get_state(Stepper *stepper) {
  switch (stepper->mode) {
    case STEPPER_MODE_KEEP_SPEED:
      return stepper->current_speed != 0;
    case STEPPER_MODE_FOLLOW_POSE:
      return stepper->current != stepper->target;
  }
}

uint32_t stepper_step_interval(Stepper *stepper){
  return stepper->step_interval/stepper->timer_frequency;
}