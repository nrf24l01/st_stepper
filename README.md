# Steppers for STM32
---
## Install
1. Clone repo to `Libs/` folder of your project
```bash
cd Libs
git clone https://github.com/nrf24l01/st_stepper
```
2. Configure CMAKE to include `Libs/stepper/` folder in your include paths, and source `stepper.c` file in your build
```cmake
target_sources(${CMAKE_PROJECT_NAME} PRIVATE Libs/stepper/stepper.c)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE Libs/stepper)
```
3. Ensure that `stm32f4xx_hal.h` and `stm32f411xe.h` is accessible from your project
4. Include `stepper.h` in your code where you want to use stepper functions
---
## Docs
### Modes
- KEEP_SPEED - just rotate with given speed(`STEPPER_MODE_KEEP_SPEED`)
- FOLLOW_POSE - rotate to given position/angle with given speed and acceleration(`STEPPER_MODE_FOLLOW_POSE`)
### API
#### Create stepper object
**ATTENTION**
__steps_per_revolution__ - steps per one full revolution(360deg)
__htim__ - any timer, __timer_frequency__ - timer freq, in tics per us(MHz/1000000)

- 2 wire driver without enable pin
    ```c
    Stepper* stepper_create_2wire(uint16_t steps_per_revolution,
                                GPIO_TypeDef *step_pin_GPIOx, uint16_t step_pin_Pin,
                                GPIO_TypeDef *dir_pin_GPIOx, uint16_t dir_pin_Pin,
                                TIM_HandleTypeDef *htim, uint32_t timer_frequency);
    ```
- 2 wire driver with enable pin
    ```c
    Stepper* stepper_create_2wire_en(uint16_t steps_per_revolution,
                                     GPIO_TypeDef *step_pin_GPIOx, uint16_t step_pin_Pin,
                                     GPIO_TypeDef *dir_pin_GPIOx, uint16_t dir_pin_Pin,
                                     GPIO_TypeDef *enable_pin_GPIOx, uint16_t enable_pin_Pin,
                                     TIM_HandleTypeDef *htim, uint32_t timer_frequency, Stepper_EnMode en_mode);
    ```
    __enable_pin_GPIOx__, __enable_pin_Pin__ - GPIO port and pin for enable pin
    __en_mode__ - STEPPER_NORMAL_EN if stepper is locked when enable pin is HIGH, STEPPER_INVERTED_EN if stepper is locked when enable pin is LOW
- 4 wire driver without enable pin
    ```c
    Stepper* stepper_create_4wire(uint16_t steps_per_revolution,
                                  GPIO_TypeDef *pin1_GPIOx, uint16_t pin1_Pin,
                                  GPIO_TypeDef *pin2_GPIOx, uint16_t pin2_Pin,
                                  GPIO_TypeDef *pin3_GPIOx, uint16_t pin3_Pin,
                                  GPIO_TypeDef *pin4_GPIOx, uint16_t pin4_Pin,
                                  TIM_HandleTypeDef *htim, uint32_t timer_frequency);
    ```
- 4 wire driver with enable pin
    ```c
    Stepper* stepper_create_4wire_en(uint16_t steps_per_revolution,
                                     GPIO_TypeDef *pin1_GPIOx, uint16_t pin1_Pin,
                                     GPIO_TypeDef *pin2_GPIOx, uint16_t pin2_Pin,
                                     GPIO_TypeDef *pin3_GPIOx, uint16_t pin3_Pin,
                                     GPIO_TypeDef *pin4_GPIOx, uint16_t pin4_Pin,
                                     GPIO_TypeDef *enable_pin_GPIOx, uint16_t enable_pin_Pin,
                                     TIM_HandleTypeDef *htim, uint32_t timer_frequency, Stepper_EnMode en_mode);
    ```
    __enable_pin_GPIOx__, __enable_pin_Pin__ - GPIO port and pin for enable pin
    __en_mode__ - STEPPER_NORMAL_EN if stepper is locked when enable pin is HIGH, STEPPER_INVERTED_EN if stepper is locked when enable pin is LOW

#### Core functionality
- TICK
    *Main method, should be called as often as possible (e.g. in a timer interrupt)*
    ```c
    bool stepper_tick(Stepper *stepper);
    ```
    returns true if stepper is moving, false otherwise
- Get step interval
    *Can be used to know how often you need to call tick*
    ```c
    uint32_t stepper_get_step_interval(Stepper *stepper);
    ```
    returns step interval in microseconds
- Get stepper state
    ```c
    bool stepper_get_state(Stepper *stepper);
    ```
    returns true if stepper is moving, false otherwise

#### Stepper odometry functions
- Set current position
    ```c
    void stepper_set_position(Stepper *stepper, int32_t position);
    ```
    __position__ - new position in steps
- Set current angle
    ```c
    void stepper_set_angle(Stepper *stepper, float deg);
    ```
    __deg__ - new angle in degrees
- Get current position
    ```c
    int32_t stepper_get_position(Stepper *stepper);
    ```
    returns current position in steps
- Get current angle
    ```c
    float stepper_get_angle(Stepper *stepper);
    ```
    returns current angle in degrees

#### Stepper mode control functions
- Set stepper mode
    ```c
    void stepper_set_mode(Stepper *stepper, Stepper_Mode mode);
    ```
    __mode__ - new stepper mode, either `STEPPER_MODE_KEEP_SPEED` or `STEPPER_MODE_FOLLOW_POSE`

#### KEEP_SPEED mode functions
- Set speed
    ```c
    void stepper_set_speed(Stepper *stepper, uint32_t speed);
    ```
    __speed__ - speed in steps per second
- Set speed in degrees per second
    ```c
    void stepper_set_speed_deg(Stepper *stepper, float speed_deg);
    ```
    __speed_deg__ - speed in degrees per second
- Get speed
    ```c
    uint32_t stepper_get_speed(Stepper *stepper);
    ```
    returns speed in steps per second
- Get speed in degrees per second
    ```c
    float stepper_get_speed_deg(Stepper *stepper);
    ```
    returns speed in degrees per second

#### FOLLOW_POSE mode target functions
- Set target position
    ```c
    void stepper_set_target(Stepper *stepper, int32_t target, Stepper_MovementType mode);
    ```
    __target__ - target position in steps
    __mode__ - either `STEPPER_ABSOLUTE` for absolute positioning or `STEPPER_RELATIVE` for relative positioning
- Set target angle
    ```c
    void stepper_set_target_angle(Stepper *stepper, float target_deg, Stepper_MovementType mode);
    ```
    __target_deg__ - target angle in degrees
    __mode__ - either `STEPPER_ABSOLUTE` for absolute positioning or `STEPPER_RELATIVE` for relative positioning
- Get target position
    ```c
    int32_t stepper_get_target(Stepper *stepper);
    ```
    returns target position in steps
- Get target angle
    ```c
    float stepper_get_target_angle(Stepper *stepper);
    ```
    returns target angle in degrees

#### Stepper FOLLOW_POSE speed functions
- Set max speed
    ```c
    void stepper_set_max_speed(Stepper *stepper, uint32_t max_speed);
    ```
    __max_speed__ - max speed in steps per second
- Set max speed in degrees per second
    ```c
    void stepper_set_max_speed_deg(Stepper *stepper, float max_speed_deg);
    ```
    __max_speed_deg__ - max speed in degrees per second
- Set acceleration
    ```c
    void stepper_set_acceleration(Stepper *stepper, uint32_t acceleration);
    ```
    __acceleration__ - acceleration in steps per second squared
- Set acceleration in degrees per second squared
    ```c
    void stepper_set_acceleration_deg(Stepper *stepper, float acceleration_deg);
    ```
    __acceleration_deg__ - acceleration in degrees per second squared

#### Stepper power functions
- Enable stepper
    ```c
    void stepper_enable(Stepper *stepper);
    ```
- Disable stepper
    ```c
    void stepper_disable(Stepper *stepper);
    ```
- Auto power management
    ```c
    void stepper_auto_power(Stepper *stepper, bool enable);
    ```
    __enable__ - true to enable auto power management, false to disable

#### Stepper stop functions
- Stop stepper
    *Smooth stop for stepper*
    ```c
    void stepper_stop(Stepper *stepper);
    ```
- Emergency stop stepper
    *Immediate stop for stepper*
    ```c
    void stepper_immediate_stop(Stepper *stepper);
    ```
- Stepper reset
    *Immediate stop and reset current to 0 for stepper*
    ```c
    void stepper_reset(Stepper *stepper);
    ```