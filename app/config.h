/**
 * @file  config.h
 * @author Jean-Vladimir HOUETO
 * @date  2025
 * @brief Configuration projet DEEP - Voiture Autonome
 */
#ifndef CONFIG_H_
#define CONFIG_H_

#include "stm32g4xx_hal.h"

#define LED_GREEN_PIN       GPIO_PIN_8
#define LED_GREEN_GPIO      GPIOB

#define UART2_ON_PA3_PA2
#define UART1_ON_PA10_PA9

#define USE_BSP_TIMER       1
#define USE_BSP_EXTIT       1
#define USE_RTC             0
#define USE_ADC             0
#define USE_DAC             0

/* Afficheurs */
#define USE_ILI9341         1
#if USE_ILI9341
    #define USE_XPT2046     0
    #define USE_FONT7x10    1
    #define USE_FONT11x18   1
    #define USE_FONT16x26   0
#endif
#define USE_EPAPER          0
#define USE_WS2812          0

/* Capteurs */
#define USE_MPU6050         0
#define USE_APDS9960        0
#define USE_BMP180          0
#define USE_BH1750FVI       0
#define USE_DHT11           0
#define USE_DS18B20         0
#define USE_YX6300          0
#define USE_MATRIX_KEYBOARD 0
#define USE_HCSR04          1
#define USE_GPS             0
#define USE_LD19            0
#define USE_NFC03A1         0
#define USE_VL53L0          0

/* Expanders */
#define USE_MCP23017        0
#define USE_MCP23S17        0
#define USE_SD_CARD         0

/* Actionneurs */
#define USE_MOTOR_DC        0

/* Auto I2C/SPI */
#if USE_MLX90614 || USE_MPU6050 || USE_APDS9960 || USE_BH1750FVI || USE_BMP180 || USE_MCP23017 || USE_VL53L0
    #define USE_I2C         1
#else
    #ifndef USE_I2C
        #define USE_I2C     0
    #endif
#endif
#define I2C_TIMEOUT         5

#if USE_ILI9341 || USE_SD_CARD || USE_MCP23S17 || USE_EPAPER
    #define USE_SPI         1
#else
    #ifndef USE_SPI
        #define USE_SPI     0
    #endif
#endif

#define USE_TESTBOARD       0

/* ============================================================
 *  PARAMETRES PROJET VOITURE AUTONOME
 * ============================================================ */

/* HC-SR04 utilise TIMER6 (compteur libre). TIMER1 = servo + MOT2. */
#define HCSR04_TIMER        TIMER6_ID

/* HC-SR04 (broches confirmees par M. Poiraud) */
#define HCSR04_TRIG_GPIO    GPIOA
#define HCSR04_TRIG_PIN     GPIO_PIN_15
#define HCSR04_ECHO_GPIO    GPIOB
#define HCSR04_ECHO_PIN     GPIO_PIN_7

/* Servo sur PF0 (T1CH3N) */
#define SERVO_GPIO          GPIOF
#define SERVO_PIN           GPIO_PIN_0
#define SERVO_TIMER_ID      TIMER1_ID
#define SERVO_TIM_CHANNEL   TIM_CHANNEL_3
#define SERVO_PERIOD_US     20000
#define SERVO_MIN_US        500
#define SERVO_CENTER_US     1500
#define SERVO_MAX_US        2500

/* Navigation */
#define MAP_WIDTH           10
#define MAP_HEIGHT          10
#define NUM_DESTINATIONS    5

/* Obstacle avoidance */
#define OBSTACLE_THRESHOLD_MM   200
#define SCAN_ANGLES         7
#define SCAN_RANGE_DEG      140

/* Moteurs */
#define MOTOR_SPEED_CRUISE  800
#define MOTOR_SPEED_SLOW    500
#define MOTOR_SPEED_TURN    600

/* Bluetooth */
#define BT_BAUDRATE         115200

#endif /* CONFIG_H_ */
