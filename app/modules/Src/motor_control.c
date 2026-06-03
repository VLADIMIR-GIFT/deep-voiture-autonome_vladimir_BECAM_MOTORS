/**
 * @file  motor_control.c
 * @author Jean-Vladimir HOUETO
 * @date  2025
 * @brief Pilotage differentiel 4 moteurs DC via BD6221 + servo TIM1_CH3N
 *
 * Brochage reel (cablage confirme) :
 *   MOT0 gauche-avant  : PB4 Fin = TIM3_CH1(remap) / PB0 Rin = TIM3_CH3
 *   MOT1 gauche-arriere: PA12 Fin = TIM4_CH2        / PB6 Rin = TIM4_CH1(remap)
 *   MOT2 droit-avant   : PA11 Fin = TIM1_CH4 (50Hz) / PB5 Rin = GPIO LOW fixe
 *   MOT3 droit-arriere : PA1  Fin = TIM2_CH2         / PA0 Rin = TIM2_CH1
 *   Servo              : PF0       = TIM1_CH3N (50Hz)
 *
 *   PA12 sur TIM4_CH2 (AF10, remap=false) — PAS TIM1_CH2N — evite l'inversion
 *   complementaire qui causait la rotation permanente de MOT1.
 *   TIMER1 a 50 Hz : partage servo + MOT2 (PA11 fonctionne a 50 Hz).
 *   PB5 (MOT2 Rin) fixe a LOW via GPIO : la navigation ne recule jamais.
 */
#include "motor_control.h"
#include "stm32g4_timer.h"
#include "stm32g4_gpio.h"

#ifndef SERVO_PERIOD_US
#define SERVO_PERIOD_US     20000u
#endif
#define MOTOR_PERIOD_US     50u

/* Soft-start : 6 paliers x 8 ms = ~50 ms pour atteindre la vitesse cible.
   Réduit le pic de courant au démarrage et évite les chutes de tension. */
#define RAMP_STEPS    6
#define RAMP_STEP_MS  8

static mc_action_e current_action = MC_STOP;

static void set_left(int16_t duty)
{
    if (duty >= 0) {
        BSP_TIMER_set_duty(TIMER3_ID, TIM_CHANNEL_3, 0);
        BSP_TIMER_set_duty(TIMER3_ID, TIM_CHANNEL_1, (uint16_t)duty);
        BSP_TIMER_set_duty(TIMER4_ID, TIM_CHANNEL_1, 0);
        BSP_TIMER_set_duty(TIMER4_ID, TIM_CHANNEL_2, (uint16_t)duty);
    } else {
        duty = -duty;
        BSP_TIMER_set_duty(TIMER3_ID, TIM_CHANNEL_1, 0);
        BSP_TIMER_set_duty(TIMER3_ID, TIM_CHANNEL_3, (uint16_t)duty);
        BSP_TIMER_set_duty(TIMER4_ID, TIM_CHANNEL_2, 0);
        BSP_TIMER_set_duty(TIMER4_ID, TIM_CHANNEL_1, (uint16_t)duty);
    }
}

static void set_right(int16_t duty)
{
    if (duty >= 0) {
        BSP_TIMER_set_duty(TIMER1_ID, TIM_CHANNEL_4, (uint16_t)duty);
        BSP_TIMER_set_duty(TIMER2_ID, TIM_CHANNEL_1, 0);
        BSP_TIMER_set_duty(TIMER2_ID, TIM_CHANNEL_2, (uint16_t)duty);
    } else {
        duty = -duty;
        BSP_TIMER_set_duty(TIMER1_ID, TIM_CHANNEL_4, 0);
        BSP_TIMER_set_duty(TIMER2_ID, TIM_CHANNEL_2, 0);
        BSP_TIMER_set_duty(TIMER2_ID, TIM_CHANNEL_1, (uint16_t)duty);
    }
}

static void ramp_motors(int16_t left_target, int16_t right_target)
{
    for(int16_t i = 1; i <= RAMP_STEPS; i++)
    {
        set_left((int16_t)((left_target  * i) / RAMP_STEPS));
        set_right((int16_t)((right_target * i) / RAMP_STEPS));
        HAL_Delay(RAMP_STEP_MS);
    }
}

void MC_init(void)
{
    BSP_TIMER_run_us(TIMER3_ID, MOTOR_PERIOD_US, false);
    BSP_TIMER_enable_PWM(TIMER3_ID, TIM_CHANNEL_1, 0, true,  false);
    BSP_TIMER_enable_PWM(TIMER3_ID, TIM_CHANNEL_3, 0, false, false);

    BSP_TIMER_run_us(TIMER4_ID, MOTOR_PERIOD_US, false);
    BSP_TIMER_enable_PWM(TIMER4_ID, TIM_CHANNEL_2, 0, false, false);
    BSP_TIMER_enable_PWM(TIMER4_ID, TIM_CHANNEL_1, 0, true,  false);

    BSP_TIMER_run_us(TIMER2_ID, MOTOR_PERIOD_US, false);
    BSP_TIMER_enable_PWM(TIMER2_ID, TIM_CHANNEL_2, 0, false, false);
    BSP_TIMER_enable_PWM(TIMER2_ID, TIM_CHANNEL_1, 0, false, false);

    BSP_TIMER_run_us(TIMER1_ID, SERVO_PERIOD_US, false);
    BSP_TIMER_enable_PWM(TIMER1_ID, TIM_CHANNEL_4, 0, false, false);
    BSP_TIMER_enable_PWM(TIMER1_ID, TIM_CHANNEL_3, 0, false, true);

    BSP_GPIO_pin_config(GPIOB, GPIO_PIN_5,
                        GPIO_MODE_OUTPUT_PP, GPIO_NOPULL,
                        GPIO_SPEED_FREQ_LOW, GPIO_NO_AF);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);

    MC_stop();
}

void MC_stop(void)
{
    set_left(0);
    set_right(0);
    current_action = MC_STOP;
}

void MC_forward(int16_t s)
{
    ramp_motors(s, s);
    current_action = MC_FORWARD;
}

void MC_backward(int16_t s)
{
    ramp_motors(-s, -s);
    current_action = MC_BACKWARD;
}

void MC_turn_left(int16_t s)
{
    set_left(s / 3);
    set_right(s);
    current_action = MC_TURN_LEFT;
}

void MC_turn_right(int16_t s)
{
    set_left(s);
    set_right(s / 3);
    current_action = MC_TURN_RIGHT;
}

void MC_pivot_left(int16_t s)
{
    ramp_motors(-s, s);
    current_action = MC_PIVOT_LEFT;
}

void MC_pivot_right(int16_t s)
{
    ramp_motors(s, -s);
    current_action = MC_PIVOT_RIGHT;
}

void MC_execute_direction(direction_e dir, direction_e current_heading)
{
    if (dir == DIR_NONE) { MC_stop(); return; }

    int8_t turn = (int8_t)dir - (int8_t)current_heading;
    if (turn < -2) turn += 4;
    if (turn > 2)  turn -= 4;

    switch (turn) {
        case 0:
            MC_forward(MOTOR_SPEED_CRUISE);
            break;
        case 1: case -3:
            MC_pivot_right(MOTOR_SPEED_TURN);
            HAL_Delay(400);
            MC_forward(MOTOR_SPEED_CRUISE);
            break;
        case -1: case 3:
            MC_pivot_left(MOTOR_SPEED_TURN);
            HAL_Delay(400);
            MC_forward(MOTOR_SPEED_CRUISE);
            break;
        case 2: case -2:
            MC_pivot_right(MOTOR_SPEED_TURN);
            HAL_Delay(800);
            MC_forward(MOTOR_SPEED_CRUISE);
            break;
        default:
            MC_forward(MOTOR_SPEED_CRUISE);
            break;
    }
}

mc_action_e MC_get_action(void) { return current_action; }
