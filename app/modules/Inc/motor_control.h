/**
 * @file  motor_control.h
 * @author Jean-Vladimir HOUETO
 * @date  2025
 * @brief Pilotage differentiel de 4 moteurs DC (2 gauche + 2 droite)
 */
#ifndef MOTOR_CONTROL_H_
#define MOTOR_CONTROL_H_

#include "config.h"
#include "navigation.h"
#include <stdint.h>
#include <stdbool.h>

typedef enum {
	MC_STOP, MC_FORWARD, MC_BACKWARD, MC_TURN_LEFT, MC_TURN_RIGHT,
	MC_PIVOT_LEFT, MC_PIVOT_RIGHT, MC_PARK
} mc_action_e;

void MC_init(void);
void MC_stop(void);
void MC_forward(int16_t speed);
void MC_backward(int16_t speed);
void MC_turn_left(int16_t speed);
void MC_turn_right(int16_t speed);
void MC_pivot_left(int16_t speed);
void MC_pivot_right(int16_t speed);
void MC_execute_direction(direction_e dir, direction_e current_heading);
mc_action_e MC_get_action(void);

#endif
