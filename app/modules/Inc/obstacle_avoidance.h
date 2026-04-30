/**
 * @file  obstacle_avoidance.h
 * @author Jean-Vladimir HOUETO
 * @date  2025
 * @brief Balayage servo + HC-SR04 pour evitement d'obstacles
 */
#ifndef OBSTACLE_AVOIDANCE_H_
#define OBSTACLE_AVOIDANCE_H_

#include "config.h"
#include <stdint.h>
#include <stdbool.h>

typedef struct {
	int8_t angle;
	uint16_t distance;
} scan_point_t;

typedef struct {
	scan_point_t points[SCAN_ANGLES];
	uint8_t count;
	int8_t best_angle;
	uint16_t best_distance;
	bool obstacle_detected;
} scan_result_t;

typedef enum {
	OA_IDLE, OA_SCANNING, OA_SCAN_COMPLETE, OA_AVOIDING, OA_CLEAR
} oa_state_e;

void OA_init(void);
bool OA_scan_process(void);
scan_result_t OA_get_scan_result(void);
uint16_t OA_measure_front(void);
bool OA_obstacle_ahead(void);
oa_state_e OA_get_state(void);
void OA_set_servo_angle(int8_t angle_deg);
void OA_center_servo(void);

#endif
