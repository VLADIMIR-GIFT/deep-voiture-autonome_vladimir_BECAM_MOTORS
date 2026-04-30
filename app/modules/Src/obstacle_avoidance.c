/**
 * @file  obstacle_avoidance.c
 * @author Jean-Vladimir HOUETO - ESEO 2025
 * @brief Evitement d'obstacles avec balayage servo + HC-SR04
 *
 * Le servo sur PF0 (TIM1_CH3N) fait tourner le HC-SR04 (PA15/PB7)
 * pour scanner l'environnement et trouver le meilleur passage.
 */
#include "obstacle_avoidance.h"
#include "HC-SR04/stm32g4_hcsr04.h"
#include "stm32g4_timer.h"
#include "stm32g4_gpio.h"
#include <string.h>
#include <stdio.h>

static oa_state_e oa_state = OA_IDLE;
static scan_result_t last_scan;
static uint8_t hcsr04_id_oa = 0;
static bool oa_initialized = false;

/* ============================================================
 * Servo : convertit un angle en largeur d'impulsion PWM
 * ============================================================ */
static void servo_set_angle(int8_t angle_deg)
{
	/* angle_deg : -90 a +90 -> pulse : SERVO_MIN_US a SERVO_MAX_US */
	int32_t pulse_us = SERVO_CENTER_US +
	    ((int32_t)angle_deg * (int32_t)(SERVO_MAX_US - SERVO_MIN_US)) / 180;
	if(pulse_us < (int32_t)SERVO_MIN_US) pulse_us = SERVO_MIN_US;
	if(pulse_us > (int32_t)SERVO_MAX_US) pulse_us = SERVO_MAX_US;

	/*
	 * PF0 = TIM1_CH3N (canal complementaire).  CH3N = inverse de CH3.
	 * BSP_TIMER_set_duty attend 0-1000 (0-100% de SERVO_PERIOD_US=20000us).
	 * duty_ch3n = pulse_us / 20  (ex: 1500us -> 75)
	 * duty_ch3  = 1000 - duty_ch3n  (inversion complementaire)
	 */
	uint16_t duty_ch3n = (uint16_t)(pulse_us / 20);
	uint16_t duty_ch3  = (uint16_t)(1000u - duty_ch3n);
	BSP_TIMER_set_duty(SERVO_TIMER_ID, SERVO_TIM_CHANNEL, duty_ch3);
}

/* ============================================================
 * Mesure une distance a l'angle courant
 * ============================================================ */
static uint16_t measure_distance(void)
{
	BSP_HCSR04_run_measure(hcsr04_id_oa);
	HAL_Delay(70);
	BSP_HCSR04_process_main();

	uint16_t dist = 0;
	if(BSP_HCSR04_get_value(hcsr04_id_oa, &dist) != HAL_OK)
		dist = 0;
	return dist;
}

/* ============================================================
 * Init
 * ============================================================ */
void OA_init(void)
{
	/* HC-SR04 : TRIG=PA15, ECHO=PB7 */
	BSP_HCSR04_add(&hcsr04_id_oa, HCSR04_TRIG_GPIO, HCSR04_TRIG_PIN,
	               HCSR04_ECHO_GPIO, HCSR04_ECHO_PIN);

	/* TIMER1 deja initialise par MC_init (50Hz, TIM1_CH4 + TIM1_CH3N) */
	OA_center_servo();
	oa_initialized = true;
	oa_state = OA_IDLE;
	memset(&last_scan, 0, sizeof(last_scan));

	printf("  OA init OK (servo PF0, HC-SR04 PA15/PB7)\n");
}

/* ============================================================
 * Scan complet : balaye 7 angles et retourne les distances
 * ============================================================ */
bool OA_scan_process(void)
{
	if(!oa_initialized) return true;

	/* 7 angles : -70, -47, -23, 0, +23, +47, +70 */
	static const int8_t angles[SCAN_ANGLES] = {-70, -47, -23, 0, 23, 47, 70};

	last_scan.count = 0;
	last_scan.best_distance = 0;
	last_scan.best_angle = 0;
	last_scan.obstacle_detected = false;

	for(uint8_t i = 0; i < SCAN_ANGLES; i++)
	{
		/* Positionner le servo */
		servo_set_angle(angles[i]);
		HAL_Delay(120);  /* Attendre stabilisation servo */

		/* Mesurer */
		uint16_t dist = measure_distance();

		last_scan.points[i].angle = angles[i];
		last_scan.points[i].distance = dist;
		last_scan.count++;

		printf("  Scan %d deg -> %d mm\n", angles[i], dist);

		/* Trouver le meilleur angle (plus grande distance) */
		if(dist > last_scan.best_distance)
		{
			last_scan.best_distance = dist;
			last_scan.best_angle = angles[i];
		}

		/* Detecter obstacles proches */
		if(dist > 0 && dist < OBSTACLE_THRESHOLD_MM)
			last_scan.obstacle_detected = true;
	}

	/* Recentrer le servo */
	OA_center_servo();

	oa_state = OA_SCAN_COMPLETE;
	return true;
}

scan_result_t OA_get_scan_result(void)
{
	return last_scan;
}

uint16_t OA_measure_front(void)
{
	if(!oa_initialized) return 9999;  /* Pas d'obstacle si pas init */

	OA_center_servo();
	HAL_Delay(80);
	return measure_distance();
}

bool OA_obstacle_ahead(void)
{
	uint16_t d = OA_measure_front();
	return (d > 0 && d < OBSTACLE_THRESHOLD_MM);
}

oa_state_e OA_get_state(void)
{
	return oa_state;
}

void OA_set_servo_angle(int8_t angle_deg)
{
	servo_set_angle(angle_deg);
}

void OA_center_servo(void)
{
	servo_set_angle(0);
}
