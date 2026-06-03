/**
 *******************************************************************************
 * @file  main.c
 * @author Jean-Vladimir HOUETO - ESEO 2025
 * @brief Voiture Autonome Navigation A* - Enseignant : Gorka BIROT
 *******************************************************************************
 */

#include "config.h"
#include "stm32g4_sys.h"
#include "stm32g4_systick.h"
#include "stm32g4_gpio.h"
#include "stm32g4_uart.h"
#include "stm32g4_utils.h"

#include "navigation.h"
#include "obstacle_avoidance.h"
#include "motor_control.h"
#include "display_map.h"
#include "bluetooth_cmd.h"
#include "params.h"

#include <stdio.h>
#include <string.h>
#include <stdint.h>

/* ============================================================ */
#define AT_CMD_SIZE 16
static uint8_t tab[AT_CMD_SIZE];

#define BLINK_DELAY 100

typedef enum {
	STATE_INIT = 0, STATE_IDLE, STATE_PATH_COMPUTE, STATE_NAVIGATE,
	STATE_OBSTACLE_SCAN, STATE_OBSTACLE_AVOID,
	STATE_PARKING, STATE_ARRIVED, STATE_EMERGENCY_STOP
} main_state_e;

static main_state_e state = STATE_INIT;
static path_t current_path;
static direction_e car_heading = DIR_NORTH;
static point_t car_start = {0, 0};
static uint8_t target_dest = 0;
static uint32_t navigate_tick = 0;
static params_t g_params;

/* ============================================================ */
void write_LED(bool b)
{
	HAL_GPIO_WritePin(LED_GREEN_GPIO, LED_GREEN_PIN, b);
}

bool char_received(uart_id_t uart_id)
{
	if (BSP_UART_data_ready(uart_id))
	{
		BSP_UART_get_next_byte(uart_id);
		return true;
	}
	else
		return false;
}

void heartbeat(void)
{
	while (!char_received(UART2_ID))
	{
		write_LED(true);
		HAL_Delay(50);
		write_LED(false);
		HAL_Delay(1500);
	}
}

static void led_toggle(void)
{
	HAL_GPIO_TogglePin(LED_GREEN_GPIO, LED_GREEN_PIN);
}

/* ============================================================
 * Evitement d'obstacle avec balayage servo
 * ============================================================ */
static bool check_and_avoid_obstacle(void)
{
	uint16_t front = OA_measure_front();

	if (front == 0 || front >= OBSTACLE_THRESHOLD_MM)
		return false;

	printf("[!] OBSTACLE a %d mm!\n", front);
	MC_stop();
	HAL_Delay(300);

	#if USE_ILI9341
	DISP_update_status("OBSTACLE! Scan...");
	#endif

	printf("[SCAN] Balayage servo...\n");
	OA_scan_process();
	scan_result_t scan = OA_get_scan_result();

	printf("[SCAN] Meilleur angle: %d deg, distance: %d mm\n",
	       scan.best_angle, scan.best_distance);

	#if USE_ILI9341
	DISP_draw_scan_result(scan);
	#endif

	if (scan.best_distance < OBSTACLE_THRESHOLD_MM)
	{
		printf("[AVOID] Bloque! Demi-tour\n");
		MC_backward(MOTOR_SPEED_SLOW);
		HAL_Delay(600);
		MC_stop();
		HAL_Delay(100);
		MC_pivot_right(MOTOR_SPEED_TURN);
		HAL_Delay(800);
		MC_stop();
		HAL_Delay(100);
	}
	else if (scan.best_angle < -15)
	{
		printf("[AVOID] Passage a gauche (%d deg)\n", scan.best_angle);
		MC_backward(MOTOR_SPEED_SLOW);
		HAL_Delay(300);
		MC_stop();
		HAL_Delay(100);
		int16_t pivot_time = (int16_t)((-scan.best_angle) * 5);
		if (pivot_time < 200) pivot_time = 200;
		if (pivot_time > 800) pivot_time = 800;
		MC_pivot_left(MOTOR_SPEED_TURN);
		HAL_Delay((uint32_t)pivot_time);
		MC_stop();
		HAL_Delay(100);
		MC_forward(MOTOR_SPEED_CRUISE);
		HAL_Delay(500);
	}
	else if (scan.best_angle > 15)
	{
		printf("[AVOID] Passage a droite (%d deg)\n", scan.best_angle);
		MC_backward(MOTOR_SPEED_SLOW);
		HAL_Delay(300);
		MC_stop();
		HAL_Delay(100);
		int16_t pivot_time = (int16_t)(scan.best_angle * 5);
		if (pivot_time < 200) pivot_time = 200;
		if (pivot_time > 800) pivot_time = 800;
		MC_pivot_right(MOTOR_SPEED_TURN);
		HAL_Delay((uint32_t)pivot_time);
		MC_stop();
		HAL_Delay(100);
		MC_forward(MOTOR_SPEED_CRUISE);
		HAL_Delay(500);
	}
	else
	{
		printf("[AVOID] Passage devant, obstacle lateral\n");
		MC_forward(MOTOR_SPEED_SLOW);
		HAL_Delay(400);
	}

	#if USE_ILI9341
	char msg[30];
	snprintf(msg, sizeof(msg), "Evite -> %d deg", scan.best_angle);
	DISP_update_status(msg);
	#endif

	printf("[AVOID] Obstacle contourne\n");
	return true;
}

/* ============================================================ */
static void process_bluetooth_command(void)
{
	bt_cmd_e cmd = BT_get_command();
	if (cmd == BT_CMD_NONE) return;

	switch (cmd)
	{
		case BT_CMD_GO_A: case BT_CMD_GO_B: case BT_CMD_GO_C:
		case BT_CMD_GO_D: case BT_CMD_GO_E:
			if (state == STATE_IDLE || state == STATE_ARRIVED || state == STATE_EMERGENCY_STOP)
			{
				target_dest = (uint8_t)(cmd - BT_CMD_GO_A);
				state = STATE_PATH_COMPUTE;
			}
			break;
		case BT_CMD_STOP:
			MC_stop();
			state = STATE_EMERGENCY_STOP;
			#if USE_ILI9341
			DISP_update_status("!! ARRET URGENCE !!");
			#endif
			break;
		case BT_CMD_PARK:
			if (state == STATE_IDLE) state = STATE_PARKING;
			break;
		case BT_CMD_STATUS:
		{
			point_t pos = car_start;
			if (state == STATE_NAVIGATE)
				pos = NAV_get_current_position(&current_path);
			BT_send_status(pos, car_heading, "OK");
			break;
		}
		case BT_CMD_MAP:
			BT_send_map();
			break;
		default: break;
	}
}

static void refresh_display(const char *status_msg)
{
	#if USE_ILI9341
	point_t pos = NAV_get_current_position(&current_path);
	uint8_t nb_dest;
	const point_t *dests = NAV_get_destinations(&nb_dest);
	DISP_draw_map();
	DISP_draw_path(&current_path);
	for (uint8_t i = 0; i < nb_dest; i++)
		DISP_draw_destination(dests[i], i);
	DISP_draw_car(pos, car_heading);
	DISP_update_status(status_msg);
	#else
	(void)status_msg;
	#endif
}

/* ============================================================
 * MAIN
 * ============================================================ */
int main(void)
{
	HAL_Init();
	BSP_GPIO_enable();

	BSP_UART_init(UART2_ID, 115200);
	BSP_SYS_set_std_usart(UART2_ID, UART2_ID, UART2_ID);

	PARAMS_load(&g_params);

	BSP_GPIO_pin_config(LED_GREEN_GPIO, LED_GREEN_PIN,
	                    GPIO_MODE_OUTPUT_PP, GPIO_NOPULL,
	                    GPIO_SPEED_FREQ_HIGH, GPIO_NO_AF);

	printf("\n========================================\n");
	printf("  DEEP - Voiture Autonome Navigation A*\n");
	printf("  Jean-Vladimir HOUETO - ESEO 2025\n");
	printf("========================================\n\n");

	/* --- Moteurs --- */
	printf("[INIT] Moteurs...\n");
	MC_init();
	printf("  -> OK\n");

	/* --- Capteur + Servo --- */
	printf("[INIT] HC-SR04 + Servo...\n");
	OA_init();
	printf("  -> OK\n");

	/* --- Bluetooth HC-05 (9600 baud) --- */
	printf("[INIT] Bluetooth HC-05...\n");
	BT_init();
	sprintf((char*)tab, "AT+NAME?\r\n");
	BSP_UART_puts(UART1_ID, tab, 0);
	HAL_Delay(500);
	printf("  -> OK\n");

	/* --- Ecran TFT --- */
	#if USE_ILI9341
	printf("[INIT] Ecran TFT...\n");
	DISP_init();
	printf("  -> OK\n");
	#endif

	/* --- Navigation A* --- */
	printf("[INIT] Navigation A*...\n");
	NAV_init();
	NAV_load_default_map();
	printf("  -> OK (carte %dx%d, %d destinations)\n",
	       MAP_WIDTH, MAP_HEIGHT, NUM_DESTINATIONS);

	#if USE_ILI9341
	DISP_clear();
	DISP_draw_map();
	{
		uint8_t nb;
		const point_t *dests = NAV_get_destinations(&nb);
		for (uint8_t i = 0; i < nb; i++)
			DISP_draw_destination(dests[i], i);
	}
	DISP_update_status("Pret - Envoyez A-E");
	#endif

	printf("\n[PRET] Commandes Bluetooth: A B C D E S P ? M\n\n");

	state = STATE_IDLE;

	/* ============================================================ */
	while (1)
	{
		process_bluetooth_command();

		switch (state)
		{
			case STATE_IDLE:
			{
				static uint32_t idle_tick = 0;
				if (HAL_GetTick() - idle_tick > 1000)
				{
					led_toggle();
					idle_tick = HAL_GetTick();
				}
				break;
			}

			case STATE_PATH_COMPUTE:
			{
				uint8_t nb_dest;
				const point_t *dests = NAV_get_destinations(&nb_dest);

				if (target_dest >= nb_dest)
				{
					printf("[ERR] Destination invalide\n");
					state = STATE_IDLE;
					break;
				}

				NAV_load_default_map();
				point_t goal = dests[target_dest];
				printf("[A*] (%d,%d) -> Dest %c (%d,%d)\n",
				       car_start.x, car_start.y, 'A' + target_dest,
				       goal.x, goal.y);

				if (NAV_compute_path(car_start, goal, &current_path))
				{
					char msg[40];
					snprintf(msg, sizeof(msg), "Dest %c : %d pas",
					         'A' + target_dest, current_path.length);
					printf("[A*] Chemin: %d pas\n", current_path.length);

					#if USE_ILI9341
					DISP_clear();
					refresh_display(msg);
					#endif

					navigate_tick = HAL_GetTick();
					state = STATE_NAVIGATE;
				}
				else
				{
					printf("[A*] Aucun chemin!\n");
					#if USE_ILI9341
					DISP_update_status("PAS DE CHEMIN");
					#endif
					state = STATE_IDLE;
				}
				break;
			}

			case STATE_NAVIGATE:
			{
				if (NAV_destination_reached(&current_path))
				{
					MC_stop();
					state = STATE_ARRIVED;
					break;
				}

				if (check_and_avoid_obstacle())
				{
					navigate_tick = HAL_GetTick();
					break;
				}

				uint32_t now = HAL_GetTick();
				if (now - navigate_tick >= g_params.cell_travel_ms)
				{
					direction_e next_dir = NAV_get_next_direction(&current_path);
					MC_execute_direction(next_dir, car_heading);
					if (next_dir != DIR_NONE)
						car_heading = next_dir;

					NAV_advance(&current_path);
					point_t pos = NAV_get_current_position(&current_path);

					printf("[NAV] (%d,%d) dir=%d step=%d/%d\n",
					       pos.x, pos.y, car_heading,
					       current_path.current_index, current_path.length);

					#if USE_ILI9341
					char status[32];
					snprintf(status, sizeof(status), "Nav %d/%d -> %c",
					         current_path.current_index,
					         current_path.length, 'A' + target_dest);
					refresh_display(status);
					#endif

					navigate_tick = now;
					led_toggle();
				}
				break;
			}

			case STATE_PARKING:
			{
				printf("[PARK] Stationnement...\n");
				#if USE_ILI9341
				DISP_update_status("Stationnement...");
				#endif

				MC_forward(MOTOR_SPEED_SLOW);
				HAL_Delay(500);
				MC_pivot_right(MOTOR_SPEED_SLOW);
				HAL_Delay(600);
				MC_backward(MOTOR_SPEED_SLOW);
				HAL_Delay(800);
				MC_stop();

				#if USE_ILI9341
				DISP_update_status("Gare !");
				#endif
				state = STATE_IDLE;
				break;
			}

			case STATE_ARRIVED:
			{
				MC_stop();
				printf("[OK] Destination %c atteinte !\n", 'A' + target_dest);

				#if USE_ILI9341
				DISP_show_arrived(target_dest);
				#endif

				car_start = NAV_get_current_position(&current_path);
				state = STATE_IDLE;
				break;
			}

			case STATE_EMERGENCY_STOP:
			{
				MC_stop();
				static uint32_t stop_tick = 0;
				if (HAL_GetTick() - stop_tick > 200)
				{
					led_toggle();
					stop_tick = HAL_GetTick();
				}
				break;
			}

			default:
				state = STATE_IDLE;
				break;
		}

		HAL_Delay(10);
	}
}
