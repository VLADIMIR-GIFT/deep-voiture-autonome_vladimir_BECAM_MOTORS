/**
 * @file  bluetooth_cmd.h
 * @author Jean-Vladimir HOUETO
 * @date  2025
 * @brief Communication Bluetooth via HC-05 sur UART1.
 *        Permet de recevoir des commandes et envoyer le statut.
 */
#ifndef BLUETOOTH_CMD_H_
#define BLUETOOTH_CMD_H_

#include "config.h"
#include "navigation.h"
#include <stdint.h>
#include <stdbool.h>

typedef enum {
	BT_CMD_NONE = 0,
	BT_CMD_GO_A,		/* Aller a la destination A */
	BT_CMD_GO_B,
	BT_CMD_GO_C,
	BT_CMD_GO_D,
	BT_CMD_GO_E,
	BT_CMD_STOP,		/* Arret d'urgence */
	BT_CMD_PARK,		/* Stationner */
	BT_CMD_STATUS,		/* Demander le statut */
	BT_CMD_MAP			/* Envoyer la carte en ASCII */
} bt_cmd_e;

void BT_init(void);
bt_cmd_e BT_get_command(void);
void BT_send_status(point_t pos, direction_e heading, const char *state);
void BT_send_map(void);
void BT_send_string(const char *str);

#endif
