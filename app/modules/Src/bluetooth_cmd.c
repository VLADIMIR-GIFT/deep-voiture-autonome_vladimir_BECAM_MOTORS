/**
 * @file  bluetooth_cmd.c
 * @author Jean-Vladimir HOUETO
 * @date  2025
 * @brief Protocole simple sur UART1 via HC-05.
 *        Commandes texte : 'A'-'E' = destination, 'S' = stop, 'P' = park, '?' = status, 'M' = map
 */
#include "bluetooth_cmd.h"
#include "stm32g4_uart.h"
#include <stdio.h>
#include <string.h>

static const char *dir_names[] = {"N", "E", "S", "W", "?"};

void BT_init(void)
{
	BSP_UART_init(UART1_ID, BT_BAUDRATE);
}

bt_cmd_e BT_get_command(void)
{
	uint8_t c = 0;

	/* Ecouter sur UART1 (Bluetooth) */
	if(BSP_UART_data_ready(UART1_ID))
		c = BSP_UART_getc(UART1_ID);
	/* Ecouter aussi sur UART2 (terminal USB debug) */
	else if(BSP_UART_data_ready(UART2_ID))
		c = BSP_UART_getc(UART2_ID);

	if(c == 0)
		return BT_CMD_NONE;

	switch(c)
	{
		case 'A': case 'a': return BT_CMD_GO_A;
		case 'B': case 'b': return BT_CMD_GO_B;
		case 'C': case 'c': return BT_CMD_GO_C;
		case 'D': case 'd': return BT_CMD_GO_D;
		case 'E': case 'e': return BT_CMD_GO_E;
		case 'S': case 's': return BT_CMD_STOP;
		case 'P': case 'p': return BT_CMD_PARK;
		case '?':           return BT_CMD_STATUS;
		case 'M': case 'm': return BT_CMD_MAP;
		default:            return BT_CMD_NONE;
	}
}

void BT_send_status(point_t pos, direction_e heading, const char *state)
{
	char buf[64];
	snprintf(buf, sizeof(buf), "POS:%d,%d DIR:%s %s\r\n",
	         pos.x, pos.y, dir_names[heading], state);
	BT_send_string(buf);
}

void BT_send_map(void)
{
	char line[MAP_WIDTH + 4];
	BT_send_string("--- MAP ---\r\n");
	for(uint8_t y = 0; y < MAP_HEIGHT; y++)
	{
		for(uint8_t x = 0; x < MAP_WIDTH; x++)
		{
			cell_type_e c = NAV_get_cell(x, y);
			switch(c)
			{
				case CELL_FREE:			line[x] = '.'; break;
				case CELL_WALL:			line[x] = '#'; break;
				case CELL_PARKING:		line[x] = 'P'; break;
				case CELL_DESTINATION:	line[x] = 'D'; break;
				case CELL_PATH:			line[x] = '*'; break;
				case CELL_OBSTACLE:		line[x] = 'X'; break;
				default:				line[x] = ' '; break;
			}
		}
		line[MAP_WIDTH] = '\r';
		line[MAP_WIDTH+1] = '\n';
		line[MAP_WIDTH+2] = '\0';
		BT_send_string(line);
	}
	BT_send_string("-----------\r\n");
}

void BT_send_string(const char *str)
{
	while(*str)
	{
		BSP_UART_putc(UART1_ID, *str++);
	}
}

