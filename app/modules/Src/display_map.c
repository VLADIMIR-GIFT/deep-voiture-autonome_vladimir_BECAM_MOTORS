/**
 * @file  display_map.c
 * @author Jean-Vladimir HOUETO
 * @date  2025
 * @brief Affichage sur ecran TFT ILI9341 240x320.
 *
 * La carte 10x10 est affichee en haut de l'ecran (200x200 pixels).
 * Chaque cellule fait 20x20 pixels.
 * La barre de statut est en bas (200-320).
 * La voiture est representee par un triangle colore.
 */
#include "display_map.h"

#if USE_ILI9341
#include "tft_ili9341/stm32g4_ili9341.h"
#include "tft_ili9341/stm32g4_fonts.h"
#include "tft_ili9341/stm32g4_fonts.h"
#include <stdio.h>
#include <string.h>

#define CELL_SIZE	20
#define MAP_OFFSET_X	20
#define MAP_OFFSET_Y	10
#define STATUS_Y	220

/* Couleurs */
#define COL_ROAD		ILI9341_COLOR_WHITE
#define COL_WALL		0x4208		/* Gris fonce */
#define COL_PARKING		ILI9341_COLOR_CYAN
#define COL_DEST		ILI9341_COLOR_YELLOW
#define COL_PATH		ILI9341_COLOR_GREEN
#define COL_OBSTACLE	ILI9341_COLOR_RED
#define COL_CAR			ILI9341_COLOR_BLUE2
#define COL_VISITED		0xBDF7		/* Gris clair */
#define COL_BG			ILI9341_COLOR_BLACK
#define COL_TEXT		ILI9341_COLOR_WHITE

static uint16_t cell_color(cell_type_e type)
{
	switch(type)
	{
		case CELL_FREE:			return COL_ROAD;
		case CELL_WALL:			return COL_WALL;
		case CELL_PARKING:		return COL_PARKING;
		case CELL_DESTINATION:	return COL_DEST;
		case CELL_START:		return COL_CAR;
		case CELL_PATH:			return COL_PATH;
		case CELL_VISITED:		return COL_VISITED;
		case CELL_OBSTACLE:		return COL_OBSTACLE;
		default:				return COL_ROAD;
	}
}

void DISP_init(void)
{
	ILI9341_Init();
	ILI9341_Rotate(ILI9341_Orientation_Portrait_1);
	ILI9341_Fill(COL_BG);
}

void DISP_draw_map(void)
{
	for(uint8_t y = 0; y < MAP_HEIGHT; y++)
	{
		for(uint8_t x = 0; x < MAP_WIDTH; x++)
		{
			uint16_t px = MAP_OFFSET_X + x * CELL_SIZE;
			uint16_t py = MAP_OFFSET_Y + y * CELL_SIZE;
			cell_type_e type = NAV_get_cell(x, y);

			ILI9341_DrawFilledRectangle(px, py, px + CELL_SIZE - 2, py + CELL_SIZE - 2, cell_color(type));

			/* Bordure fine des cellules */
			ILI9341_DrawRectangle(px, py, px + CELL_SIZE - 1, py + CELL_SIZE - 1, 0x2104);
		}
	}
}

void DISP_draw_car(point_t pos, direction_e heading)
{
	uint16_t cx = MAP_OFFSET_X + pos.x * CELL_SIZE + CELL_SIZE / 2;
	uint16_t cy = MAP_OFFSET_Y + pos.y * CELL_SIZE + CELL_SIZE / 2;

	/* Cercle pour representer la voiture */
	ILI9341_DrawFilledCircle(cx, cy, 6, COL_CAR);

	/* Petit indicateur de direction */
	int16_t dx = 0, dy = 0;
	switch(heading)
	{
		case DIR_NORTH: dy = -8; break;
		case DIR_EAST:  dx = 8;  break;
		case DIR_SOUTH: dy = 8;  break;
		case DIR_WEST:  dx = -8; break;
		default: break;
	}
	ILI9341_DrawLine(cx, cy, cx + dx, cy + dy, ILI9341_COLOR_RED);
}

void DISP_draw_path(const path_t *path)
{
	if(path == NULL || path->length < 2)
		return;

	for(uint16_t i = 0; i < path->length - 1; i++)
	{
		uint16_t x0 = MAP_OFFSET_X + path->steps[i].x * CELL_SIZE + CELL_SIZE / 2;
		uint16_t y0 = MAP_OFFSET_Y + path->steps[i].y * CELL_SIZE + CELL_SIZE / 2;
		uint16_t x1 = MAP_OFFSET_X + path->steps[i+1].x * CELL_SIZE + CELL_SIZE / 2;
		uint16_t y1 = MAP_OFFSET_Y + path->steps[i+1].y * CELL_SIZE + CELL_SIZE / 2;

		ILI9341_DrawLine(x0, y0, x1, y1, COL_PATH);
	}

	/* Marquer les cellules deja parcourues en vert plus clair */
	for(uint16_t i = 0; i < path->current_index; i++)
	{
		uint16_t px = MAP_OFFSET_X + path->steps[i].x * CELL_SIZE + 2;
		uint16_t py = MAP_OFFSET_Y + path->steps[i].y * CELL_SIZE + 2;
		ILI9341_DrawFilledRectangle(px, py, px + CELL_SIZE - 5, py + CELL_SIZE - 5, 0x07E0);
	}
}

void DISP_draw_scan_result(scan_result_t scan)
{
	/* Afficher un mini radar en bas a droite */
	uint16_t radar_cx = 180;
	uint16_t radar_cy = 280;

	ILI9341_DrawFilledCircle(radar_cx, radar_cy, 30, 0x0000);
	ILI9341_DrawCircle(radar_cx, radar_cy, 30, 0x4208);

	for(uint8_t i = 0; i < scan.count; i++)
	{
		/* Convertir angle + distance en coordonnees */
		int8_t a = scan.points[i].angle;
		uint16_t d = scan.points[i].distance;
		if(d > 500) d = 500;

		/* Normaliser sur 30 pixels */
		int16_t r = (int16_t)(d * 28 / 500);
		/* Angle approximatif (simplifie) */
		int16_t dx_pt = (int16_t)(r * a / 90);
		int16_t dy_pt = (int16_t)(-r);

		uint16_t color = (d < OBSTACLE_THRESHOLD_MM) ? ILI9341_COLOR_RED : ILI9341_COLOR_GREEN;
		ILI9341_DrawFilledCircle(radar_cx + dx_pt, radar_cy + dy_pt, 2, color);
	}
}

void DISP_update_status(const char *status)
{
	/* Effacer la zone de statut */
	ILI9341_DrawFilledRectangle(0, STATUS_Y, 239, STATUS_Y + 20, COL_BG);
	ILI9341_Puts(5, STATUS_Y + 2, (char*)status, &Font_7x10, COL_TEXT, COL_BG);
}

void DISP_draw_destination(point_t dest, uint8_t index)
{
	uint16_t px = MAP_OFFSET_X + dest.x * CELL_SIZE + 4;
	uint16_t py = MAP_OFFSET_Y + dest.y * CELL_SIZE + 4;

	char label[4];
	snprintf(label, sizeof(label), "%c", 'A' + index);
	ILI9341_Puts(px, py, label, &Font_7x10, ILI9341_COLOR_BLACK, COL_DEST);
}

void DISP_show_welcome(void)
{
	ILI9341_Fill(COL_BG);
	ILI9341_Puts(30, 100, "DEEP - AUTO NAV", &Font_11x18, ILI9341_COLOR_CYAN, COL_BG);
	ILI9341_Puts(20, 130, "Jean-Vladimir HOUETO", &Font_7x10, COL_TEXT, COL_BG);
	ILI9341_Puts(50, 160, "ESEO 2025", &Font_7x10, ILI9341_COLOR_YELLOW, COL_BG);
	ILI9341_Puts(10, 200, "Envoyez dest via BT...", &Font_7x10, COL_TEXT, COL_BG);
}

void DISP_show_arrived(uint8_t dest_index)
{
	char msg[30];
	snprintf(msg, sizeof(msg), "ARRIVE: Dest %c !", 'A' + dest_index);
	DISP_update_status(msg);

	/* Animation flash */
	for(uint8_t i = 0; i < 3; i++)
	{
		ILI9341_DrawFilledRectangle(0, STATUS_Y + 22, 239, STATUS_Y + 40, ILI9341_COLOR_GREEN);
		HAL_Delay(200);
		ILI9341_DrawFilledRectangle(0, STATUS_Y + 22, 239, STATUS_Y + 40, COL_BG);
		HAL_Delay(200);
	}
}

void DISP_clear(void)
{
	ILI9341_Fill(COL_BG);
}

#endif /* USE_ILI9341 */
