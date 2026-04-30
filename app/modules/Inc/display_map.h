/**
 * @file  display_map.h
 * @author Jean-Vladimir HOUETO
 * @date  2025
 * @brief Affichage de la carte du quartier et position de la voiture sur TFT ILI9341
 */
#ifndef DISPLAY_MAP_H_
#define DISPLAY_MAP_H_

#include "config.h"
#include "navigation.h"
#include "obstacle_avoidance.h"
#include <stdint.h>

void DISP_init(void);
void DISP_draw_map(void);
void DISP_draw_car(point_t pos, direction_e heading);
void DISP_draw_path(const path_t *path);
void DISP_draw_scan_result(scan_result_t scan);
void DISP_update_status(const char *status);
void DISP_draw_destination(point_t dest, uint8_t index);
void DISP_show_welcome(void);
void DISP_show_arrived(uint8_t dest_index);
void DISP_clear(void);

#endif
