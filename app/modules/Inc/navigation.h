/**
 *******************************************************************************
 * @file 	navigation.h
 * @author 	Jean-Vladimir HOUETO
 * @date 	2025
 * @brief	Module de navigation A* pour voiture autonome dans un mini quartier.
 *          Gere la carte du quartier, le calcul du plus court chemin,
 *          et le suivi de trajectoire.
 *******************************************************************************
 */
#ifndef NAVIGATION_H_
#define NAVIGATION_H_

#include "config.h"
#include <stdint.h>
#include <stdbool.h>

/* === Types === */
typedef enum {
	CELL_FREE = 0,		/* Cellule libre (route) */
	CELL_WALL,			/* Mur / batiment infranchissable */
	CELL_PARKING,		/* Place de parking */
	CELL_DESTINATION,	/* Point de destination */
	CELL_START,			/* Point de depart */
	CELL_PATH,			/* Cellule faisant partie du chemin calcule */
	CELL_VISITED,		/* Cellule visitee par A* (debug) */
	CELL_OBSTACLE		/* Obstacle dynamique detecte par HC-SR04 */
} cell_type_e;

typedef struct {
	uint8_t x;
	uint8_t y;
} point_t;

typedef enum {
	DIR_NORTH = 0,		/* y-- */
	DIR_EAST,			/* x++ */
	DIR_SOUTH,			/* y++ */
	DIR_WEST,			/* x-- */
	DIR_NONE
} direction_e;

typedef struct {
	point_t steps[MAP_WIDTH * MAP_HEIGHT];	/* Liste des points du chemin */
	uint16_t length;						/* Nombre de points */
	uint16_t current_index;					/* Index courant sur le chemin */
} path_t;

/* === Fonctions publiques === */

/**
 * @brief Initialise la carte du quartier avec les murs et destinations
 */
void NAV_init(void);

/**
 * @brief Charge une carte predefinie dans la grille
 */
void NAV_load_default_map(void);

/**
 * @brief Definit une cellule de la carte
 */
void NAV_set_cell(uint8_t x, uint8_t y, cell_type_e type);

/**
 * @brief Lit le type d'une cellule
 */
cell_type_e NAV_get_cell(uint8_t x, uint8_t y);

/**
 * @brief Calcule le plus court chemin avec l'algorithme A*
 * @param start  Point de depart
 * @param goal   Point d'arrivee
 * @param path   Pointeur vers le chemin resultant
 * @return true si un chemin a ete trouve, false sinon
 */
bool NAV_compute_path(point_t start, point_t goal, path_t *path);

/**
 * @brief Recalcule le chemin en evitant un obstacle dynamique
 * @param obstacle Position de l'obstacle detecte
 * @param path     Chemin a recalculer
 * @return true si un chemin alternatif existe
 */
bool NAV_reroute(point_t obstacle, path_t *path);

/**
 * @brief Retourne la prochaine direction a prendre sur le chemin
 */
direction_e NAV_get_next_direction(const path_t *path);

/**
 * @brief Avance d'un pas sur le chemin
 */
void NAV_advance(path_t *path);

/**
 * @brief Verifie si la destination est atteinte
 */
bool NAV_destination_reached(const path_t *path);

/**
 * @brief Retourne la position courante sur le chemin
 */
point_t NAV_get_current_position(const path_t *path);

/**
 * @brief Retourne la liste des destinations predefinies
 */
const point_t *NAV_get_destinations(uint8_t *count);

/**
 * @brief Marque un obstacle dynamique sur la carte
 */
void NAV_mark_obstacle(uint8_t x, uint8_t y);

/**
 * @brief Efface un obstacle dynamique
 */
void NAV_clear_obstacle(uint8_t x, uint8_t y);

#endif /* NAVIGATION_H_ */
