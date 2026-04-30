/**
 *******************************************************************************
 * @file navigation.c
 * @author Jean-Vladimir HOUETO
 * @date 2025
 * @brief Implémentation A* pour navigation dans un mini quartier.
 *
 * L'algorithme A* est une recherche de chemin informée qui utilise
 * une heuristique (distance de Manhattan) pour guider l'exploration.
 * Il garantit le chemin le plus court si l'heuristique est admissible.
 *
 * La carte est une grille 10x10 ou chaque cellule représente une zone
 * du quartier (itinéraire, batiment, stationnement, destination).
 *******************************************************************************
 */
#include "navigation.h"
#include <string.h>
#include <stdlib.h>

// Pour l'évitement d'obstacle
void NAV_recompute_path_from_current(void);

/* === Carte du quartier === */
static cell_type_e map[MAP_HEIGHT][MAP_WIDTH];

/* === Les destinations prédéfinissent === */
static point_t destinations[NUM_DESTINATIONS] = {
    {1, 1}, /* Maison A */
    {8, 1}, /* Ecole */
    {8, 8}, /* Supermarche */
    {1, 8}, /* Parc */
    {5, 5}  /* Place centrale */
};

/* === Position courante de la voiture === */
static point_t car_position = {0, 0};

/* ============================================================
 * Structures internes pour A*
 * ============================================================ */
typedef struct {
    point_t pos;
    uint16_t g_cost;    /* Cout depuis le depart */
    uint16_t h_cost;    /* Heuristique (distance estimee vers objectif) */
    uint16_t f_cost;    /* g + h */
    point_t parent;     /* Position du noeud parent */
    bool in_open;
    bool in_closed;
} astar_node_t;

static astar_node_t nodes[MAP_HEIGHT][MAP_WIDTH];

/* Itineraires : N, E, S, W */
static const int8_t dx[4] = {0, 1, 0, -1};
static const int8_t dy[4] = {-1, 0, 1, 0};

/* ============================================================
 * Fonctions utilitaires
 * ============================================================ */
static uint16_t heuristic(point_t a, point_t b)
{
    /* Distance de Manhattan */
    int16_t diffx = (int16_t)a.x - (int16_t)b.x;
    int16_t diffy = (int16_t)a.y - (int16_t)b.y;
    if(diffx < 0) diffx = -diffx;
    if(diffy < 0) diffy = -diffy;
    return (uint16_t)(diffx + diffy);
}

static bool is_valid(int16_t x, int16_t y)
{
    return (x >= 0 && x < MAP_WIDTH && y >= 0 && y < MAP_HEIGHT);
}

static bool is_walkable(int16_t x, int16_t y)
{
    if(!is_valid(x, y)) return false;
    cell_type_e c = map[y][x];
    return (c != CELL_WALL && c != CELL_OBSTACLE);
}

/**
 * @brief Trouve le noeud ouvert avec le f_cost le plus bas
 */
static bool find_lowest_f(point_t *result)
{
    uint16_t min_f = 0xFFFF;
    bool found = false;

    for(uint8_t y = 0; y < MAP_HEIGHT; y++)
    {
        for(uint8_t x = 0; x < MAP_WIDTH; x++)
        {
            if(nodes[y][x].in_open && nodes[y][x].f_cost < min_f)
            {
                min_f = nodes[y][x].f_cost;
                result->x = x;
                result->y = y;
                found = true;
            }
        }
    }
    return found;
}

/* ============================================================
 * Fonctions publiques
 * ============================================================ */

void NAV_init(void)
{
    memset(map, CELL_FREE, sizeof(map));
    car_position.x = 0;
    car_position.y = 0;
}

void NAV_load_default_map(void)
{
    NAV_init();

    /*
     * Carte du mini quartier 10x10
     * . = itineraire, # = batiment, P = stationnement, D = destination
     *
     *   0 1 2 3 4 5 6 7 8 9
     * 0 . . . # . . . . . .
     * 1 . D . # . . . . D .
     * 2 . . . . . . # # . .
     * 3 # # . . . . . . . .
     * 4 . . . . P . . # # .
     * 5 . . # . . D . . . .
     * 6 . . # . . . . . # .
     * 7 . . . . # # . . . .
     * 8 . D . . . . . . D .
     * 9 . . . . . . . . . .
     */

    /* Batiments (murs) */
    NAV_set_cell(3, 0, CELL_WALL);
    NAV_set_cell(3, 1, CELL_WALL);
    NAV_set_cell(6, 2, CELL_WALL);
    NAV_set_cell(7, 2, CELL_WALL);
    NAV_set_cell(0, 3, CELL_WALL);
    NAV_set_cell(1, 3, CELL_WALL);
    NAV_set_cell(7, 4, CELL_WALL);
    NAV_set_cell(8, 4, CELL_WALL);
    NAV_set_cell(2, 5, CELL_WALL);
    NAV_set_cell(2, 6, CELL_WALL);
    NAV_set_cell(8, 6, CELL_WALL);
    NAV_set_cell(4, 7, CELL_WALL);
    NAV_set_cell(5, 7, CELL_WALL);

    /* Parking */
    NAV_set_cell(4, 4, CELL_PARKING);

    /* Destinations */
    for(uint8_t i = 0; i < NUM_DESTINATIONS; i++)
    {
        NAV_set_cell(destinations[i].x, destinations[i].y, CELL_DESTINATION);
    }
}

void NAV_set_cell(uint8_t x, uint8_t y, cell_type_e type)
{
    if(is_valid(x, y))
        map[y][x] = type;
}

cell_type_e NAV_get_cell(uint8_t x, uint8_t y)
{
    if(is_valid(x, y))
        return map[y][x];
    return CELL_WALL;
}

bool NAV_compute_path(point_t start, point_t goal, path_t *path)
{
    /* Initialisation des noeuds */
    for(uint8_t y = 0; y < MAP_HEIGHT; y++)
    {
        for(uint8_t x = 0; x < MAP_WIDTH; x++)
        {
            nodes[y][x].pos.x = x;
            nodes[y][x].pos.y = y;
            nodes[y][x].g_cost = 0xFFFF;
            nodes[y][x].h_cost = 0;
            nodes[y][x].f_cost = 0xFFFF;
            nodes[y][x].parent.x = 0xFF;
            nodes[y][x].parent.y = 0xFF;
            nodes[y][x].in_open = false;
            nodes[y][x].in_closed = false;
        }
    }

    /* Noeud de depart */
    nodes[start.y][start.x].g_cost = 0;
    nodes[start.y][start.x].h_cost = heuristic(start, goal);
    nodes[start.y][start.x].f_cost = nodes[start.y][start.x].h_cost;
    nodes[start.y][start.x].in_open = true;

    point_t current;

    while(find_lowest_f(&current))
    {
        /* Destination atteinte ? */
        if(current.x == goal.x && current.y == goal.y)
        {
            /* Reconstruire le chemin en remontant les parents */
            path->length = 0;

            point_t trace = goal;
            while(!(trace.x == start.x && trace.y == start.y))
            {
                path->steps[path->length++] = trace;
                point_t parent = nodes[trace.y][trace.x].parent;
                trace = parent;

                if(path->length >= MAP_WIDTH * MAP_HEIGHT)
                    break; /* Securite */
            }
            path->steps[path->length++] = start;

            /* Inverser le chemin (il est de goal vers start) */
            for(uint16_t i = 0; i < path->length / 2; i++)
            {
                point_t temp = path->steps[i];
                path->steps[i] = path->steps[path->length - 1 - i];
                path->steps[path->length - 1 - i] = temp;
            }

            path->current_index = 0;

            /* Marquer le chemin sur la carte (pour affichage) */
            for(uint16_t i = 0; i < path->length; i++)
            {
                uint8_t px = path->steps[i].x;
                uint8_t py = path->steps[i].y;
                if(map[py][px] == CELL_FREE)
                    map[py][px] = CELL_PATH;
            }

            return true;
        }

        /* Fermer le noeud courant */
        nodes[current.y][current.x].in_open = false;
        nodes[current.y][current.x].in_closed = true;

        /* Explorer les 4 voisins */
        for(uint8_t dir = 0; dir < 4; dir++)
        {
            int16_t nx = (int16_t)current.x + dx[dir];
            int16_t ny = (int16_t)current.y + dy[dir];

            if(!is_walkable(nx, ny))
                continue;

            if(nodes[ny][nx].in_closed)
                continue;

            uint16_t tentative_g = nodes[current.y][current.x].g_cost + 1;

            if(tentative_g < nodes[ny][nx].g_cost)
            {
                nodes[ny][nx].parent = current;
                nodes[ny][nx].g_cost = tentative_g;
                nodes[ny][nx].h_cost = heuristic((point_t){(uint8_t)nx, (uint8_t)ny}, goal);
                nodes[ny][nx].f_cost = nodes[ny][nx].g_cost + nodes[ny][nx].h_cost;

                if(!nodes[ny][nx].in_open)
                    nodes[ny][nx].in_open = true;
            }
        }
    }

    /* Aucun chemin trouve */
    path->length = 0;
    return false;
}

bool NAV_reroute(point_t obstacle, path_t *path)
{
    /* Marquer l'obstacle sur la carte */
    NAV_mark_obstacle(obstacle.x, obstacle.y);

    /* Effacer l'ancien chemin de la carte */
    for(uint8_t y = 0; y < MAP_HEIGHT; y++)
        for(uint8_t x = 0; x < MAP_WIDTH; x++)
            if(map[y][x] == CELL_PATH || map[y][x] == CELL_VISITED)
                map[y][x] = CELL_FREE;

    /* Recalculer depuis la position courante */
    point_t current_pos = NAV_get_current_position(path);
    point_t goal = path->steps[path->length - 1];

    return NAV_compute_path(current_pos, goal, path);
}

direction_e NAV_get_next_direction(const path_t *path)
{
    if(path->current_index + 1 >= path->length)
        return DIR_NONE;

    point_t curr = path->steps[path->current_index];
    point_t next = path->steps[path->current_index + 1];

    int8_t ddx = (int8_t)next.x - (int8_t)curr.x;
    int8_t ddy = (int8_t)next.y - (int8_t)curr.y;

    if(ddy < 0) return DIR_NORTH;
    if(ddx > 0) return DIR_EAST;
    if(ddy > 0) return DIR_SOUTH;
    if(ddx < 0) return DIR_WEST;

    return DIR_NONE;
}

void NAV_advance(path_t *path)
{
    if(path->current_index < path->length - 1)
        path->current_index++;
}

bool NAV_destination_reached(const path_t *path)
{
    return (path->current_index >= path->length - 1);
}

point_t NAV_get_current_position(const path_t *path)
{
    return path->steps[path->current_index];
}

const point_t *NAV_get_destinations(uint8_t *count)
{
    *count = NUM_DESTINATIONS;
    return destinations;
}

void NAV_mark_obstacle(uint8_t x, uint8_t y)
{
    if(is_valid(x, y) && map[y][x] != CELL_WALL)
        map[y][x] = CELL_OBSTACLE;
}

void NAV_clear_obstacle(uint8_t x, uint8_t y)
{
    if(is_valid(x, y) && map[y][x] == CELL_OBSTACLE)
        map[y][x] = CELL_FREE;
}
