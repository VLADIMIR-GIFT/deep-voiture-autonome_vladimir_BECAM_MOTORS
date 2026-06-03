/**
 * @file  params.h
 * @author Jean-Vladimir HOUETO
 * @brief Sauvegarde/chargement de paramètres en Flash (page 63, 0x0801F800).
 *        Les valeurs persistent après mise hors tension.
 */
#ifndef PARAMS_H_
#define PARAMS_H_

#include <stdint.h>

typedef struct {
    uint32_t cell_travel_ms;
} params_t;

/* Charge les params depuis la Flash. Si absents, écrit les valeurs par défaut. */
void PARAMS_load(params_t *p);

/* Sauvegarde les params en Flash (appel rare - max ~10 000 sur la vie du produit). */
void PARAMS_save(const params_t *p);

#endif /* PARAMS_H_ */
