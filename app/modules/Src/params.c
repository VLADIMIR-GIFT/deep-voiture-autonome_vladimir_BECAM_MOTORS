/**
 * @file  params.c
 * @author Jean-Vladimir HOUETO
 * @brief Sauvegarde/chargement de paramètres en Flash.
 *
 * Mapping Flash (page 63 = 0x0801F800) :
 *   Index 0 : magic = 0xCAFECAFE  (détecte si la page a déjà été écrite)
 *   Index 1 : cell_travel_ms
 */
#include "params.h"
#include "stm32g4_flash.h"
#include <stdio.h>

#define PARAMS_MAGIC        0xCAFECAFEUL
#define IDX_MAGIC           0
#define IDX_CELL_TRAVEL_MS  1

#define DEFAULT_CELL_TRAVEL_MS  500u

void PARAMS_load(params_t *p)
{
    uint32_t magic = (uint32_t)(BSP_FLASH_read_doubleword(IDX_MAGIC) & 0xFFFFFFFF);

    if(magic != PARAMS_MAGIC)
    {
        /* Première utilisation : écrire les valeurs par défaut */
        p->cell_travel_ms = DEFAULT_CELL_TRAVEL_MS;
        PARAMS_save(p);
        printf("[PARAMS] Flash vierge -> valeurs par defaut sauvegardees\n");
        return;
    }

    p->cell_travel_ms = (uint32_t)(BSP_FLASH_read_doubleword(IDX_CELL_TRAVEL_MS) & 0xFFFFFFFF);
    printf("[PARAMS] Charges depuis Flash: cell_travel_ms=%lu ms\n",
           (unsigned long)p->cell_travel_ms);
}

void PARAMS_save(const params_t *p)
{
    BSP_FLASH_set_doubleword(IDX_MAGIC, (uint64_t)PARAMS_MAGIC);
    BSP_FLASH_set_doubleword(IDX_CELL_TRAVEL_MS, (uint64_t)p->cell_travel_ms);
    printf("[PARAMS] Sauvegardes en Flash\n");
}
