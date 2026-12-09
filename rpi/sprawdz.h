#ifndef SPRAWDZ_H
#define SPRAWDZ_H

// Biblioteki
#include <stddef.h>
#include "model.h"

typedef enum
{
    STAN_OK = 0,
    STAN_POZA_ZASIEGIEM,
    STAN_LIMIT_BARKU,
    STAN_POZA_OBSZAREM,
    STAN_BLOKADA
} stan_blad_t;

typedef struct
{
    double stopa[LICZBA_NOG][2];
    double margines;
    int w_powietrzu;
} wynik_stanu_t;

// Deklaracje funkcji
stan_blad_t stan_sprawdz(const model_t *m, const stan_t *s, const double cog[2], wynik_stanu_t *w, char *opis, size_t rozmiar);

#endif