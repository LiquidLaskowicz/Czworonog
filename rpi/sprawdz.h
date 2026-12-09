#ifndef SPRAWDZ_H
#define SPRAWDZ_H

// Biblioteki
#include <stddef.h>
#include "model.h"

// Definicje parametrow
#define ROZSTAW_L 0.345
#define ROZSTAW_W 0.273

extern const int BIODRO[LICZBA_NOG][2];

typedef enum
{
    STAN_OK = 0,
    STAN_POZA_ZASIEGIEM,
    STAN_LIMIT_BARKU,
    STAN_POZA_OBSZAREM,
} stan_blad_t;

typedef struct
{
    double stopa[LICZBA_NOG][2];
    double margines;
    int w_powietrzu;
} wynik_stanu_t;

// Deklaracje funkcji
stan_blad_t noga_sprawdz(int n, const double S[3], double stopa[2], char *opis, size_t rozmiar);
stan_blad_t stan_sprawdz(const model_t *m, const stan_t *s, const double cog[2], wynik_stanu_t *w, char *opis, size_t rozmiar);
void stopa_w_korpusie(int noga, double x_mm, double bark_u, double bark_zero, double wynik[2]);

#endif