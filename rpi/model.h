#ifndef MODEL_H
#define MODEL_H

// Biblioteki
#include "nogi_config.h"

extern const int STRONA[LICZBA_NOG];

// Stan nog robota
typedef struct
{
    double przechylenie;
    double x[LICZBA_NOG];
    double podniesienie[LICZBA_NOG];
    double skrocenie_nogi[LICZBA_NOG];
} stan_t;

// Dane jednej nogi liczone z pozy stania na poczatku
typedef struct
{
    double x0;
    double y0;
    double uf0;
    double ut0;
    double beta0;
    double v0;
    double off;
    double poza_s[3];
} noga_model_t;

typedef struct
{
    noga_model_t noga[LICZBA_NOG];
    double kor[LICZBA_NOG][2];
} model_t;

// Deklaracje funkcji
void stan_zeruj(stan_t *s);
int model_init(model_t *m);
int model_cel_nogi(const model_t *m, int noga, const stan_t *s, double S[3]);
double stan_zmiana(const stan_t *a, const stan_t *b);
int stan_liczba_ramek(const stan_t *a, const stan_t *b, double podkrok);
void stan_interpoluj(const stan_t *a, const stan_t *b, double u, stan_t *wynik);

#endif