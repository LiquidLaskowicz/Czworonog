#ifndef ALGORYTM_H
#define ALGORYTM_H

// Biblioteki
#include "model.h"

typedef struct
{
    double t;
    double kat;
} punkt_pomiaru_t;

typedef struct
{
    const punkt_pomiaru_t *punkty;
    int ile;
} pomiar_nogi_t;

extern const pomiar_nogi_t POMIAR[LICZBA_NOG];

// Deklaracje funkcji
double kat_z_pomiaru(const pomiar_nogi_t *p, double t);
void wzmocnienie(int n, double *roll, double *pitch);
void stopy_nominalne(const model_t *m, double stopy[LICZBA_NOG][2]);
void normalna_ku_a(const double stopy[LICZBA_NOG][2], int d, double *nx, double *ny);

#endif