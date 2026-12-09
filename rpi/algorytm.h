#ifndef ALGORYTM_H
#define ALGORYTM_H

// Biblioteki
#include "model.h"

// Deklaracje funkcji
void wzmocnienie(int n, double *roll, double *pitch);
void stopy_nominalne(const model_t *m, double stopy[LICZBA_NOG][2]);
void normalna_ku_a(const double stopy[LICZBA_NOG][2], int d, double *nx, double *ny);

#endif