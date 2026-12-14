#ifndef STABILNOSC_H
#define STABILNOSC_H

// Deklaracje funkcji
double margines_stabilnosci(const double stopy[4][2], const int w_podparciu[4], const double cog[2]);
int mozna_podniesc_noge(const double stopy[4][2], const int w_podparciu[4], const double cog[2], int noga);

#endif