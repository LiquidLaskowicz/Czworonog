#ifndef PROTOKOL_H
#define PROTOKOL_H

// Biblioteki
#include <stddef.h>

// Deklaracje funkcji
int buduj_ramke_kat(char *bufor, size_t rozmiar, int kanal, float kat);
int parsuj_ramke_kat(const char *linia, int *kanal, float *kat);
int parsuj_ramke_zasilanie(const char *linia, int *numer_przekaznika, int *stan);
int buduj_ramke_zasilanie(char *bufor, size_t rozmiar, int numer_przekaznika, int stan);
int buduj_ramke_gotowa(char *bufor, size_t rozmiar, int noga);
int buduj_ramke_chwytak_ruch(char *bufor, size_t rozmiar, int przegub, float kat);
int buduj_ramke_chwytak_chwyt(char *bufor, size_t rozmiar, int chwyc);
int parsuj_ramke_gotowa(const char *linia, int *noga);
int buduj_ramke_chwytak_ruch(char *bufor, size_t rozmiar, int przegub, float kat, float predkosc);

#endif