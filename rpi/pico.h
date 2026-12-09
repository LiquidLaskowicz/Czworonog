#ifndef PICO_H
#define PICO_H

// Biblioteki
#include <stddef.h>
#include "nogi_config.h"

// Definicje parametrow
#define LICZBA_PICO 2
#define KANALY_PICO 6
#define PREDKOSC_RAMPY_DEG_S 30.0
#define OKRES_RUCHU_S 0.1
#define ROZMIAR_LINII_PICO 128
#define KOD_PRZERWANO 3
#define KOD_BLAD_LACZA -1

// Funkcja kontrolna
typedef int (*kontrola_fn)(void *ctx);

typedef struct
{
    int fd[LICZBA_PICO];
    char bufor[LICZBA_PICO][ROZMIAR_LINII_PICO];
    size_t dlugosc[LICZBA_PICO];
    double aktualne[LICZBA_PICO][KANALY_PICO];
    void (*przy_czekaniu)(void *ctx);
    void *przy_czekaniu_ctx;
    const volatile int *przerwij;
    int noga_gotowa[LICZBA_PICO][2];

} pico_t;

// Deklaracje funkcji
int pico_otworz(pico_t *p, const char *port0, const char *port1);
void pico_zamknij(pico_t *p);
int pico_przekaznik_nogi(pico_t *p, int noga, int stan);
int pico_przekaznik_glowny(pico_t *p, int stan);
int pico_czekaj(pico_t *p, double sekundy, kontrola_fn kontrola, void *ctx);
void pico_cel_z_s(const double S[LICZBA_NOG][3], double cel[LICZBA_PICO][KANALY_PICO]);
int pico_ruch_odcinek(pico_t *p, const double cel[LICZBA_PICO][KANALY_PICO], double predkosc, kontrola_fn kontrola, void *ctx);
int pico_ruch(pico_t *p, const double cel[LICZBA_PICO][KANALY_PICO], double predkosc, kontrola_fn kontrola, void *ctx);
static int wyslij_s(pico_t *p, int pico, int kanal, double kat);
int pico_czekaj_na_noge(pico_t *p, int noga, double limit_s);

#endif