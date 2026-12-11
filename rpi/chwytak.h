#ifndef CHWYTAK_H
#define CHWYTAK_H

// Biblioteki
#include <stddef.h>

// Chwytak (ESP32) podlaczony do RPi kablem USB, ramki tekstowe jak w protokol.h
typedef struct
{
    int fd;                      // -1 = brak polaczenia
    const char *port;            // np. /dev/ttyUSB0
    double ostatnia_proba;       // czas ostatniej proby otwarcia portu [s]
} chwytak_t;

// Deklaracje funkcji
int chwytak_otworz(chwytak_t *c, const char *port);
void chwytak_zamknij(chwytak_t *c);
void chwytak_obsluz(chwytak_t *c);
int chwytak_ruch(chwytak_t *c, int przegub, double kat, double predkosc);
int chwytak_chwyc(chwytak_t *c, int chwyc);

#endif
