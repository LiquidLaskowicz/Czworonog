#ifndef CHWYTAK_H
#define CHWYTAK_H

// Biblioteki
#include <stddef.h>

typedef struct
{
    int fd;
    const char *port;
    double ostatnia_proba;
} chwytak_t;

// Deklaracje funkcji
int chwytak_otworz(chwytak_t *c, const char *port);
void chwytak_zamknij(chwytak_t *c);
void chwytak_obsluz(chwytak_t *c);
int chwytak_ruch(chwytak_t *c, int przegub, double kat, double predkosc);
int chwytak_chwyc(chwytak_t *c, int chwyc);

#endif
