#ifndef CHWYTAK_H
#define CHWYTAK_H

// Biblioteki
#include <netinet/in.h>

typedef struct
{
    int fd;
    struct sockaddr_in adres;
} chwytak_t;

// Deklaracje funkcji
int chwytak_otworz(chwytak_t *c, const char *ip, int port);
void chwytak_zamknij(chwytak_t *c);
int chwytak_ruch(chwytak_t *c, int przegub, double kat);
int chwytak_chwyc(chwytak_t *c, int chwyc);

#endif