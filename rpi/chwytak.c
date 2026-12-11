// Biblioteki
#include "chwytak.h"
#include "protokol.h"
#include <arpa/inet.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

// Funkcja otwierajaca gniazdo UDP do modulu chwytaka
int chwytak_otworz(chwytak_t *c, const char *ip, int port)
{
    c->fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (c->fd < 0) { return -1; }
    
    int rozgloszenie = 1;
    setsockopt(c->fd, SOL_SOCKET, SO_BROADCAST, &rozgloszenie, sizeof(rozgloszenie));

    memset(&c->adres, 0, sizeof(c->adres));
    c->adres.sin_family = AF_INET;
    c->adres.sin_port = htons(port);
    if (inet_pton(AF_INET, ip, &c->adres.sin_addr) != 1) { close(c->fd); c->fd = -1; return -1; }

    return 0;
}

// Funkcja zamykajaca gniazdo
void chwytak_zamknij(chwytak_t *c)
{
    if (c->fd >= 0) { close(c->fd); c->fd = -1; }
}

// Funkcja wysylajaca gotowa ramke do chwytaka
static int wyslij(chwytak_t *c, const char *ramka, int dlugosc, size_t rozmiar)
{
    if (c->fd < 0) { return -1; }
    if (dlugosc < 0 || dlugosc >= (int)rozmiar) { fprintf(stderr, "Chwytak: zla ramka\n"); return -1; }

    if (sendto(c->fd, ramka, dlugosc, 0, (struct sockaddr *)&c->adres, sizeof(c->adres)) != dlugosc)
    {
        fprintf(stderr, "Chwytak: blad wysylania (brak polaczenia z siecia?)\n");
        return -1;
    }

    return 0;
}

// Funkcja wysylajaca kat jednego przegubu chwytaka
int chwytak_ruch(chwytak_t *c, int przegub, double kat)
{
    char ramka[32];
    int n = buduj_ramke_chwytak_ruch(ramka, sizeof(ramka), przegub, (float)kat);

    return wyslij(c, ramka, n, sizeof(ramka));
}

// Funkcja wysylajaca chwyc (1) albo pusc (0)
int chwytak_chwyc(chwytak_t *c, int chwyc)
{
    char ramka[16];
    int n = buduj_ramke_chwytak_chwyt(ramka, sizeof(ramka), chwyc);

    return wyslij(c, ramka, n, sizeof(ramka));
}