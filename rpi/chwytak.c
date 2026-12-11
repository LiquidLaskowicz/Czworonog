// Biblioteki
#include "chwytak.h"
#include "protokol.h"
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define CZAS_PONOWNEJ_PROBY_S 2.0     // co ile probujemy otworzyc port, gdy ESP nie jest podlaczone

// Aktualny czas w sekundach
static double teraz(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);

    return t.tv_sec + t.tv_nsec / 1e9;
}

// Funkcja otwierajaca port szeregowy ESP: 115200, bez blokowania odczytu
static int otworz_port(chwytak_t *c)
{
    c->ostatnia_proba = teraz();

    int fd = open(c->port, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) { return -1; }

    struct termios tio;
    if (tcgetattr(fd, &tio) != 0) { close(fd); return -1; }

    cfmakeraw(&tio);
    cfsetspeed(&tio, B115200);
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    if (tcsetattr(fd, TCSANOW, &tio) != 0) { close(fd); return -1; }

    c->fd = fd;
    return 0;
}

// Funkcja otwierajaca polaczenie z chwytakiem (0 = otwarte, -1 = brak ESP, kolejne proby w chwytak_obsluz)
int chwytak_otworz(chwytak_t *c, const char *port)
{
    c->fd = -1;
    c->port = port;

    return otworz_port(c);
}

// Funkcja zamykajaca port
void chwytak_zamknij(chwytak_t *c)
{
    if (c->fd >= 0) { close(c->fd); c->fd = -1; }
}

// Funkcja zamykajaca port po odlaczeniu ESP (kolejne proby otwarcia w chwytak_obsluz)
static void rozlaczono(chwytak_t *c)
{
    fprintf(stderr, "Chwytak: rozlaczono (%s)\n", c->port);
    chwytak_zamknij(c);
    c->ostatnia_proba = teraz();
}

// Funkcja wolana w petli: odrzuca komunikaty ESP, a gdy ESP nie jest podlaczone, probuje otworzyc port
void chwytak_obsluz(chwytak_t *c)
{
    if (c->port == NULL) { return; }
    if (c->fd < 0)
    {
        if (teraz() - c->ostatnia_proba < CZAS_PONOWNEJ_PROBY_S) { return; }
        if (otworz_port(c) == 0) { printf("Chwytak: polaczono (%s)\n", c->port); }
        return;
    }

    struct pollfd pfd = {c->fd, POLLIN, 0};
    if (poll(&pfd, 1, 0) <= 0) { return; }

    if (pfd.revents & (POLLHUP | POLLERR | POLLNVAL)) { rozlaczono(c); return; }

    char bufor[256];
    while (read(c->fd, bufor, sizeof(bufor)) > 0) { }     // komunikaty ESP na monitor szeregowy nie sa potrzebne
}

// Funkcja wysylajaca gotowa ramke do ESP
static int wyslij(chwytak_t *c, const char *ramka, int dlugosc, size_t rozmiar)
{
    if (c->fd < 0) { return -1; }
    if (dlugosc < 0 || dlugosc >= (int)rozmiar) { fprintf(stderr, "Chwytak: zla ramka\n"); return -1; }

    if (write(c->fd, ramka, dlugosc) != dlugosc)
    {
        if (errno == EAGAIN) { return -1; }        // pelny bufor: ramka pominieta, kolejna przyjdzie z suwaka
        rozlaczono(c);
        return -1;
    }

    return 0;
}

// Funkcja wysylajaca kat jednego przegubu ramienia (0..180, 90 = srodek, rampa jest w ESP)
int chwytak_ruch(chwytak_t *c, int przegub, double kat, double predkosc)
{
    char ramka[32];
    int n = buduj_ramke_chwytak_ruch(ramka, sizeof(ramka), przegub, (float)kat, (float)predkosc);

    return wyslij(c, ramka, n, sizeof(ramka));
}

// Funkcja wysylajaca chwyc (1) albo pusc (0)
int chwytak_chwyc(chwytak_t *c, int chwyc)
{
    char ramka[16];
    int n = buduj_ramke_chwytak_chwyt(ramka, sizeof(ramka), chwyc);

    return wyslij(c, ramka, n, sizeof(ramka));
}
