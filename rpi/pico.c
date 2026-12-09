// Biblioteki
#include "pico.h"
#include "lacze_pico.h"
#include "protokol.h"
#include <math.h>
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

// Aktualny czas w sekundach
static double teraz(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);

    return t.tv_sec + t.tv_nsec / 1e9;
}

// Funkcja czytajaca jedna linie od pico
static int obsluz_linie(pico_t *p, int nr)
{
    int c = czytaj_linie_lacze(p->fd[nr], p->bufor[nr], sizeof(p->bufor[nr]), &p->dlugosc[nr]);
    if (c == -1) { return KOD_BLAD_LACZA; }
    if (c == 0) { return 0; }

    int noga;
    if (parsuj_ramke_gotowa(p->bufor[nr], &noga)) { p->noga_gotowa[nr][noga] = 1; }
    else { fprintf(stderr, "pico %d: %s\n", nr, p->bufor[nr]); }

    return 0;
}

// Funkcja czeka zadany czas, w czasie czekania czyta Pico i co ok. 20 ms wywoluje kontrole
int pico_czekaj(pico_t *p, double sekundy, kontrola_fn kontrola, void *ctx)
{
    double koniec = teraz() + sekundy;

    while (teraz() < koniec)
    {
        if (p->przerwij != NULL && *p->przerwij) { return KOD_PRZERWANO; }

        struct pollfd fds[LICZBA_PICO];
        for (int i = 0; i < LICZBA_PICO; i++)
        {
            fds[i].fd = p->fd[i];
            fds[i].events = POLLIN;
            fds[i].revents = 0;
        }

        poll(fds, LICZBA_PICO, 20);

        for (int i = 0; i < LICZBA_PICO; i++)
        {
            if (fds[i].revents & (POLLHUP | POLLERR | POLLNVAL))
            {
                fprintf(stderr, "Pico %d: rozlaczone\n", i);
                return KOD_BLAD_LACZA;
            }
            if (fds[i].revents & POLLIN)
            {
                if (obsluz_linie(p, i) == KOD_BLAD_LACZA)
                {
                    fprintf(stderr, "Pico %d: blad odczytu\n", i);
                    return KOD_BLAD_LACZA;
                }
            }
        }

        if (p->przy_czekaniu != NULL) { p->przy_czekaniu(p->przy_czekaniu_ctx); }
        if (kontrola != NULL)
        {
            int k = kontrola(ctx);
            if (k != 0) { return k; }
        }
    }

    return 0;
}

// Funkcja otwierajaca lacza do Pico
int pico_otworz(pico_t *p, const char *port0, const char *port1)
{
    const char *porty[LICZBA_PICO] = {port0, port1};

    p->przy_czekaniu = NULL;
    p->przy_czekaniu_ctx = NULL;
    p->przerwij = NULL;

    for (int i = 0; i < LICZBA_PICO; i++)
    {
        p->fd[i] = -1;
        p->dlugosc[i] = 0;
        p->noga_gotowa[i][0] = 0;
        p->noga_gotowa[i][1] = 0;
        for (int k = 0; k < KANALY_PICO; k++) { p->aktualne[i][k] = (k % 3 == 0) ? 0.0 : 90.0; }
    }

    for (int i = 0; i < LICZBA_PICO; i++)
    {
        if (porty[i] == NULL) { continue; }

        p->fd[i] = otworz_lacze(porty[i]);
        if (p->fd[i] == -1) { pico_zamknij(p); return -1; }
    }

    pico_czekaj(p, 2.0, NULL, NULL);

    return 0;
}

// Funkcja zamykajaca lacza
void pico_zamknij(pico_t *p)
{
    for (int i = 0; i < LICZBA_PICO; i++)
    {
        if (p->fd[i] != -1) { close(p->fd[i]); p->fd[i] = -1; }
    }
}

// Funkcja wlaczajaca/wylaczajaca przekaznik jednej nogi (noga 0..3 jak w NOGI_CONFIG)
int pico_przekaznik_nogi(pico_t *p, int noga, int stan)
{
    char ramka[16];
    int nr = NOGI_CONFIG[noga].pico;

    if (p->fd[nr] == -1) { return 0; }

    int n = buduj_ramke_zasilanie(ramka, sizeof(ramka), NOGI_CONFIG[noga].lok, stan);
    if (n < 0 || n >= (int)sizeof(ramka)) { fprintf(stderr, "Pico %d: zla ramka przekaznika\n", nr); return KOD_BLAD_LACZA; }

    return wyslij_linie_lacze(p->fd[nr], ramka);
}

// Funkcja wlaczajaca/wylaczajaca przekaznik glowny (podlaczony do Pico 0)
int pico_przekaznik_glowny(pico_t *p, int stan)
{
    char ramka[16];

    if (p->fd[0] == -1) { return 0; }

    int n = buduj_ramke_zasilanie(ramka, sizeof(ramka), 2, stan);
    if (n < 0 || n >= (int)sizeof(ramka)) { fprintf(stderr, "Pico 0: zla ramka przekaznika glownego\n"); return KOD_BLAD_LACZA; }

    return wyslij_linie_lacze(p->fd[0], ramka);
}

// Funkcja zamieniajaca S[noga][serwo] na tablice [pico][kanal]
void pico_cel_z_s(const double S[LICZBA_NOG][3], double cel[LICZBA_PICO][KANALY_PICO])
{
    for (int n = 0; n < LICZBA_NOG; n++)
    {
        for (int s = 0; s < 3; s++)
        {
            cel[NOGI_CONFIG[n].pico][3 * NOGI_CONFIG[n].lok + s] = S[n][s];
        }
    }
}

// Wysyla pojedyncza komende S na kanal Pico
static int wyslij_s(pico_t *p, int pico, int kanal, double kat)
{
    char ramka[32];

    int n = buduj_ramke_kat(ramka, sizeof(ramka), kanal, (float)kat);
    if (n < 0 || n >= (int)sizeof(ramka)) { fprintf(stderr, "Pico %d: zla ramka kata (kanal %d)\n", pico, kanal); return KOD_BLAD_LACZA; }

    p->noga_gotowa[pico][kanal / 3] = 0;

    return wyslij_linie_lacze(p->fd[pico], ramka);
}

// Funkcja jadaca do celu
int pico_ruch_odcinek(pico_t *p, const double cel[LICZBA_PICO][KANALY_PICO], double predkosc, kontrola_fn kontrola, void *ctx)
{
    double start_s[LICZBA_PICO][KANALY_PICO];
    double najwieksza = 0.0;

    for (int i = 0; i < LICZBA_PICO; i++)
    {
        for (int k = 0; k < KANALY_PICO; k++)
        {
            start_s[i][k] = p->aktualne[i][k];
            if (p->fd[i] != -1) { najwieksza = fmax(najwieksza, fabs(cel[i][k] - start_s[i][k])); }
        }
    }

    if (najwieksza > 0.01)
    {
        double czas = najwieksza / predkosc;
        int n = (int)lround(czas / OKRES_RUCHU_S);
        if (n < 1) { n = 1; }

        double start = teraz();
        for (int krok = 1; krok <= n; krok++)
        {
            double u = (double)krok / n;

            for (int i = 0; i < LICZBA_PICO; i++)
            {
                if (p->fd[i] == -1) { continue; }

                for (int k = 0; k < KANALY_PICO; k++)
                {
                    double s = start_s[i][k] + u * (cel[i][k] - start_s[i][k]);
                    if (wyslij_s(p, i, k, s) == -1) { return -1; }
                    p->aktualne[i][k] = s;
                }
            }

            double do_konca = start + krok * czas / n - teraz();
            int kk = pico_czekaj(p, do_konca > 0 ? do_konca : 0.0, kontrola, ctx);
            if (kk != 0) { return kk; }
        }
    }

    return 0;
}

// Funkcja jadaca do celu i czekajaca na koniec ruchu
int pico_ruch(pico_t *p, const double cel[LICZBA_PICO][KANALY_PICO], double predkosc, kontrola_fn kontrola, void *ctx)
{
    int k = pico_ruch_odcinek(p, cel, predkosc, kontrola, ctx);
    if (k != 0) { return k; }

    return pico_czekaj(p, 0.3, kontrola, ctx);
}

// Funkcja czekajaca az pico zglosi, ze noga doszla do celu
int pico_czekaj_na_noge(pico_t *p, int noga, double limit_s)
{
    int nr = NOGI_CONFIG[noga].pico;
    int lok = NOGI_CONFIG[noga].lok;
    double koniec = teraz() + limit_s;

    while (!p->noga_gotowa[nr][lok])
    {
        if (teraz() > koniec)
        {
            fprintf(stderr, "Pico %d: brak zgloszenia, ze noga %s doszla do celu\n", nr, SKROT_NOGI[noga]);
            return KOD_BLAD_LACZA;
        }

        int k = pico_czekaj(p, 0.02, NULL, NULL);
        if (k != 0) { return k; }
    }

    return 0;
}

// Funkcja wysylajaca od razu katy S jednej nogi (bez interpolacji, plynny ruch robi rampa na Pico)
int pico_wyslij_noge(pico_t *p, int noga, const double S[3])
{
    int nr = NOGI_CONFIG[noga].pico;

    if (p->fd[nr] == -1) { return 0; }

    for (int s = 0; s < 3; s++)
    {
        int kanal = 3 * NOGI_CONFIG[noga].lok + s;
        if (wyslij_s(p, nr, kanal, S[s]) != 0) { return KOD_BLAD_LACZA; }
        p->aktualne[nr][kanal] = S[s];
    }

    return 0;
}