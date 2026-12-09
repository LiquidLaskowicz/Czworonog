// Biblioteki
#include "robot.h"
#include <math.h>
#include <stdio.h>

// Funkcja zapisujaca polozenia stop z jednej sprawdzonej ramki do zakresow
static void zakres_dodaj(robot_t *r, const wynik_stanu_t *w)
{
    for (int n = 0; n < LICZBA_NOG; n++)
    {
        double x = w->stopa[n][0];
        double y = w->stopa[n][1];
        double *z = r->zakres[n];

        if (!r->zakres_ok) { z[0] = z[1] = x; z[2] = z[3] = y; }
        else { z[0] = fmin(z[0], x); z[1] = fmax(z[1], x); z[2] = fmin(z[2], y); z[3] = fmax(z[3], y); }
    }

    r->zakres_ok = 1;
}

// Funkcja ustawiajaca wartosci domyslne i sprawdzajaca poze stania
int robot_init(robot_t *r)
{
    if (!model_init(&r->model))
    {
        snprintf(r->opis_bledu, sizeof(r->opis_bledu), "poza stania poza zasiegiem nogi");
        return -1;
    }

    for (int i = 0; i < LICZBA_PICO; i++) { r->pico.fd[i] = -1; r->pico.dlugosc[i] = 0; }
    r->pico.przy_czekaniu = NULL;
    r->pico.przy_czekaniu_ctx = NULL;
    r->pico.przerwij = NULL;

    r->imu = NULL;
    stan_zeruj(&r->stan);
    r->cog[0] = 0.0;
    r->cog[1] = 0.0;
    r->podkrok = 10.0;
    r->predkosc = 10.0;
    r->margines_min = 0.010;
    r->scisle = 0;
    r->tylko_sprawdz = 0;
    r->ostrzegaj = 0;
    r->licznik = 0;
    r->kontrola = NULL;
    r->kontrola_ctx = NULL;
    r->najgorszy_margines = NAN;
    r->zakres_ok = 0;
    r->opis_bledu[0] = '\0';

    wynik_stanu_t w;
    char opis[128];
    if (stan_sprawdz(&r->model, &r->stan, r->cog, &w, opis, sizeof(opis)) != STAN_OK)
    {
        snprintf(r->opis_bledu, sizeof(r->opis_bledu), "poza stania: %s", opis);
        return -1;
    }
    zakres_dodaj(r, &w);

    return 0;
}

// Funkcja sprawdzajaca jedna ramke: stan_sprawdz + margines stabilnosci
static stan_blad_t sprawdz_ramke(const robot_t *r, const stan_t *ramka, wynik_stanu_t *w, char *opis, size_t rozmiar)
{
    stan_blad_t b = stan_sprawdz(&r->model, ramka, r->cog, w, opis, rozmiar);
    if (b != STAN_OK) { return b; }

    const char *noga = w->w_powietrzu >= 0 ? SKROT_NOGI[w->w_powietrzu] : "-";

    if (isnan(w->margines))
    {
        snprintf(opis, rozmiar, "srodek ciezkosci poza bezpiecznym obszarem podparcia (brak wielokata podparcia, w powietrzu noga %s)", noga);
        return STAN_POZA_OBSZAREM;
    }

    if (r->scisle && w->margines < r->margines_min)
    {
        snprintf(opis, rozmiar, "srodek ciezkosci poza bezpiecznym obszarem podparcia (margines %.0f mm < %.0f mm, w powietrzu noga %s)", w->margines * 1000, r->margines_min * 1000, noga);
        return STAN_POZA_OBSZAREM;
    }

    return STAN_OK;
}

// Funkcja przejezdzajaca od biezacego stanu do 'nowy'
int robot_etap(robot_t *r, const char *nazwa, const stan_t *nowy, double predkosc, int cicho)
{
    if (!cicho) { r->licznik++; }
    int nr = r->licznik;

    int k = stan_liczba_ramek(&r->stan, nowy, r->podkrok);
    double najgorszy = INFINITY;
    int noga_najgorsza = -1;

    for (int i = 1; i <= k; i++)
    {
        stan_t ramka;
        wynik_stanu_t w;
        char opis[128];

        stan_interpoluj(&r->stan, nowy, (double)i / k, &ramka);
        if (sprawdz_ramke(r, &ramka, &w, opis, sizeof(opis)) != STAN_OK)
        {
            snprintf(r->opis_bledu, sizeof(r->opis_bledu), "faza '%s': %s", nazwa, opis);

            if (r->tylko_sprawdz)
            {
                printf("[%d] %s   <-- POZA OBSZAREM: %s\n", nr, nazwa, opis);
                r->stan = *nowy;
            }

            return ROBOT_BLAD_STANU;
        }

        zakres_dodaj(r, &w);
        if (w.margines < najgorszy) { najgorszy = w.margines; noga_najgorsza = w.w_powietrzu; }
    }

    r->najgorszy_margines = najgorszy;
    if (!cicho) { printf("[%d] %s\n", nr, nazwa); }
    if (r->ostrzegaj && !cicho && najgorszy < r->margines_min)
    {
        printf("   UWAGA: margines stabilnosci %.0f mm < %.0f mm (w powietrzu noga %s)\n", najgorszy * 1000, r->margines_min * 1000, noga_najgorsza >= 0 ? SKROT_NOGI[noga_najgorsza] : "-");
    }

    if (r->tylko_sprawdz)
    {
        r->stan = *nowy;
        return ROBOT_OK;
    }

    if (r->imu != NULL) { snprintf(r->imu->etykieta, sizeof(r->imu->etykieta), "f%d", nr); }

    double v = predkosc > 0.0 ? predkosc : r->predkosc;
    for (int i = 1; i <= k; i++)
    {
        stan_t ramka;
        double S[LICZBA_NOG][3];
        double cel[LICZBA_PICO][KANALY_PICO];

        stan_interpoluj(&r->stan, nowy, (double)i / k, &ramka);
        for (int n = 0; n < LICZBA_NOG; n++)
        {
            if (!model_cel_nogi(&r->model, n, &ramka, S[n])) { return ROBOT_BLAD_STANU; }
        }
        pico_cel_z_s(S, cel);

        int c = pico_ruch_odcinek(&r->pico, cel, v, r->kontrola, r->kontrola_ctx);
        if (c != 0) { return c; }
    }

    int c = pico_czekaj(&r->pico, 0.3, r->kontrola, r->kontrola_ctx);
    if (c != 0) { return c; }

    r->stan = *nowy;
    return ROBOT_OK;
}