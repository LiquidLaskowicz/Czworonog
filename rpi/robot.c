// Biblioteki
#include "robot.h"
#include <math.h>
#include <stdio.h>

// Funkcja ustawiajaca wartosci domyslne i sprawdzajaca poze stania
int robot_init(robot_t *r)
{
    if (!model_init(&r->model))
    {
        snprintf(r->opis_bledu, sizeof(r->opis_bledu), "poza stania poza zasiegiem nogi");
        return -1;
    }

    r->imu = NULL;
    stan_zeruj(&r->stan);
    r->cog[0] = 0.0;
    r->cog[1] = 0.0;
    r->podkrok = 10.0;
    r->predkosc = 10.0;
    r->kontrola = NULL;
    r->kontrola_ctx = NULL;
    r->opis_bledu[0] = '\0';

    wynik_stanu_t w;
    char opis[128];
    if (stan_sprawdz(&r->model, &r->stan, r->cog, &w, opis, sizeof(opis)) != STAN_OK)
    {
        snprintf(r->opis_bledu, sizeof(r->opis_bledu), "poza stania: %s", opis);
        return -1;
    }

    return 0;
}

// Funkcja sprawdzajaca jedna ramke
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

    return STAN_OK;
}

// Funkcja przejezdzajaca od biezacego stanu do nowego
int robot_etap(robot_t *r, const char *nazwa, const stan_t *nowy, double predkosc)
{
    int k = stan_liczba_ramek(&r->stan, nowy, r->podkrok);

    for (int i = 1; i <= k; i++)
    {
        stan_t ramka;
        wynik_stanu_t w;
        char opis[128];

        stan_interpoluj(&r->stan, nowy, (double)i / k, &ramka);
        if (sprawdz_ramke(r, &ramka, &w, opis, sizeof(opis)) != STAN_OK)
        {
            snprintf(r->opis_bledu, sizeof(r->opis_bledu), "faza '%s': %s", nazwa, opis);
            return ROBOT_BLAD_STANU;
        }
    }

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