// Biblioteki
#include "sprawdz.h"
#include "kinematyka.h"
#include "stabilnosc.h"
#include <math.h>
#include <stdio.h>

// Definicje parametrow
#define ZERO_S_UDO 90.0

const int BIODRO[LICZBA_NOG][2] = {{1, 1}, {1, -1}, {-1, 1}, {-1, -1}};

// Polozenie stopy w ukladzie korpusu
void stopa_w_korpusie(int noga, double x_mm, double bark_u, double bark_zero, double wynik[2])
{
    wynik[0] = BIODRO[noga][0] * ROZSTAW_L / 2 + x_mm / 1000.0;
    wynik[1] = BIODRO[noga][1] * (ROZSTAW_W / 2 + WYSOKOSC_BARK_STOPA * tan((bark_u - bark_zero) * (PI / 180.0)));
}

// Funkcja sprawdzajaca katy S jednej nogi: zakres serwa i ruch barku wokol pozy, obszar dozwolony stopy
stan_blad_t noga_sprawdz(int n, const double S[3], double stopa[2], char *opis, size_t rozmiar)
{
    const noga_config_t *c = &NOGI_CONFIG[n];
    double u_bark = c->znak[SERWO_BARK] * S[SERWO_BARK];

    if (fabs(S[SERWO_BARK]) > LIMIT_PROGRAMOWY_DEG)
    {
        snprintf(opis, rozmiar, "noga %s bark: S=%.1f poza zakresem serwa +-%g", SKROT_NOGI[n], S[SERWO_BARK], LIMIT_PROGRAMOWY_DEG);
        return STAN_LIMIT_BARKU;
    }
    if (fabs(u_bark - c->poza[SERWO_BARK]) > LIMIT_BARKU_DEG)
    {
        snprintf(opis, rozmiar, "noga %s bark: %+.1f st. od pozy stania (limit +-%g)", SKROT_NOGI[n], u_bark - c->poza[SERWO_BARK], LIMIT_BARKU_DEG);
        return STAN_LIMIT_BARKU;
    }

    double u_f = c->znak[SERWO_UDO_F] * (S[SERWO_UDO_F] - ZERO_S_UDO);
    double u_t = c->znak[SERWO_UDO_T] * (S[SERWO_UDO_T] - ZERO_S_UDO);

    double al, ar, x, y;
    kin_alfy_z_u(n, u_f, u_t, &al, &ar);
    kin_pr(al, ar, &x, &y);

    double uf, ut;
    kin_powod_t powod;
    if (!kin_dozwolony(n, x, y, &uf, &ut, &powod))
    {
        snprintf(opis, rozmiar, "noga %s: stopa (%.0f; %.0f) mm poza obszarem: %s", SKROT_NOGI[n], x, y, kin_opis_powodu(powod));
        return STAN_POZA_OBSZAREM;
    }

    stopa[0] = x;
    stopa[1] = y;

    return STAN_OK;
}

// Funkcja sprawdzajaca jeden stan wszystkich czterech nog
stan_blad_t stan_sprawdz(const model_t *m, const stan_t *s, const double cog[2], wynik_stanu_t *w, char *opis, size_t rozmiar)
{
    double stopy[LICZBA_NOG][2];
    int podparcie[LICZBA_NOG];

    w->w_powietrzu = -1;
    for (int n = 0; n < LICZBA_NOG; n++)
    {
        if (s->podniesienie[n] > 0.5) { w->w_powietrzu = n; break; }
    }

    double S_wszystkie[LICZBA_NOG][3];
    for (int n = 0; n < LICZBA_NOG; n++)
    {
        if (!model_cel_nogi(m, n, s, S_wszystkie[n]))
        {
            snprintf(opis, rozmiar, "noga %s: punkt poza zasiegiem modelu", SKROT_NOGI[n]);
            return STAN_POZA_ZASIEGIEM;
        }
    }

    for (int n = 0; n < LICZBA_NOG; n++)
    {
        double stopa[2];
        stan_blad_t b = noga_sprawdz(n, S_wszystkie[n], stopa, opis, rozmiar);
        if (b != STAN_OK) { return b; }

        const noga_config_t *c = &NOGI_CONFIG[n];
        double u_bark = c->znak[SERWO_BARK] * S_wszystkie[n][SERWO_BARK];

        w->stopa[n][0] = stopa[0];
        w->stopa[n][1] = stopa[1];
        stopa_w_korpusie(n, stopa[0], u_bark, c->poza[SERWO_BARK], stopy[n]);
        podparcie[n] = (n != w->w_powietrzu);
    }

    w->margines = margines_stabilnosci((const double (*)[2])stopy, podparcie, cog);

    return STAN_OK;
}