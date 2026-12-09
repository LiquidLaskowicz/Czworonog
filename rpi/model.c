// Biblioteki
#include "model.h"
#include "kinematyka.h"
#include <math.h>

// Definicje parametrow
#define C_BARK_STOPA 0.16

// Deklaracje funkcji
static const double ZERO_S[3] = {0.0, 90.0, 90.0};
static const int STRONA[LICZBA_NOG] = {1, -1, 1, -1};
static const double PRZESUNIECIE_MM[LICZBA_NOG] = {-24.1, -24.1, 24.1, 24.1};

// Funkcja zerujaca stan
void stan_zeruj(stan_t *s)
{
    s->przechylenie = 0.0;

    for (int i = 0; i < LICZBA_NOG; i++)
    {
        s->x[i] = 0.0;
        s->podniesienie[i] = 0.0;
        s->skrocenie_nogi[i] = 0.0;
    }
}

// Funkcja liczaca dane kazdej nogi z zapisanej pozy stania
int model_init(model_t *m)
{
    for (int n = 0; n < LICZBA_NOG; n++)
    {
        const noga_config_t *c = &NOGI_CONFIG[n];
        noga_model_t *nm = &m->noga[n];

        double al, ar;
        kin_alfy_z_u(n, c->poza[SERWO_UDO_F], c->poza[SERWO_UDO_T], &al, &ar);
        kin_pr(al, ar, &nm->x0, &nm->y0);

        kin_powod_t powod;
        kin_dozwolony(n, nm->x0, nm->y0, &nm->uf0, &nm->ut0, &powod);
        if (isnan(nm->uf0)) { return 0; }

        nm->beta0 = (c->poza[SERWO_BARK] - c->zero[SERWO_BARK]) * (PI / 180.0);
        nm->off = PRZESUNIECIE_MM[n] / 1000.0;
        nm->v0 = nm->y0 / 1000.0 * cos(nm->beta0) - nm->off * sin(nm->beta0);

        for (int s = 0; s < 3; s++) { nm->poza_s[s] = ZERO_S[s] + c->znak[s] * c->poza[s]; }

        m->kor[n][0] = 0.0;
        m->kor[n][1] = 0.0;
    }

    return 1;
}

// Funkcja liczaca komendy S jednej nogi dla zadanego stanu
int model_cel_nogi(const model_t *m, int noga, const stan_t *s, double S[3])
{
    const noga_config_t *c = &NOGI_CONFIG[noga];
    const noga_model_t *nm = &m->noga[noga];

    double beta = atan(tan(nm->beta0) + STRONA[noga] * s->przechylenie / 1000.0 / (nm->v0 + C_BARK_STOPA));
    double y = (nm->v0 + nm->off * sin(beta)) / cos(beta) * 1000.0 - s->podniesienie[noga] - s->skrocenie_nogi[noga] + m->kor[noga][1];
    double x = nm->x0 + s->x[noga] + m->kor[noga][0];

    double uf, ut;
    kin_powod_t powod;
    kin_dozwolony(noga, x, y, &uf, &ut, &powod);
    if (isnan(uf)) { return 0; }

    double u_bark = c->zero[SERWO_BARK] + beta * (180.0 / PI);

    S[SERWO_BARK] = ZERO_S[SERWO_BARK] + c->znak[SERWO_BARK] * u_bark;
    S[SERWO_UDO_F] = nm->poza_s[SERWO_UDO_F] + c->znak[SERWO_UDO_F] * (uf - nm->uf0);
    S[SERWO_UDO_T] = nm->poza_s[SERWO_UDO_T] + c->znak[SERWO_UDO_T] * (ut - nm->ut0);

    return 1;
}

// Najwieksza zmiana ktorejkolwiek wielkosci stanu miedzy a i b
double stan_zmiana(const stan_t *a, const stan_t *b)
{
    double zmiana = fabs(b->przechylenie - a->przechylenie);

    for (int i = 0; i < LICZBA_NOG; i++)
    {
        zmiana = fmax(zmiana, fabs(b->x[i] - a->x[i]));
        zmiana = fmax(zmiana, fabs(b->podniesienie[i] - a->podniesienie[i]));
        zmiana = fmax(zmiana, fabs(b->skrocenie_nogi[i] - a->skrocenie_nogi[i]));
    }

    return zmiana;
}

// Na ile ramek podzielic przejazd z a do b
int stan_liczba_ramek(const stan_t *a, const stan_t *b, double podkrok)
{
    int k = (int)ceil(stan_zmiana(a, b) / podkrok);

    return k < 1 ? 1 : k;
}

// Stan posredni
void stan_interpoluj(const stan_t *a, const stan_t *b, double u, stan_t *wynik)
{
    wynik->przechylenie = a->przechylenie + u * (b->przechylenie - a->przechylenie);

    for (int i = 0; i < LICZBA_NOG; i++)
    {
        wynik->x[i] = a->x[i] + u * (b->x[i] - a->x[i]);
        wynik->podniesienie[i] = a->podniesienie[i] + u * (b->podniesienie[i] - a->podniesienie[i]);
        wynik->skrocenie_nogi[i] = a->skrocenie_nogi[i] + u * (b->skrocenie_nogi[i] - a->skrocenie_nogi[i]);
    }
}