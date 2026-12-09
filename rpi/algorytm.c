// Biblioteki
#include "algorytm.h"
#include "kinematyka.h"
#include "sprawdz.h"
#include <math.h>

// Definicje parametrow
#define ZERO_S_UDO 90.0

// Pomiar z test_cog.py
static const punkt_pomiaru_t POMIAR_TL[] = {{0.0, 4.0}, {20.0, 3.2}, {40.0, 2.4}, {60.0, 2.5}};
static const punkt_pomiaru_t POMIAR_PP[] = {{0.0, 3.0}, {20.0, 2.8}, {40.0, 2.9}, {60.0, 2.4}};

const pomiar_nogi_t POMIAR[LICZBA_NOG] =
{
    {NULL, 0},                     // PL
    {POMIAR_PP, 4},                // PP
    {POMIAR_TL, 4},                // TL
    {NULL, 0}                      // TP
};

// Liniowa interpolacja kata oderwania dla wychylenia t
double kat_z_pomiaru(const pomiar_nogi_t *p, double t)
{
    if (t <= p->punkty[0].t) { return p->punkty[0].kat; }

    for (int i = 1; i < p->ile; i++)
    {
        if (t <= p->punkty[i].t)
        {
            const punkt_pomiaru_t *a = &p->punkty[i - 1];
            const punkt_pomiaru_t *b = &p->punkty[i];
            return a->kat + (b->kat - a->kat) * (t - a->t) / (b->t - a->t);
        }
    }

    return p->punkty[p->ile - 1].kat;
}

// Zmiana przechylu na 1 mm wydluzenia nogi n przy pozostalych stojacych
void wzmocnienie(int n, double *roll, double *pitch)
{
    double X = BIODRO[n][0] * ROZSTAW_L / 2 * 1000.0;
    double Y = BIODRO[n][1] * ROZSTAW_W / 2 * 1000.0;
    double SX = 0.0;
    double SY = 0.0;

    for (int k = 0; k < LICZBA_NOG; k++)
    {
        SX += pow(BIODRO[k][0] * ROZSTAW_L / 2 * 1000.0, 2);
        SY += pow(BIODRO[k][1] * ROZSTAW_W / 2 * 1000.0, 2);
    }

    *roll = (Y / SY) * (180.0 / PI);
    *pitch = -(X / SX) * (180.0 / PI);
}

// Polozenie stop w ukladzie korpusu
void stopy_nominalne(const model_t *m, double stopy[LICZBA_NOG][2])
{
    stan_t zero;
    stan_zeruj(&zero);

    for (int n = 0; n < LICZBA_NOG; n++)
    {
        const noga_config_t *c = &NOGI_CONFIG[n];
        double S[3];
        model_cel_nogi(m, n, &zero, S);

        double u_bark = c->znak[SERWO_BARK] * S[SERWO_BARK];
        double u_f = c->znak[SERWO_UDO_F] * (S[SERWO_UDO_F] - ZERO_S_UDO);
        double u_t = c->znak[SERWO_UDO_T] * (S[SERWO_UDO_T] - ZERO_S_UDO);

        double al, ar, x, y, p[2];
        kin_alfy_z_u(n, u_f, u_t, &al, &ar);
        kin_pr(al, ar, &x, &y);
        stopa_w_korpusie(n, x, u_bark, c->poza[SERWO_BARK], p);

        stopy[n][0] = p[0] * 1000.0;
        stopy[n][1] = p[1] * 1000.0;
    }
}

// Jednostkowa normalna do prostej granicznej nogi
void normalna_ku_a(const double stopy[LICZBA_NOG][2], int d, double *nx, double *ny)
{
    int a = 3 - d;
    int u = -1;
    int v = -1;

    for (int k = 0; k < LICZBA_NOG; k++)
    {
        if (k == d || k == a) { continue; }
        if (u == -1) { u = k; } else { v = k; }
    }

    double dx = stopy[v][0] - stopy[u][0];
    double dy = stopy[v][1] - stopy[u][1];
    double dl = hypot(dx, dy);

    *nx = -dy / dl;
    *ny = dx / dl;

    if ((*nx) * (stopy[a][0] - stopy[u][0]) + (*ny) * (stopy[a][1] - stopy[u][1]) < 0)
    {
        *nx = -(*nx);
        *ny = -(*ny);
    }
}