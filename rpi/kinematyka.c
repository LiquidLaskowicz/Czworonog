// Biblioteki
#include "kinematyka.h"
#include <math.h>
#include "nogi_config.h"

// Zmienne
static double kat_dom_F;
static double kat_dom_B;
static double kat_dom_lydka;
static const double PRZESUNIECIE_PLASZCZYZNY[4] = 
{
    -0.0241,
    -0.0241,
     0.0241,
     0.0241
};
static const int ZNAK[4] =
{
     1,
    -1,
    -1,
     1
};

// Deklaracje funkcji
static double zawin_kat(double a);
static int punkt_kolana(double hu, double ju, double jw, double na_zewnatrz, double *ku, double *kw);
void kinematyka_init(void);
static int kin_pozycja_nogi(int noga, double przechyl, double podniesienie, double *bark_rad, double *fh);
static double rad_na_stopnie(double rad);

// Funkcja zawijajaca kat do danego zakresu <-PI; PI>
static double zawin_kat(double a)
{
    while (a > PI) { a -= 2*PI; }
    while (a < -PI) { a += 2*PI; }

    return a;
}

// Funkcja wyznaczajaca punkt na przecieciu okregow zbudowanych na udzie i lydce
static int punkt_kolana(double hu, double ju, double jw, double na_zewnatrz, double *ku, double *kw)
{
    double du = ju - hu;
    double dw = jw;
    double d = sqrt(du*du + dw*dw);

    if (d > DLUGOSC_UDO + DLUGOSC_LYDKA - 1e-4 || d < fabs(DLUGOSC_LYDKA - DLUGOSC_UDO)+ 1e-4) { return 0; }

    double l = (DLUGOSC_UDO * DLUGOSC_UDO - DLUGOSC_LYDKA * DLUGOSC_LYDKA + d * d) / (2*d);
    double h = sqrt(fmax(0, DLUGOSC_UDO * DLUGOSC_UDO - l * l));
    double eu = du / d;
    double ew = dw / d;

    double P_u = hu + l * eu;
    double P_w = l * ew;

    double c1u = P_u - h * ew;
    double c1w = P_w + h * eu;
    double c2u = P_u + h * ew;
    double c2w = P_w - h * eu;

    if ((c1u - c2u) * na_zewnatrz > 0) {*ku = c1u; *kw = c1w; }
    else {*ku = c2u; *kw = c2w; }

    return 1;
}

// Funkcja inizjalizujaca polozenie konczyn
void kinematyka_init(void)
{
    double huf = POLOWA_ROZSTAWU_SERW_UDO;
    double zluf = ZLACZE_LYDKI_U;
    double zlwf = ZLACZE_LYDKI_W;
    double na_zewnatrzf = 1.0;
    double kFu;
    double kFw;

    punkt_kolana(huf, zluf, zlwf, na_zewnatrzf, &kFu, &kFw);

    double hub = -POLOWA_ROZSTAWU_SERW_UDO;
    double zlub = ZLACZE_LYDKI_U;
    double zlwb = ZLACZE_LYDKI_W;
    double na_zewnatrzb = -1.0;
    double kBu;
    double kBw;

    punkt_kolana(hub, zlub, zlwb, na_zewnatrzb, &kBu, &kBw);


    kat_dom_F = atan2(kFw, kFu - POLOWA_ROZSTAWU_SERW_UDO);
    kat_dom_B = atan2(kBw, kBu + POLOWA_ROZSTAWU_SERW_UDO);
    kat_dom_lydka = atan2(ZLACZE_LYDKI_W - kFw, ZLACZE_LYDKI_U - kFu);
}

// Funkcja liczaca kinematyke odwrotna
int kin_odw_noga(double fu, double fw, double *thF, double *thB)
{
    double Ju = fu - STOPA_PRZES_U;
    double Jw = fw - STOPA_PRZES_W;
    double kFu;
    double kFw;
    double kBu;
    double kBw;

    int pk;

    for (int it = 0; it < 3; it++)
    {
        pk = punkt_kolana(POLOWA_ROZSTAWU_SERW_UDO, Ju, Jw, 1.0, &kFu, &kFw);
        if (!pk) { return 0; }

        double d = atan2(Jw - kFw, Ju - kFu) - kat_dom_lydka;

        Ju = fu - (STOPA_PRZES_U * cos(d) - STOPA_PRZES_W * sin(d));
        Jw = fw - (STOPA_PRZES_U * sin(d) + STOPA_PRZES_W * cos(d));
    }

    pk = punkt_kolana(POLOWA_ROZSTAWU_SERW_UDO, Ju, Jw, 1, &kFu, &kFw);
    if (!pk) { return 0; }
    pk = punkt_kolana(-POLOWA_ROZSTAWU_SERW_UDO, Ju, Jw, -1, &kBu, &kBw);
    if (!pk) { return 0; }

    *thF = zawin_kat(atan2(kFw, kFu - POLOWA_ROZSTAWU_SERW_UDO) - kat_dom_F);
    *thB = zawin_kat(atan2(kBw, kBu + POLOWA_ROZSTAWU_SERW_UDO) - kat_dom_B);

    return 1;
}

// Funkcja liczy kat barku i wysokosc stopy dla zadanego przechylu ciala i podniesienia nogi
static int kin_pozycja_nogi(int noga, double przechyl, double podniesienie, double *bark_rad, double *fh)
{
    if (noga < 0 || noga > 3 ) { return 0; }

    double przesuniecie;
    if (noga == 0 || noga == 2) { przesuniecie = przechyl; }
    else { przesuniecie = -przechyl; }
    *bark_rad = atan(przesuniecie / WYSOKOSC_BARK_STOPA);

    double zp = ((-WYSOKOSC_BARK_STOPA - PRZESUNIECIE_PLASZCZYZNY[noga] * sin(*bark_rad)) / cos(*bark_rad));
    *fh = zp + LINIA_BIODER_NAD_BARKIEM + podniesienie + ZAPAS_WYSOKOSCI;

    return 1;
}

static double rad_na_stopnie(double rad)
{
    return rad * (180 / PI);
}

// Funkcja liczy katy serw jednej nogi dla zadanego przechylu i podniesienia
int kin_nogi_serwa(int noga, double przechyl, double podniesienie, double *bark_deg, double *udo_F_deg, double *udo_B_deg, double przod)
{
    double bark_rad;
    double fh;
    double thF;
    double thB;

    int pk = kin_pozycja_nogi(noga, przechyl, podniesienie, &bark_rad, &fh);
    if (!pk) { return 0; }

    int ok = kin_odw_noga(przod, fh, &thF, &thB);
    if (!ok) { return 0; }

    *bark_deg = ZNAK[noga] * rad_na_stopnie(bark_rad);
    *udo_F_deg = OFFSET_UDA_DEG + ZNAK[noga] * rad_na_stopnie(thF);
    *udo_B_deg = OFFSET_UDA_DEG + ZNAK[noga] * rad_na_stopnie(thB);

    return 1;
}

// Wylicza kat w stopniach z cosinusa
static double arccos_deg(double v)
{
    if (v > 1.0) { v = 1.0; }
    if (v < -1.0) { v = -1.0; }

    return acos(v) * (180.0 / PI);
}

// Funkcja liczaca polozenie lokci
void kin_lokcie(double al, double ar, double el[2], double er[2])
{
    double alr = al * (PI / 180.0);
    double arr = ar * (PI / 180.0);

    el[0] = -MODEL_NOGI.rozst_serw / 2 - MODEL_NOGI.udo_dlug * cos(alr);
    el[1] = MODEL_NOGI.udo_dlug * sin(alr);
    er[0] = MODEL_NOGI.rozst_serw / 2 + MODEL_NOGI.udo_dlug * cos(arr);
    er[1] = MODEL_NOGI.udo_dlug * sin(arr);
}

// Kinematyka prosta
void kin_pr(double al, double ar, double *x, double *y)
{
    double el[2];
    double er[2];
    kin_lokcie(al, ar, el, er);

    double vx = er[0] - el[0];
    double vy = er[1] - el[1];
    double d = hypot(vx, vy);
    double mx = (el[0] + er[0]) / 2;
    double my = (el[1] + er[1]) / 2;
    double h = sqrt(fmax(0.0, MODEL_NOGI.lydka_dlug * MODEL_NOGI.lydka_dlug - (d / 2) * (d / 2)));
    double nx = -vy / d;
    double ny = vx / d;

    double c1x = mx + h * nx;
    double c1y = my + h * ny;
    double c2x = mx - h * nx;
    double c2y = my - h * ny;

    if (c1y > c2y) { *x = c1x; *y = c1y; }
    else { *x = c2x; *y = c2y; }
}

// Kat przy stopie
double kin_kat_stopy(double al, double ar)
{
    double el[2];
    double er[2];
    kin_lokcie(al, ar, el, er);

    double d = hypot(er[0] - el[0], er[1] - el[1]);

    return arccos_deg(1 - d * d / (2 * MODEL_NOGI.lydka_dlug * MODEL_NOGI.lydka_dlug));
}

// Kat programu serw ud -> kat geometryczny uda
void kin_alfy_z_u(int noga, double uf, double ut, double *al, double *ar)
{
    *al = 90.0 + NOGI_CONFIG[noga].pion_t - ut;
    *ar = 90.0 + NOGI_CONFIG[noga].pion_f - uf;
}

// Katy ud na katy programu
void kin_u_z_alfy(int noga, double al, double ar, double *uf, double *ut)
{
    *uf = 90.0 + NOGI_CONFIG[noga].pion_f - ar;
    *ut = 90.0 + NOGI_CONFIG[noga].pion_t - al;
}

// Dopuszczalny zakres kata przy stopie
static void granice_stopy(int noga, double *dol, double *gora)
{
    *dol = MODEL_NOGI.min_stopa;
    *gora = MODEL_NOGI.max_stopa;

    for (int i = 0; i < NOGI_CONFIG[noga].n_scisk; i++)
    {
        const scisk_t *s = &NOGI_CONFIG[noga].scisk[i];
        double al, ar;
        kin_alfy_z_u(noga, s->u_f, s->u_t, &al, &ar);
        double k = kin_kat_stopy(al, ar);

        if (s->rodzaj_min) { *dol = fmax(*dol, k + ZAPAS_STOPY_DEG); }
        else { *gora = fmin(*gora, k - ZAPAS_STOPY_DEG); }
    }
}

// Zakres kata programu serwa
static void zakres_serwa(int noga, int serwo, double *dol, double *gora)
{
    if (serwo == SERWO_BARK)
    {
        *dol = -LIMIT_PROGRAMOWY_DEG;
        *gora = LIMIT_PROGRAMOWY_DEG;
        return;
    }

    double lo = -LIMIT_PROGRAMOWY_DEG;
    double hi = LIMIT_PROGRAMOWY_DEG;

    if (NOGI_CONFIG[noga].min[serwo] < BRAK_LIMITU) { lo = fmax(lo, NOGI_CONFIG[noga].min[serwo]); }
    if (NOGI_CONFIG[noga].max[serwo] < BRAK_LIMITU) { hi = fmin(hi, NOGI_CONFIG[noga].max[serwo]); }

    *dol = lo + MARGINES_ZAKRESU_DEG;
    *gora = hi - MARGINES_ZAKRESU_DEG;
}

// Sprawdza, czy dla katow alfa i punktu stopy noga miesci sie w dozwolonym obszarze
static kin_powod_t powod_alfy(int noga, double al, double ar, double x, double y)
{
    double A = MODEL_NOGI.udo_dlug;
    double B = MODEL_NOGI.lydka_dlug;
    double C = MODEL_NOGI.rozst_serw;

    if (!(MODEL_NOGI.alfa_min <= al && al <= MODEL_NOGI.alfa_max && MODEL_NOGI.alfa_min <= ar && ar <= MODEL_NOGI.alfa_max)) { return KIN_LIMIT_ALFA; }

    double uf, ut;
    kin_u_z_alfy(noga, al, ar, &uf, &ut);

    double dol, gora;
    zakres_serwa(noga, SERWO_UDO_F, &dol, &gora);
    if (!(dol <= uf && uf <= gora)) { return KIN_ZAKRES_UDA_F; }
    zakres_serwa(noga, SERWO_UDO_T, &dol, &gora);
    if (!(dol <= ut && ut <= gora)) { return KIN_ZAKRES_UDA_T; }

    double el[2];
    double er[2];
    kin_lokcie(al, ar, el, er);

    double dx = er[0] - el[0];
    double dy = er[1] - el[1];
    double d = hypot(dx, dy);
    if (fabs(dx) < 1e-9 || d < 1e-9) { return KIN_PROSTA_NIEOKRESLONA; }

    double h = copysign(1.0, dx) * (dx * (y - el[1]) - dy * (x - el[0])) / d;
    if (h <= MODEL_NOGI.min_prosta_lokci) { return KIN_BLISKO_PROSTEJ_LOKCI; }

    double rl = hypot(x + C / 2, y);
    double rr = hypot(x - C / 2, y);
    double kl = arccos_deg((A * A + B * B - rl * rl) / (2 * A * B));
    double kr = arccos_deg((A * A + B * B - rr * rr) / (2 * A * B));
    if (fmin(kl, kr) < MODEL_NOGI.min_kolano) { return KIN_KOLANO; }

    double f = kin_kat_stopy(al, ar);
    double f_dol, f_gora;
    granice_stopy(noga, &f_dol, &f_gora);
    if (f < f_dol) { return KIN_STOPA_MIN; }
    if (f > f_gora) { return KIN_STOPA_MAX; }

    return KIN_OK;
}

// Kinematyka odwrotna ze sprawdzeniem obszaru
int kin_dozwolony(int noga, double x, double y, double *uf, double *ut, kin_powod_t *powod)
{
    double A = MODEL_NOGI.udo_dlug;
    double B = MODEL_NOGI.lydka_dlug;
    double C = MODEL_NOGI.rozst_serw;

    *uf = NAN;
    *ut = NAN;

    if (y <= 0) { *powod = KIN_Y_NIEDODATNIE; return 0; }

    double rl = hypot(x + C / 2, y);
    double rr = hypot(x - C / 2, y);
    if (!(fabs(A - B) <= rl && rl <= A + B && fabs(A - B) <= rr && rr <= A + B)) { *powod = KIN_POZA_ZASIEGIEM; return 0; }

    double bl = arccos_deg((A * A + rl * rl - B * B) / (2 * A * rl));
    double br = arccos_deg((A * A + rr * rr - B * B) / (2 * A * rr));
    double al = 180.0 - atan2(y, x + C / 2) * (180.0 / PI) - bl;
    double ar = 180.0 - atan2(y, C / 2 - x) * (180.0 / PI) - br;

    kin_u_z_alfy(noga, al, ar, uf, ut);
    *powod = powod_alfy(noga, al, ar, x, y);

    return *powod == KIN_OK;
}

// Powod odrzucenia punktu
const char *kin_opis_powodu(kin_powod_t powod)
{
    switch (powod)
    {
        case KIN_OK: return "ok";
        case KIN_Y_NIEDODATNIE: return "y <= 0";
        case KIN_POZA_ZASIEGIEM: return "poza zasiegiem czlonow A i B";
        case KIN_LIMIT_ALFA: return "limit kata alfa uda";
        case KIN_ZAKRES_UDA_F: return "zakres serwa uda F";
        case KIN_ZAKRES_UDA_T: return "zakres serwa uda T";
        case KIN_PROSTA_NIEOKRESLONA: return "prosta lokci nieokreslona";
        case KIN_BLISKO_PROSTEJ_LOKCI: return "stopa za blisko prostej lokci";
        case KIN_KOLANO: return "kat w kolanie za maly";
        case KIN_STOPA_MIN: return "kat przy stopie za maly";
        case KIN_STOPA_MAX: return "kat przy stopie za duzy";
    }

    return "nieznany powod";
}