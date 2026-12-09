// Biblioteki
#include "krok5.h"
#include <math.h>
#include <stdio.h>
#include <time.h>

// Aktualny czas w sekundach
static double teraz(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);

    return t.tv_sec + t.tv_nsec / 1e9;
}

// Parametry kazdej nogi PRZENOSZONEJ (tabela NOGI z krok5.py); klucz = noga unoszona, NAN = wartosc ogolna
// wychyl: wychylenie korpusu po skosie ku nodze po przekatnej [mm], max_h: jak gleboko wolno siasc nodze po przekatnej [mm]
const noga_param_t NOGI_PARAM[LICZBA_NOG] =
{
    {NAN, 40.0, NAN, NAN, 40.0},   // PL (siada na TP)
    {NAN, NAN, NAN, NAN, NAN},     // PP (siada na TL)
    {NAN, NAN, NAN, NAN, NAN},     // TL (siada na PP)
    {NAN, NAN, NAN, NAN, NAN}      // TP (siada na PL)
};

// Funkcja ustawiajaca parametry domyslne (jak domyslne opcje krok5.py)
void chod_param_domyslne(chod_param_t *p)
{
    p->cykle = 1;
    p->dlugosc = 50.0;
    p->unies = 40.0;
    p->kat = 3.0;
    p->max_h = 30.0;
    p->start_ulamek = 0.25;
    p->max_przyrost = 15.0;
    p->wypchnij = 0.5;
    p->wsp_modelu = 0.6;
    p->luz = 0.0;
    p->predkosc = 6.0;
    p->predkosc_petla = 8.0;
    p->imu_prog = 6.0;
    p->imu_max = 10.0;
    p->imu_bezwzgl = 15.0;
    p->tol = 1.0;
    p->iter = 4;
    p->ustal = 1.0;
    p->max_krok = 8.0;
    p->max_kor = 15.0;
    p->min_krok = 3.0;
    p->przereg = 3.0;
    p->k_petla = 0.8;
    p->blad_rosnie = 1.0;
    p->poziom_4 = 0;
    p->kolejnosc[0] = 2;           // TL, PL, TP, PP
    p->kolejnosc[1] = 0;
    p->kolejnosc[2] = 3;
    p->kolejnosc[3] = 1;
    p->nadmiar = 0.0;
    p->kat_przod = NAN;
    p->kat_tyl = NAN;
    p->kontakt = 0.6;
    p->ostrozny = 1.5;
    p->przekr_kata = 2.5;
    p->bez_powrotu_start = 0;
    p->kontakt_krokow = 12;
    p->bok = 0.0;
    p->wychyl = 0.0;
    p->z_pomiaru = 0;
    p->wychyl_pom = 40.0;
    p->zapas_kata = 1.5;
}

// Funkcja liczaca parametry dla nogi n przenoszonej
// Pierwszenstwo: tabela NOGI_PARAM > pomiar (z_pomiaru) > kat_przod/kat_tyl > wartosci ogolne
noga_param_t chod_param_nogi(const chod_param_t *p, int n)
{
    noga_param_t w = {p->kat, p->max_h, p->wypchnij, p->bok, p->wychyl};
    const noga_param_t *z = &NOGI_PARAM[n];

    if (n < 2 && !isnan(p->kat_przod)) { w.kat = p->kat_przod; }
    else if (n >= 2 && !isnan(p->kat_tyl)) { w.kat = p->kat_tyl; }

    if (p->z_pomiaru && POMIAR[n].ile > 0)
    {
        double wy = isnan(z->wychyl) ? p->wychyl_pom : z->wychyl;
        if (isnan(z->wychyl)) { w.wychyl = wy; }
        if (isnan(z->kat)) { w.kat = kat_z_pomiaru(&POMIAR[n], wy) + p->zapas_kata; }
    }

    if (!isnan(z->kat)) { w.kat = z->kat; }
    if (!isnan(z->max_h)) { w.max_h = z->max_h; }
    if (!isnan(z->wypchnij)) { w.wypchnij = z->wypchnij; }
    if (!isnan(z->bok)) { w.bok = z->bok; }
    if (!isnan(z->wychyl)) { w.wychyl = z->wychyl; }

    return w;
}

// Funkcja ustawiajaca stan algorytmu przed startem
void chod_init(chod_t *c, robot_t *r)
{
    c->r = r;
    chod_param_domyslne(&c->p);
    c->ref[0] = 0.0;
    c->ref[1] = 0.0;
    for (int i = 0; i < LICZBA_NOG; i++) { c->kor0[i] = 0.0; }
    c->petla_ok = 1;
    c->komunikat[0] = '\0';
}

// Funkcja kontrolna IMU wolana w czasie ruchu; zwraca 0 albo KOD_PRZECHYL (z opisem)
int kontrola_imu_zero(void *ctx)
{
    kontrola_imu_t *k = (kontrola_imu_t *)ctx;
    double roll, pitch;

    if (imu_aktualny(k->imu, teraz(), &roll, &pitch) == -1)
    {
        snprintf(k->opis, k->rozmiar, "IMU: brak swiezych odczytow (czujnik odlaczony?)");
        return KOD_PRZECHYL;
    }

    if (fabs(roll - k->zero[0]) > k->bezwzgl || fabs(pitch - k->zero[1]) > k->bezwzgl)
    {
        snprintf(k->opis, k->rozmiar, "korpus przechylony wzgledem pozy stania: roll %+.1f, pitch %+.1f st. (limit %g)", roll - k->zero[0], pitch - k->zero[1], k->bezwzgl);
        return KOD_PRZECHYL;
    }

    if (fabs(roll - k->baza[0]) > k->prog || fabs(pitch - k->baza[1]) > k->prog)
    {
        snprintf(k->opis, k->rozmiar, "przechyl korpusu: roll %+.1f, pitch %+.1f st. (prog %g)", roll - k->baza[0], pitch - k->baza[1], k->prog);
        return KOD_PRZECHYL;
    }

    return 0;
}

// Kontrola IMU z podana baza i progiem; zero (poza stania) i limit bezwzgledny bierze z parametrow
// Bez IMU zwraca pusta kontrole
kontrola_t chod_kontrola(chod_t *c, kontrola_imu_t *bufor, const double baza[2], double prog)
{
    kontrola_t k = {NULL, NULL};
    if (c->r->imu == NULL) { return k; }

    bufor->imu = c->r->imu;
    bufor->baza[0] = baza[0];
    bufor->baza[1] = baza[1];
    bufor->prog = prog;
    bufor->bezwzgl = c->p.imu_bezwzgl;
    bufor->zero[0] = c->ref[0];
    bufor->zero[1] = c->ref[1];
    bufor->opis = c->komunikat;
    bufor->rozmiar = sizeof(c->komunikat);

    k.fn = kontrola_imu_zero;
    k.ctx = bufor;

    return k;
}

// Kontrola wzgledem pozy stania (baza = ref, prog = imu_max)
kontrola_t chod_kontrola_ref(chod_t *c, kontrola_imu_t *bufor)
{
    return chod_kontrola(c, bufor, c->ref, c->p.imu_max);
}

// Funkcja czekajaca az robot sie uspokoi i zwracajaca (roll, pitch) wzgledem pozy stania
int chod_zmierz(chod_t *c, const char *etykieta, kontrola_t k, double wynik[2])
{
    robot_t *r = c->r;

    int kod = pico_czekaj(&r->pico, c->p.ustal, k.fn, k.ctx);
    if (kod != 0) { return kod; }

    snprintf(r->imu->etykieta, sizeof(r->imu->etykieta), "%s", etykieta);

    for (int i = 0; i < 8; i++)
    {
        double d_roll, d_pitch;
        if (imu_rozrzut(r->imu, teraz(), 0.4, &d_roll, &d_pitch) == -1)
        {
            snprintf(c->komunikat, sizeof(c->komunikat), "IMU: brak swiezych odczytow (czujnik odlaczony?)");
            return KOD_PRZECHYL;
        }

        if (fmax(d_roll, d_pitch) < 0.8) { break; }

        kod = pico_czekaj(&r->pico, 0.3, k.fn, k.ctx);
        if (kod != 0) { return kod; }
    }

    double roll, pitch;
    if (imu_srednia(r->imu, teraz(), 0.5, &roll, &pitch) == -1)
    {
        snprintf(c->komunikat, sizeof(c->komunikat), "IMU: brak swiezych odczytow (czujnik odlaczony?)");
        return KOD_PRZECHYL;
    }

    wynik[0] = roll - c->ref[0];
    wynik[1] = pitch - c->ref[1];

    return 0;
}

// Etap z funkcja kontrolna: ustawia kontrole robota i jedzie do 'nowy'
int chod_etap(chod_t *c, const char *nazwa, const stan_t *nowy, kontrola_t k, double predkosc, int cicho)
{
    c->r->kontrola = k.fn;
    c->r->kontrola_ctx = k.ctx;

    return robot_etap(c->r, nazwa, nowy, predkosc, cicho);
}