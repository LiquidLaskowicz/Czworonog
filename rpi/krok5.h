#ifndef KROK5_H
#define KROK5_H

// Biblioteki
#include "robot.h"
#include "algorytm.h"

// Definicje parametrow
#define KOD_PRZECHYL 1
#define KOD_KONIEC 2

typedef struct
{
    kontrola_fn fn;
    void *ctx;
} kontrola_t;

typedef struct
{
    double kat;
    double max_h;
    double wypchnij;
    double bok;
    double wychyl;
} noga_param_t;

typedef struct
{
    int cykle;
    double dlugosc;
    double unies;
    double kat;
    double max_h;
    double start_ulamek;
    double max_przyrost;
    double wypchnij;
    double wsp_modelu;
    double luz;
    double predkosc;
    double predkosc_petla;
    double imu_prog;
    double imu_max;
    double imu_bezwzgl;
    double tol;
    int iter;
    double ustal;
    double max_krok;
    double max_kor;
    double min_krok;
    double przereg;
    double k_petla;
    double blad_rosnie;
    int poziom_4;
    int kolejnosc[LICZBA_NOG];
    double nadmiar;
    double kat_przod;
    double kat_tyl;
    double kontakt;
    double ostrozny;
    double przekr_kata;
    int bez_powrotu_start;
    int kontakt_krokow;
    double bok;
    double wychyl;
    int z_pomiaru;
    double wychyl_pom;
    double zapas_kata;
} chod_param_t;

// Stan algorytmu
typedef struct
{
    robot_t *r;
    chod_param_t p;
    double ref[2];
    double kor0[LICZBA_NOG];
    int petla_ok;
    char komunikat[192];
    int problemy;
    double poza_stania[LICZBA_PICO][KANALY_PICO];   // komendy S pozy stania (do powrotu po przerwaniu)
} chod_t;

typedef struct
{
    imu_t *imu;
    double baza[2];
    double prog;
    double bezwzgl;
    double zero[2];
    char *opis;
    size_t rozmiar;
} kontrola_imu_t;

typedef struct
{
    int noga;
    double dx;
    double dy;
} korekta_t;

extern const noga_param_t NOGI_PARAM[LICZBA_NOG];

// Deklaracje funkcji
void chod_param_domyslne(chod_param_t *p);
noga_param_t chod_param_nogi(const chod_param_t *p, int n);
void chod_init(chod_t *c, robot_t *r);
int kontrola_imu_zero(void *ctx);
kontrola_t chod_kontrola(chod_t *c, kontrola_imu_t *bufor, const double baza[2], double prog);
kontrola_t chod_kontrola_ref(chod_t *c, kontrola_imu_t *bufor);
int chod_zmierz(chod_t *c, const char *etykieta, kontrola_t k, double wynik[2]);
int chod_opusc(chod_t *c, int D, double h, double wypchnij, kontrola_t kt);
int chod_noga_jedna(chod_t *c, int n, const noga_param_t *np);
int chod_noga(chod_t *c, int n);
int chod_odepchniecie(chod_t *c);
int chod_powrot(chod_t *c);
int chod_poza_startowa(chod_t *c);
int chod_przebieg(chod_t *c);
void chod_podsumowanie_sprawdzenia(const chod_t *c);
int chod_etap(chod_t *c, const char *nazwa, const stan_t *nowy, kontrola_t k, double predkosc, int cicho);
int chod_koryguj(chod_t *c, const korekta_t *zm, int ile, kontrola_t k, double predkosc);
int chod_regul_kata(chod_t *c, int D, int A, const noga_param_t *np, double *h, const double u[2], double gain0, kontrola_t k);
int chod_poziom(chod_t *c, int noga, kontrola_t k);
void chod_zapisz_poze_stania(chod_t *c);
int chod_do_pozy_stania(chod_t *c, double predkosc);

#endif