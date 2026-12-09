#ifndef KROK5_H
#define KROK5_H

// Biblioteki
#include "robot.h"
#include "algorytm.h"

// Kody przerwania (zwracane przez funkcje algorytmu obok kodow ROBOT_*)
#define KOD_PRZECHYL 1             // kontrola IMU przerwala ruch (opis w chod_t.komunikat)
#define KOD_KONIEC 2               // uzytkownik wpisal q

// Funkcja kontrolna razem ze swoim kontekstem
typedef struct
{
    kontrola_fn fn;
    void *ctx;
} kontrola_t;

// Parametry jednej nogi przenoszonej; NAN = brak, bierze sie wartosc ogolna
typedef struct
{
    double kat;
    double max_h;
    double wypchnij;
    double bok;
    double wychyl;
} noga_param_t;

// Parametry ogolne algorytmu (odpowiedniki opcji krok5.py; domyslne jak tam)
typedef struct
{
    int cykle;
    double dlugosc;                // dlugosc kroku stopy [mm]
    double unies;                  // uniesienie przenoszonej nogi [mm]
    double kat;                    // kat pochylenia przed krokiem [st.]
    double max_h;                  // najwiekszy ruch nogi A przy pochyleniu [mm]
    double start_ulamek;
    double max_przyrost;
    double wypchnij;
    double wsp_modelu;
    double luz;
    double predkosc;               // [st./s]
    double predkosc_petla;         // [st./s]
    double imu_prog;
    double imu_max;
    double imu_bezwzgl;
    double tol;
    int iter;
    double ustal;                  // ile s czekac po ruchu przed pomiarem IMU
    double max_krok;
    double max_kor;
    double min_krok;
    double przereg;
    double k_petla;
    double blad_rosnie;
    int poziom_4;
    int kolejnosc[LICZBA_NOG];     // kolejnosc przenoszenia nog (numery); odepchniecie jest po pierwszych dwoch
    double nadmiar;
    double kat_przod;              // NAN = uzyj 'kat'
    double kat_tyl;                // NAN = uzyj 'kat'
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
    double ref[2];                 // roll i pitch IMU w pozie stania ("prosto")
    double kor0[LICZBA_NOG];       // korekta y z korekt startowych (regulacja dziala PONAD nia)
    int petla_ok;                  // 0 = regulacja IMU wylaczona (zly znak osi albo model)
    char komunikat[192];           // opis ostatniego przerwania KOD_PRZECHYL
} chod_t;

// Kontrola IMU: przerywa ruch, gdy przechyl wzgledem 'baza' > 'prog' albo wzgledem 'zero' > 'bezwzgl'
typedef struct
{
    imu_t *imu;
    double baza[2];
    double prog;
    double bezwzgl;
    double zero[2];
    char *opis;                    // tu trafia tekst przerwania
    size_t rozmiar;
} kontrola_imu_t;

extern const noga_param_t NOGI_PARAM[LICZBA_NOG];

// Deklaracje funkcji
void chod_param_domyslne(chod_param_t *p);
noga_param_t chod_param_nogi(const chod_param_t *p, int n);
void chod_init(chod_t *c, robot_t *r);
int kontrola_imu_zero(void *ctx);
kontrola_t chod_kontrola(chod_t *c, kontrola_imu_t *bufor, const double baza[2], double prog);
kontrola_t chod_kontrola_ref(chod_t *c, kontrola_imu_t *bufor);
int chod_zmierz(chod_t *c, const char *etykieta, kontrola_t k, double wynik[2]);
int chod_etap(chod_t *c, const char *nazwa, const stan_t *nowy, kontrola_t k, double predkosc, int cicho);

#endif