#ifndef ROBOT_H
#define ROBOT_H

// Biblioteki
#include "model.h"
#include "pico.h"
#include "imu_pomiar.h"
#include "sprawdz.h"

// Definicje parametrow
#define ROBOT_OK 0
#define ROBOT_BLAD_LACZA -1
#define ROBOT_BLAD_STANU -2

typedef struct
{
    model_t model;
    pico_t pico;
    imu_t *imu;
    stan_t stan;
    double cog[2];
    double podkrok;
    double predkosc;
    double margines_min;
    int scisle;
    int tylko_sprawdz;
    int ostrzegaj;
    int licznik;
    kontrola_fn kontrola;
    void *kontrola_ctx;
    double zakres[LICZBA_NOG][4];  // zakres stopy kazdej nogi z wszystkich sprawdzonych ramek: x_min, x_max, y_min, y_max [mm]
    int zakres_ok;                 // 1 = zakres ma juz jakies dane
    double najgorszy_margines;
    char opis_bledu[192];
} robot_t;

// Deklaracje funkcji
int robot_init(robot_t *r);
int robot_etap(robot_t *r, const char *nazwa, const stan_t *nowy, double predkosc, int cicho);

#endif