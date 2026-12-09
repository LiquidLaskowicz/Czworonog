#ifndef IMU_POMIAR_H
#define IMU_POMIAR_H

// Biblioteki
#include <stdio.h>
#include "imu.h"
#include "orient.h"

// Definicje parametrow
#define IMU_HISTORIA 400
#define IMU_OKRES_S 0.05
#define IMU_MAX_WIEK_S 0.5

typedef struct
{
    double t;
    double roll;
    double pitch;
} imu_probka_t;

typedef struct
{
    int fd;
    imu_dane_t offset;
    orient_t o;
    double czas_probki;
    imu_probka_t historia[IMU_HISTORIA];
    int ile;
    int glowa;
    FILE *log;
    char etykieta[32];
} imu_t;

// Deklaracje funkcji
int imu_start(imu_t *i, const char *sciezka, int adres, const char *plik_log);
void imu_stop(imu_t *i);
int imu_odswiez(imu_t *i);
void imu_przy_czekaniu(void *ctx);
void imu_dodaj_probke(imu_t *i, double t, double roll, double pitch);
int imu_aktualny(const imu_t *i, double now, double *roll, double *pitch);
int imu_srednia(const imu_t *i, double now, double czas, double *roll, double *pitch);
int imu_rozrzut(const imu_t *i, double now, double czas, double *d_roll, double *d_pitch);

#endif