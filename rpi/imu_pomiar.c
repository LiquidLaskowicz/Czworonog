// Biblioteki
#include "imu_pomiar.h"
#include <math.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

// Aktualny czas w sekundach
static double teraz(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);

    return t.tv_sec + t.tv_nsec / 1e9;
}

// Zapisuje probke w buforze kolowym i w logu
void imu_dodaj_probke(imu_t *i, double t, double roll, double pitch)
{
    i->historia[i->glowa].t = t;
    i->historia[i->glowa].roll = roll;
    i->historia[i->glowa].pitch = pitch;
    i->glowa = (i->glowa + 1) % IMU_HISTORIA;
    if (i->ile < IMU_HISTORIA) { i->ile++; }

    if (i->log != NULL) { fprintf(i->log, "%.3f,%s,%.2f,%.2f\n", t, i->etykieta, roll, pitch); }
}

// Funkcja uruchamiajaca IMU
int imu_start(imu_t *i, const char *sciezka, int adres, const char *plik_log)
{
    memset(i, 0, sizeof(*i));
    strcpy(i->etykieta, "start");

    i->fd = otworz_imu(sciezka, adres);
    if (i->fd == -1) { fprintf(stderr, "IMU: nie znaleziono urzadzenia\n"); return -1; }
    if (imu_init(i->fd) == -1) { fprintf(stderr, "IMU: nieprawidlowy adres lub podlaczenie\n"); close(i->fd); return -1; }
    if (imu_kalibruj_zyro(i->fd, &i->offset, 200) == -1) { fprintf(stderr, "IMU: kalibracja zyroskopu nieudana\n"); close(i->fd); return -1; }

    imu_dane_t dane;
    if (imu_czytaj_jeden(i->fd, &dane) == -1) { fprintf(stderr, "IMU: blad odczytu\n"); close(i->fd); return -1; }
    orient_init(&i->o, &dane);

    if (plik_log != NULL)
    {
        i->log = fopen(plik_log, "w");
        if (i->log != NULL)
        {
            setvbuf(i->log, NULL, _IOLBF, 0);
            fprintf(i->log, "t_s,etykieta,roll,pitch\n");
        }
    }

    i->czas_probki = teraz();
    imu_dodaj_probke(i, i->czas_probki, i->o.roll, i->o.pitch);

    return 0;
}

// Funkcja zamykajaca IMU
void imu_stop(imu_t *i)
{
    if (i->fd > 0) { close(i->fd); i->fd = -1; }
    if (i->log != NULL) { fclose(i->log); i->log = NULL; }
}

// Funkcja czytajaca nowa probke
int imu_odswiez(imu_t *i)
{
    double t = teraz();
    if (t - i->czas_probki < IMU_OKRES_S) { return 0; }

    imu_dane_t dane;
    if (imu_czytaj_jeden(i->fd, &dane) == -1) { return -1; }

    dane.gx -= i->offset.gx;
    dane.gy -= i->offset.gy;
    dane.gz -= i->offset.gz;

    orient_aktualizuj(&i->o, &dane, t - i->czas_probki);
    i->czas_probki = t;
    imu_dodaj_probke(i, t, i->o.roll, i->o.pitch);

    return 1;
}

// Wersja do podpiecia pod czekanie na Pico
void imu_przy_czekaniu(void *ctx)
{
    imu_odswiez((imu_t *)ctx);
}

// Ostatnia probka
int imu_aktualny(const imu_t *i, double now, double *roll, double *pitch)
{
    if (i->ile == 0) { return -1; }

    const imu_probka_t *p = &i->historia[(i->glowa - 1 + IMU_HISTORIA) % IMU_HISTORIA];
    if (now - p->t > IMU_MAX_WIEK_S) { return -1; }

    *roll = p->roll;
    *pitch = p->pitch;

    return 0;
}

// Srednia roll i pitch z probek z ostatnich sekund
int imu_srednia(const imu_t *i, double now, double czas, double *roll, double *pitch)
{
    double r, p;
    if (imu_aktualny(i, now, &r, &p) == -1) { return -1; }

    double suma_r = 0.0;
    double suma_p = 0.0;
    int n = 0;

    for (int k = 0; k < i->ile; k++)
    {
        const imu_probka_t *s = &i->historia[(i->glowa - 1 - k + 2 * IMU_HISTORIA) % IMU_HISTORIA];
        if (s->t < now - czas) { break; }
        suma_r += s->roll;
        suma_p += s->pitch;
        n++;
    }

    if (n == 0) { *roll = r; *pitch = p; }
    else { *roll = suma_r / n; *pitch = suma_p / n; }

    return 0;
}

// Najwiekszy rozrzut roll i pitch w ostatnich sekundach
int imu_rozrzut(const imu_t *i, double now, double czas, double *d_roll, double *d_pitch)
{
    double r, p;
    if (imu_aktualny(i, now, &r, &p) == -1) { return -1; }

    double min_r = r, max_r = r, min_p = p, max_p = p;

    for (int k = 0; k < i->ile; k++)
    {
        const imu_probka_t *s = &i->historia[(i->glowa - 1 - k + 2 * IMU_HISTORIA) % IMU_HISTORIA];
        if (s->t < now - czas) { break; }
        min_r = fmin(min_r, s->roll);
        max_r = fmax(max_r, s->roll);
        min_p = fmin(min_p, s->pitch);
        max_p = fmax(max_p, s->pitch);
    }

    *d_roll = max_r - min_r;
    *d_pitch = max_p - min_p;

    return 0;
}