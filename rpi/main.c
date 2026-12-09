// Biblioteki
#include <errno.h>
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "krok5.h"

// Definicje parametrow
#ifndef PORT_PICO0
#define PORT_PICO0 "/dev/ttyACM0"          // Pico 0 = nogi przednie (PL, PP)
#endif
#ifndef PORT_PICO1
#define PORT_PICO1 "/dev/ttyACM1"          // Pico 1 = nogi tylne (TL, TP)
#endif
#define IMU_SCIEZKA "/dev/i2c-1"
#define IMU_ADRES 0x68
#define IMU_LOG "imu_log.csv"

#define PIN_ZASILANIE 9                    // 1 = wlacz zasilanie nog i wstan, 0 = odetnij zasilanie (takze w trakcie chodu)
#define PIN_START 10                       // 1 = jeden przebieg chodu (liczy sie dopiero po zobaczeniu 0 po starcie programu)
#define PIN_STOP 11                        // 1 = zatrzymaj chod i wroc do pozy stania

#define CZAS_POZY_S 3.0                    // ile czekac po wyslaniu pozy stania, zanim wlaczy sie zasilanie
#define ROZRZUT_MAX 1.0                    // najwiekszy rozrzut IMU przy pomiarze odniesienia [st.]

// Stany robota
typedef enum { STAN_WYLACZONY, STAN_STOI } stan_robota_t;

// Zmienne globalne (ustawiane z sygnalow i z odczytu komend Blynka)
static volatile sig_atomic_t g_przerwij = 0;       // przerywa ruch (pico.przerwij wskazuje na te zmienna)
static volatile sig_atomic_t g_koniec = 0;         // koniec programu
static volatile sig_atomic_t g_chodzi = 0;         // 1 = trwa przebieg chodu
static volatile sig_atomic_t g_wylacz = 0;         // zadanie odciecia zasilania
static volatile sig_atomic_t g_wlacz = 0;          // zadanie wlaczenia zasilania i wstania
static volatile sig_atomic_t g_start = 0;          // zadanie startu chodu
static int g_start_uzbrojony = 0;                  // start dziala dopiero po zobaczeniu PIN_START = 0
static imu_t g_imu;
static char g_wejscie[256];
static size_t g_dlugosc = 0;

// Aktualny czas w sekundach
static double teraz(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);

    return t.tv_sec + t.tv_nsec / 1e9;
}

// Obsluga Ctrl+C i zatrzymania uslugi
static void obsluga_sygnalu(int sygnal)
{
    (void)sygnal;
    g_koniec = 1;
    g_przerwij = 1;
}

// Funkcja obslugujaca jedna komende z Blynka w postaci "V10 1"
static void komenda_blynk(const char *linia)
{
    int pin;
    double wartosc;
    if (sscanf(linia, "V%d %lf", &pin, &wartosc) != 2) { return; }

    int jedynka = wartosc != 0.0;

    if (pin == PIN_START)
    {
        if (!jedynka) { g_start_uzbrojony = 1; }
        else if (g_start_uzbrojony && !g_chodzi) { g_start = 1; }
    }
    else if (pin == PIN_STOP)
    {
        if (jedynka && g_chodzi) { g_przerwij = 1; }
    }
    else if (pin == PIN_ZASILANIE)
    {
        if (jedynka) { g_wlacz = 1; }
        else { g_wylacz = 1; g_wlacz = 0; if (g_chodzi) { g_przerwij = 1; } }
    }
}

// Funkcja czytajaca (bez blokowania) komendy z wejscia, czyli z blynk.py
static void czytaj_komendy(void)
{
    struct pollfd pfd = {STDIN_FILENO, POLLIN, 0};

    while (poll(&pfd, 1, 0) > 0)
    {
        ssize_t n = read(STDIN_FILENO, g_wejscie + g_dlugosc, sizeof(g_wejscie) - g_dlugosc - 1);
        if (n == 0) { fprintf(stderr, "Koniec wejscia z Blynka - koncze\n"); g_koniec = 1; g_przerwij = 1; return; }
        if (n < 0) { if (errno == EINTR) { continue; } return; }
        g_dlugosc += (size_t)n;

        char *koniec;
        while ((koniec = memchr(g_wejscie, '\n', g_dlugosc)) != NULL)
        {
            *koniec = '\0';
            komenda_blynk(g_wejscie);
            size_t zuzyte = (size_t)(koniec - g_wejscie) + 1;
            memmove(g_wejscie, g_wejscie + zuzyte, g_dlugosc - zuzyte);
            g_dlugosc -= zuzyte;
        }

        if (g_dlugosc >= sizeof(g_wejscie) - 1) { g_dlugosc = 0; }       // za dluga linia: porzucamy
    }
}

// Funkcja wolana przez pico_czekaj: odswieza IMU i czyta komendy z Blynka
static void przy_czekaniu(void *ctx)
{
    imu_przy_czekaniu(ctx);
    czytaj_komendy();
}

// Funkcja ustawiajaca parametry chodu (tu zmieniasz wartosci zamiast podawac je z linii polecen)
static void ustaw_parametry(chod_param_t *p)
{
    p->cykle = 1;
}

// Funkcja wracajaca do pozy stania i zerujaca stan algorytmu (po przerwaniu, bledzie albo po chodzie)
static void wroc_do_pozy(chod_t *c)
{
    robot_t *r = c->r;

    r->pico.przerwij = NULL;                       // powrot ma sie wykonac nawet po Ctrl+C
    chod_do_pozy_stania(c, c->p.predkosc);
    r->pico.przerwij = &g_przerwij;

    memset(r->model.kor, 0, sizeof(r->model.kor));
    stan_zeruj(&r->stan);
    r->licznik = 0;
    c->petla_ok = 1;
    c->problemy = 0;
}

// Funkcja mierzaca odniesienie IMU ("prosto") przy stojacym robocie
static int zmierz_odniesienie(chod_t *c)
{
    robot_t *r = c->r;

    if (pico_czekaj(&r->pico, 2.0, NULL, NULL) != 0) { return -1; }

    double roll, pitch, d_roll, d_pitch;
    if (imu_srednia(&g_imu, teraz(), 1.0, &roll, &pitch) == -1) { printf("IMU: brak swiezych odczytow\n"); return -1; }
    imu_rozrzut(&g_imu, teraz(), 1.0, &d_roll, &d_pitch);
    printf("IMU: odniesienie roll %.2f, pitch %.2f st. (rozrzut %.2f / %.2f)  - to jest 'prosto'\n", roll, pitch, d_roll, d_pitch);

    if (d_roll > ROZRZUT_MAX || d_pitch > ROZRZUT_MAX) { printf("Robot sie rusza (ktos go trzyma albo sie kolysze) - nie startuje.\n"); return -1; }

    c->ref[0] = roll;
    c->ref[1] = pitch;

    return 0;
}

// Funkcja wykonujaca jeden przebieg chodu (zwraca 0 = mozna dalej, -1 = blad lacza, koniec programu)
static int przebieg_chodu(chod_t *c)
{
    robot_t *r = c->r;

    if (zmierz_odniesienie(c) != 0) { return 0; }

    g_przerwij = 0;
    g_chodzi = 1;
    int kod = chod_przebieg(c);
    g_chodzi = 0;

    if (kod == 0) { printf("Koniec sekwencji.\n"); }
    else if (kod == KOD_PRZERWANO && g_wylacz) { printf("\nPrzerwano - odcinam zasilanie.\n"); }
    else if (kod == KOD_PRZERWANO) { printf("\nPrzerwano - wracam do pozy stania.\n"); }
    else if (kod == KOD_PRZECHYL) { printf("\nIMU: %s\nWracam do pozy stania.\n", c->komunikat); }
    else if (kod == ROBOT_BLAD_STANU) { printf("\nBlad: %s\nTa faza jest poza obszarem nogi - wracam do pozy stania.\n", r->opis_bledu); }
    else if (kod == ROBOT_BLAD_LACZA) { fprintf(stderr, "Blad lacza z Pico: %s\n", r->opis_bledu); return -1; }

    if (g_wylacz) { return 0; }

    wroc_do_pozy(c);

    return 0;
}

// Funkcja wysylajaca poze stania przy odcietym zasilaniu, a potem wlaczajaca zasilanie (robot ma byc juz w pozie, bez szarpniecia)
static int wstan(chod_t *c)
{
    robot_t *r = c->r;

    printf("Wysylam poze stania (zasilanie odciete)...\n");
    if (pico_zasilanie(&r->pico, 0) == -1) { return -1; }
    if (pico_ruch(&r->pico, c->poza_stania, c->p.predkosc, NULL, NULL) != 0) { return -1; }
    if (pico_czekaj(&r->pico, CZAS_POZY_S, NULL, NULL) != 0) { return -1; }

    if (pico_zasilanie(&r->pico, 1) == -1) { return -1; }
    if (pico_czekaj(&r->pico, 1.0, NULL, NULL) != 0) { return -1; }
    printf("Zasilanie nog wlaczone, robot stoi\n");

    return 0;
}

int main(void)
{
    setvbuf(stdout, NULL, _IOLBF, 0);

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = obsluga_sygnalu;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    robot_t r;
    if (robot_init(&r) != 0) { fprintf(stderr, "BLAD: %s\n", r.opis_bledu); return 1; }

    chod_t c;
    chod_init(&c, &r);
    ustaw_parametry(&c.p);
    r.predkosc = c.p.predkosc;
    chod_zapisz_poze_stania(&c);

    if (pico_otworz(&r.pico, PORT_PICO0, PORT_PICO1) == -1) { fprintf(stderr, "BLAD: nie otwarto lacz z Pico (%s, %s)\n", PORT_PICO0, PORT_PICO1); return 1; }

    if (imu_start(&g_imu, IMU_SCIEZKA, IMU_ADRES, IMU_LOG) != 0) { pico_zamknij(&r.pico); return 1; }
    printf("IMU dziala, log: %s\n", IMU_LOG);

    r.imu = &g_imu;
    r.pico.przy_czekaniu = przy_czekaniu;
    r.pico.przy_czekaniu_ctx = &g_imu;
    r.pico.przerwij = &g_przerwij;

    stan_robota_t stan = STAN_WYLACZONY;
    int wyjscie = 0;

    if (wstan(&c) == 0) { stan = STAN_STOI; }
    else { wyjscie = 1; }

    while (!g_koniec && !wyjscie)
    {
        int kod = pico_czekaj(&r.pico, 0.1, NULL, NULL);
        if (kod != 0 && kod != KOD_PRZERWANO) { fprintf(stderr, "Blad lacza z Pico\n"); wyjscie = 1; break; }
        if (g_koniec) { break; }
        g_przerwij = 0;                            // stop bez chodu nic nie przerywa

        if (g_wylacz)
        {
            g_wylacz = 0;
            pico_zasilanie(&r.pico, 0);
            stan = STAN_WYLACZONY;
            printf("Zasilanie nog odciete\n");
        }

        if (g_wlacz)
        {
            g_wlacz = 0;
            if (stan == STAN_WYLACZONY)
            {
                memset(r.model.kor, 0, sizeof(r.model.kor));
                stan_zeruj(&r.stan);
                if (wstan(&c) == 0) { stan = STAN_STOI; } else { wyjscie = 1; }
            }
        }

        if (g_start)
        {
            g_start = 0;
            if (stan == STAN_STOI)
            {
                if (przebieg_chodu(&c) == -1) { wyjscie = 1; }
                if (g_wylacz) { g_wylacz = 0; pico_zasilanie(&r.pico, 0); stan = STAN_WYLACZONY; printf("Zasilanie nog odciete\n"); }
            }
            else { printf("Start pominiety: zasilanie odciete (V%d = 1 wlacza i stawia robota)\n", PIN_ZASILANIE); }
        }
    }

    // Koniec: wracamy do pozy stania i odcinamy zasilanie
    if (stan == STAN_STOI && !wyjscie) { wroc_do_pozy(&c); }

    imu_stop(&g_imu);
    pico_zasilanie(&r.pico, 0);
    pico_zamknij(&r.pico);
    printf("[zasilanie] odciete\n");

    return wyjscie ? 1 : 0;
}