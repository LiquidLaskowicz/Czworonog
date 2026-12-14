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
#include "chwytak.h"
#include "kinematyka.h"
#include <stdlib.h>

// Definicje parametrow
#define PORT_PICO0 "/dev/ttyACM0"
#define PORT_PICO1 "/dev/ttyACM1"
#define IMU_SCIEZKA "/dev/i2c-1"
#define IMU_ADRES 0x68
#define IMU_LOG "imu_log.csv"
#define PORT_CHWYTAKA "/dev/serial/by-path/platform-xhci-hcd.1-usb-0:1.4:1.0-port0"
#define PREDKOSC_RAMIENIA_DEG_S 25.0

// Piny Blynka
#define PIN_SUWAK_BARK 0
#define PIN_RAMIE_R 1
#define PIN_RAMIE_L 2
#define PIN_TRYB 3
#define PIN_PRZOD 4
#define PIN_TYL 5
#define PIN_PRAWO 6
#define PIN_LEWO 7
#define PIN_CHWYTAK_CHWYT 8
#define PIN_ZASILANIE_GLOWNE 9
#define PIN_CHWYTAK_PRZEGUB_0 10
#define PIN_CHWYTAK_PRZEGUB_1 11
#define PIN_WYBOR_NOGI 12

#define PIN_PRZEKAZNIKA_GLOWNEGO 24
#define PRZEKAZNIK_GLOWNY_WLACZONY "dh"
#define PRZEKAZNIK_GLOWNY_WYLACZONY "dl"
#define KAT_RAMIENIA_MIN 45.0
#define KAT_RAMIENIA_MAX 135.0
#define CZAS_DOJSCIA_S 10.0
#define ROZRZUT_MAX 1.0
#define ZERO_S_UDO 90.0

static const int NOGA_Z_BLYNKA[5] = {-1, 1, 0, 3, 2};

typedef enum { TRYB_MANUALNY = 0, TRYB_TEST = 1, TRYB_AUTOMATYCZNY = 2 } tryb_t;

static volatile sig_atomic_t g_przerwij = 0;
static volatile sig_atomic_t g_koniec = 0;
static int g_chodzi = 0;
static int g_tryb_zadany = TRYB_MANUALNY;
static int g_noga_zadana = -1;
static double g_suwak[3] = {0.0, 80.0, 80.0};
static int g_suwak_zmieniony = 0;
static int g_przod = 0;
static int g_ruch_zadany = 0;
static pico_t *g_pico = NULL;
static chwytak_t g_chwytak = {.fd = -1};
static imu_t g_imu;
static int g_imu_ok = 0;
static char g_wejscie[256];
static size_t g_dlugosc = 0;
static int g_wejscie_zamkniete = 0;

// Aktualny czas w sekundach
static double teraz(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);

    return t.tv_sec + t.tv_nsec / 1e9;
}

// Funkcja wlaczajaca/wylaczajaca przekaznik glowny
static int przekaznik_glowny(int wlacz)
{
    char komenda[64];

    snprintf(komenda, sizeof(komenda), "pinctrl set %d op %s", PIN_PRZEKAZNIKA_GLOWNEGO, wlacz ? PRZEKAZNIK_GLOWNY_WLACZONY : PRZEKAZNIK_GLOWNY_WYLACZONY);
    if (system(komenda) != 0)
    {
        fprintf(stderr, "Nie ustawiono przekaznika glownego (pinctrl)\n");
        return -1;
    }

    return 0;
}

// Obsluga Ctrl+C i zatrzymania uslugi
static void obsluga_sygnalu(int sygnal)
{
    (void)sygnal;
    g_koniec = 1;
    g_przerwij = 1;
}

// Funkcja obslugujaca jedna linie z blynk.py
static void komenda_blynk(const char *linia)
{
    if (strcmp(linia, "ROZLACZONO") == 0)
    {
        printf("Blynk rozlaczony\n");
        g_przod = 0;
        if (g_chodzi) { g_przerwij = 1; }
        return;
    }

    int pin;
    double wartosc;
    if (sscanf(linia, "V%d %lf", &pin, &wartosc) != 2) { return; }

    int jedynka = wartosc != 0.0;

    if (pin >= PIN_SUWAK_BARK && pin <= PIN_RAMIE_L)
    {
        g_suwak[pin - PIN_SUWAK_BARK] = wartosc;
        g_suwak_zmieniony = 1;
    }
    else if (pin == PIN_WYBOR_NOGI)
    {
        if (wartosc >= 0 && wartosc <= 4) { g_noga_zadana = NOGA_Z_BLYNKA[(int)wartosc]; }
    }
    else if (pin == PIN_TRYB)
    {
        if (wartosc >= TRYB_MANUALNY && wartosc <= TRYB_AUTOMATYCZNY) { g_tryb_zadany = (int)wartosc; }
        if (g_chodzi) { g_przerwij = 1; }
    }
    else if (pin == PIN_CHWYTAK_PRZEGUB_0 || pin == PIN_CHWYTAK_PRZEGUB_1)
    {
        double kat = wartosc;
        if (kat < KAT_RAMIENIA_MIN) { kat = KAT_RAMIENIA_MIN; }
        if (kat > KAT_RAMIENIA_MAX) { kat = KAT_RAMIENIA_MAX; }
        chwytak_ruch(&g_chwytak, pin - PIN_CHWYTAK_PRZEGUB_0, kat, PREDKOSC_RAMIENIA_DEG_S);
    }
    else if (pin == PIN_CHWYTAK_CHWYT)
    {
        chwytak_chwyc(&g_chwytak, jedynka);
    }
    else if (pin == PIN_ZASILANIE_GLOWNE)
    {
        if (przekaznik_glowny(jedynka) == 0) { printf("Przekaznik glowny %s\n", jedynka ? "wlaczony" : "wylaczony"); }
    }
    else if (pin == PIN_PRZOD)
    {
        g_przod = jedynka;
    }
    else if (pin == PIN_TYL || pin == PIN_LEWO || pin == PIN_PRAWO)
    {
        if (jedynka && !g_chodzi) { g_ruch_zadany = pin; }
    }
}

// Funkcja czytajaca linie z wejscia
static void czytaj_komendy(void)
{
    if (g_wejscie_zamkniete) { return; }
    struct pollfd pfd = {STDIN_FILENO, POLLIN, 0};

    while (poll(&pfd, 1, 0) > 0)
    {
        ssize_t n = read(STDIN_FILENO, g_wejscie + g_dlugosc, sizeof(g_wejscie) - g_dlugosc - 1);
        if (n == 0) { fprintf(stderr, "Koniec wejscia z Blynka (blynk.py nie dziala)\n"); g_wejscie_zamkniete = 1; g_koniec = 1; g_przerwij = 1; return; }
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

        if (g_dlugosc >= sizeof(g_wejscie) - 1) { g_dlugosc = 0; }
    }
}

// Funkcja wolana przez pico_czekaj
static void przy_czekaniu(void *ctx)
{
    if (g_imu_ok) { imu_przy_czekaniu(ctx); }
    czytaj_komendy();
    chwytak_obsluz(&g_chwytak);
}

// Funkcja ustawiajaca parametry chodu
static void ustaw_parametry(chod_param_t *p)
{
    p->cykle = 1;
}

// Funkcja zwracajaca katy S pozy stania jednej nogi
static void poza_stania_nogi(const chod_t *c, int noga, double S[3])
{
    for (int s = 0; s < 3; s++) { S[s] = c->poza_stania[NOGI_CONFIG[noga].pico][3 * NOGI_CONFIG[noga].lok + s]; }
}

// Funkcja czekajaca, az noga dojdzie do celu, i wlaczajaca jej przekaznik
static int wlacz_noge_po_dojsciu(pico_t *p, int noga)
{
    int kod = pico_czekaj_na_noge(p, noga, CZAS_DOJSCIA_S);
    if (kod != 0) { return kod; }

    return pico_przekaznik_nogi(p, noga, 1);
}

// Start - przekazniki nog odciete, poza stania wyslana, kazda noga dostaje zasilanie, gdy Pico zglosi, ze doszla do pozy
static int start_poza_stania(chod_t *c)
{
    pico_t *p = &c->r->pico;

    for (int n = 0; n < LICZBA_NOG; n++)
    {
        if (pico_przekaznik_nogi(p, n, 0) != 0) { return KOD_BLAD_LACZA; }
    }

    for (int n = 0; n < LICZBA_NOG; n++)
    {
        double S[3];
        poza_stania_nogi(c, n, S);
        if (pico_wyslij_noge(p, n, S) != 0) { return KOD_BLAD_LACZA; }
    }

    for (int n = 0; n < LICZBA_NOG; n++)
    {
        int kod = wlacz_noge_po_dojsciu(p, n);
        if (kod != 0) { return kod; }
    }

    printf("Robot w pozie stania, przekazniki nog wlaczone\n");

    return 0;
}

// Funkcja wracajaca do pozy stania i zerujaca stan algorytmu
static int wroc_do_pozy(chod_t *c)
{
    robot_t *r = c->r;

    r->pico.przerwij = NULL;
    int kod = chod_do_pozy_stania(c, c->p.predkosc);
    for (int n = 0; n < LICZBA_NOG && kod == 0; n++) { kod = wlacz_noge_po_dojsciu(&r->pico, n); }
    r->pico.przerwij = &g_przerwij;

    memset(r->model.kor, 0, sizeof(r->model.kor));
    stan_zeruj(&r->stan);
    c->petla_ok = 1;

    return kod;
}

// Funkcja mierzaca odniesienie IMU przy stojacym robocie
static int zmierz_odniesienie(chod_t *c)
{
    robot_t *r = c->r;

    int kod = pico_czekaj(&r->pico, 2.0, NULL, NULL);
    if (kod != 0) { return kod; }

    double roll, pitch, d_roll, d_pitch;
    if (imu_srednia(&g_imu, teraz(), 1.0, &roll, &pitch) == -1) { printf("IMU: brak odczytow - nie startuje\n"); return KOD_PRZECHYL; }
    imu_rozrzut(&g_imu, teraz(), 1.0, &d_roll, &d_pitch);
    if (d_roll > ROZRZUT_MAX || d_pitch > ROZRZUT_MAX) { printf("Robot sie rusza - nie startuje\n"); return KOD_PRZECHYL; }

    c->ref[0] = roll;
    c->ref[1] = pitch;

    return 0;
}

// Funkcja obslugujaca przycisk kierunku w trybie manualnym
static int obsluz_ruch(chod_t *c, int pin)
{
    robot_t *r = c->r;

    if (pin != PIN_PRZOD)
    {
        printf("%s nie jest zaimplementowany\n", pin == PIN_TYL ? "Ruch do tylu" : (pin == PIN_LEWO ? "Obrot w lewo" : "Obrot w prawo"));
        return 0;
    }
        if (!g_imu_ok)
    {
        printf("Brak IMU - chod wylaczony\n");
        g_przod = 0;
        return 0;
    }

    g_przerwij = 0;
    int kod = zmierz_odniesienie(c);
    if (kod == KOD_BLAD_LACZA) { return kod; }
    if (kod != 0) { g_przod = 0; return 0; }

    g_chodzi = 1;
    kod = chod_przebieg(c);
    g_chodzi = 0;

    if (kod == KOD_BLAD_LACZA) { return kod; }
    if (kod != 0) { g_przod = 0; }

    if (kod == KOD_PRZERWANO) { printf("Chod przerwany\n"); }
    else if (kod == KOD_PRZECHYL) { printf("Chod zatrzymany: %s\n", c->komunikat); }
    else if (kod == ROBOT_BLAD_STANU) { printf("Chod zatrzymany, poza obszarem nogi: %s\n", r->opis_bledu); }

    return wroc_do_pozy(c);
}

// Funkcja obslugujaca tryb test
static int obsluz_test(chod_t *c, int *noga_testu)
{
    robot_t *r = c->r;
    int noga = g_noga_zadana;
    int nowa_noga = (noga != *noga_testu);

    if (!nowa_noga && !g_suwak_zmieniony) { return 0; }
    g_suwak_zmieniony = 0;

    if (noga < 0) { *noga_testu = -1; return 0; }

    const noga_config_t *k = &NOGI_CONFIG[noga];
    double u_f, u_t;
    kin_u_z_alfy(noga, g_suwak[2], g_suwak[1], &u_f, &u_t);

    double S[3];
    double stopa[2];
    char opis[128];
    S[SERWO_BARK] = r->model.noga[noga].poza_s[SERWO_BARK] + k->znak[SERWO_BARK] * g_suwak[0];
    S[SERWO_UDO_F] = ZERO_S_UDO + k->znak[SERWO_UDO_F] * u_f;
    S[SERWO_UDO_T] = ZERO_S_UDO + k->znak[SERWO_UDO_T] * u_t;

    if (noga_sprawdz(noga, S, stopa, opis, sizeof(opis)) != STAN_OK)
    {
        printf("Test: %s - nie wysylam\n", opis);
        if (!nowa_noga) { return 0; }
        poza_stania_nogi(c, noga, S);
    }

    if (nowa_noga)
    {
        printf("Test: noga %s\n", SKROT_NOGI[noga]);
        if (pico_przekaznik_nogi(&r->pico, noga, 0) != 0) { return KOD_BLAD_LACZA; }
        *noga_testu = noga;
    }

    if (pico_wyslij_noge(&r->pico, noga, S) != 0) { return KOD_BLAD_LACZA; }

    if (nowa_noga)
    {
        int kod = wlacz_noge_po_dojsciu(&r->pico, noga);
        if (kod == KOD_PRZERWANO) { *noga_testu = -1; return 0; }
        return kod;
    }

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
    przekaznik_glowny(0);

    robot_t r;
    if (robot_init(&r) != 0) { fprintf(stderr, "BLAD: %s\n", r.opis_bledu); return 1; }

    chod_t c;
    chod_init(&c, &r);
    ustaw_parametry(&c.p);
    r.predkosc = c.p.predkosc;
    chod_zapisz_poze_stania(&c);

    if (pico_otworz(&r.pico, PORT_PICO0, PORT_PICO1) == -1) { fprintf(stderr, "BLAD: nie otwarto lacz z Pico (%s, %s)\n", PORT_PICO0, PORT_PICO1); return 1; }
    g_pico = &r.pico;

    g_imu_ok = (imu_start(&g_imu, IMU_SCIEZKA, IMU_ADRES, IMU_LOG) == 0);
    if (!g_imu_ok) { fprintf(stderr, "IMU niedostepne - chod wylaczony, stanie, zasilanie i chwytak dzialaja\n"); }

    if (chwytak_otworz(&g_chwytak, PORT_CHWYTAKA) != 0) { fprintf(stderr, "Chwytak: brak %s - probuje dalej co 2 s\n", PORT_CHWYTAKA); }

    r.imu = g_imu_ok ? &g_imu : NULL;
    r.pico.przy_czekaniu = przy_czekaniu;
    r.pico.przy_czekaniu_ctx = &g_imu;
    r.pico.przerwij = &g_przerwij;

    int kod = start_poza_stania(&c);

    tryb_t tryb = TRYB_MANUALNY;
    int noga_testu = -1;

    while (!g_koniec && kod != KOD_BLAD_LACZA)
    {
        kod = pico_czekaj(&r.pico, 0.1, NULL, NULL);
        if (kod == KOD_BLAD_LACZA || g_koniec) { break; }
        kod = 0;
        g_przerwij = 0;

        if (g_tryb_zadany != (int)tryb)
        {
            if (tryb == TRYB_TEST) { kod = wroc_do_pozy(&c); }
            tryb = (tryb_t)g_tryb_zadany;
            noga_testu = -1;
            printf("Tryb: %s\n", tryb == TRYB_MANUALNY ? "manualny" : (tryb == TRYB_TEST ? "test" : "automatyczny"));
        }

        if (tryb == TRYB_TEST && kod == 0) { kod = obsluz_test(&c, &noga_testu); }

        if (tryb == TRYB_MANUALNY && kod == 0)
        {
            if (g_przod) { kod = obsluz_ruch(&c, PIN_PRZOD); }
            else if (g_ruch_zadany != 0) { kod = obsluz_ruch(&c, g_ruch_zadany); }
        }
        g_ruch_zadany = 0;
    }

    if (kod != KOD_BLAD_LACZA) { wroc_do_pozy(&c); }
    else { fprintf(stderr, "Blad lacza z Pico\n"); }

    for (int n = 0; n < LICZBA_NOG; n++) { pico_przekaznik_nogi(&r.pico, n, 0); }
    przekaznik_glowny(0);

    if (g_imu_ok) { imu_stop(&g_imu); }
    chwytak_zamknij(&g_chwytak);
    pico_zamknij(&r.pico);
    printf("Zasilanie odciete, koniec programu\n");

    return kod == KOD_BLAD_LACZA ? 1 : 0;
}