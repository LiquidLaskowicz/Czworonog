// Biblioteki
#include "nogi_config.h"

const char *const SKROT_NOGI[LICZBA_NOG] = {"PL", "PP", "TL", "TP"};

// Geometryczny model nogi
const model_nogi_t MODEL_NOGI =
{
    .udo_dlug = 180.0,
    .lydka_dlug = 263.0,
    .rozst_serw = 52.5,
    .min_prosta_lokci = 25.0,
    .min_kolano = 65.0,
    .min_stopa = 40.0,
    .max_stopa = BRAK_LIMITU,
    .alfa_min = 10.0,
    .alfa_max = 170.0
};

// Numeracja nog
const noga_config_t NOGI_CONFIG[LICZBA_NOG] =
{
    {
        .nazwa = "lewy przod", .pico = 0, .lok = 0,
        .zero = {15.5, 25.0, 25.0},
        .znak = {1, 1, -1},
        .min = {-14.5, -25.0, -20.0},
        .max = {45.5, 60.0, 70.0},
        .pion_f = -13.0, .pion_t = -3.5,
        .n_scisk = 1,
        .scisk = {{1, 10.0, 30.0}},
        .blokada = {.n = 0},
        .poza = {18.5, 26.8, 36.3}
    },
    {
        .nazwa = "prawy przod", .pico = 0, .lok = 1,
        .zero = {-17.5, -5.0, 55.0},
        .znak = {-1, -1, 1},
        .min = {-47.5, -78.5, -52.0},
        .max = {12.5, 38.0, 66.0},
        .pion_f = -50.5, .pion_t = -18.0,
        .n_scisk = 1,
        .scisk = {{1, -29.0, 4.0}},
        .blokada = {.n = 0},
        .poza = {-5.5, -4.2, 17.41}
    },
    {
        .nazwa = "lewy tyl", .pico = 1, .lok = 0,
        .zero = {-20.0, 2.0, 20.0},
        .znak = {-1, -1, 1},
        .min = {-50.0, -75.0, -62.0},
        .max = {10.0, 40.0, 55.0},
        .pion_f = -44.0, .pion_t = -28.0,
        .n_scisk = 1,
        .scisk = {{1, -28.0, 0.0}},
        .blokada = {.n = 0},
        .poza = {-7.0, -13.66, 21.86}
    },
    {
        .nazwa = "prawy tyl", .pico = 1, .lok = 1,
        .zero = {52.0, 29.0, -18.0},
        .znak = {1, 1, -1},
        .min = {22.0, -50.0, -70.0},
        .max = {82.0, 69.0, 52.0},
        .pion_f = -17.0, .pion_t = -38.0,
        .n_scisk = 1,
        .scisk = {{1, 14.0, -23.0}},
        .blokada = {.n = 0},
        .poza = {62.0, 11.24, 6.01}
    }
};