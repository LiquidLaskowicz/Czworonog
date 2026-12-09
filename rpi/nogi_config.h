#ifndef NOGI_CONFIG_H
#define NOGI_CONFIG_H

// Definicje parametrow
#ifndef LICZBA_NOG
#define LICZBA_NOG 4
#endif
#define BRAK_LIMITU 1e9
#define MAX_SCISK 4
#define MAX_PKT_BLOKADY 8
#define LIMIT_PROGRAMOWY_DEG 90.0
#define MARGINES_ZAKRESU_DEG 0.3
#define ZAPAS_STOPY_DEG 2.0

enum { SERWO_BARK = 0, SERWO_UDO_F = 1, SERWO_UDO_T = 2};

typedef struct
{
    int rodzaj_min;
    double u_f;
    double u_t;
} scisk_t;

typedef struct
{
    int n;
    int kb;
    int kt;
    double pkt_b[MAX_PKT_BLOKADY];
    double pkt_t[MAX_PKT_BLOKADY];
} blokada_t;

typedef struct
{
    const char *nazwa;
    int pico;
    int lok;
    double zero[3];
    int znak[3];
    double min[3];
    double max[3];
    double pion_f;
    double pion_t;
    int n_scisk;
    scisk_t scisk[MAX_SCISK];
    blokada_t blokada;
    double poza[3];
} noga_config_t;

typedef struct
{
    double udo_dlug;
    double lydka_dlug;
    double rozst_serw;
    double min_prosta_lokci;
    double min_kolano;
    double min_stopa;
    double max_stopa;
    double alfa_min;
    double alfa_max;
} model_nogi_t;

extern const model_nogi_t MODEL_NOGI;
extern const noga_config_t NOGI_CONFIG[LICZBA_NOG];
extern const char *const SKROT_NOGI[LICZBA_NOG];

#endif