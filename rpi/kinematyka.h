#ifndef KINEMATYKA_H
#define KINEMATYKA_H

// Definicje parametrow
#define PI 3.14159265358979323846
#define POLOWA_ROZSTAWU_SERW_UDO 0.0265
#define DLUGOSC_UDO 0.181
#define DLUGOSC_LYDKA 0.263
#define ZLACZE_LYDKI_U 0.0005
#define ZLACZE_LYDKI_W (-0.3286)
#define STOPA_PRZES_U 0.0
#define STOPA_PRZES_W (-0.0753)
#define LINIA_BIODER_NAD_BARKIEM 0.0351
#define ZAPAS_WYSOKOSCI 0.02
#define WYSOKOSC_BARK_STOPA (LINIA_BIODER_NAD_BARKIEM - (ZLACZE_LYDKI_W + STOPA_PRZES_W))
#define OFFSET_UDA_DEG 90
#define PRZECHYL 0.08
#define PODNIESIENIE 0.03

typedef enum
{
    KIN_OK = 0,
    KIN_Y_NIEDODATNIE,
    KIN_POZA_ZASIEGIEM,
    KIN_LIMIT_ALFA,
    KIN_ZAKRES_UDA_F,
    KIN_ZAKRES_UDA_T,
    KIN_PROSTA_NIEOKRESLONA,
    KIN_BLISKO_PROSTEJ_LOKCI,
    KIN_KOLANO,
    KIN_STOPA_MIN,
    KIN_STOPA_MAX
} kin_powod_t;

// Deklaracje funkcji
void kinematyka_init(void);
int kin_odw_noga(double fu, double fw, double *thF, double *thB);
int kin_nogi_serwa(int noga, double przechyl, double podniesienie, double *bark_deg, double *udo_F_deg, double *udo_B_deg, double przod);
void kin_lokcie(double al, double ar, double el[2], double er[2]);
void kin_pr(double al, double ar, double *x, double *y);
double kin_kat_stopy(double al, double ar);
void kin_alfy_z_u(int noga, double uf, double ut, double *al, double *ar);
void kin_u_z_alfy(int noga, double al, double ar, double *uf, double *ut);
int kin_dozwolony(int noga, double x, double y, double *uf, double *ut, kin_powod_t *powod);
const char *kin_opis_powodu(kin_powod_t powod);

#endif