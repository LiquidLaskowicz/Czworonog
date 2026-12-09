// Biblioteki
#include "krok5.h"
#include <math.h>
#include <stdio.h>
#include <time.h>
#include "kinematyka.h"

// Aktualny czas w sekundach
static double teraz(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);

    return t.tv_sec + t.tv_nsec / 1e9;
}

// Parametry kazdej nogi PRZENOSZONEJ
const noga_param_t NOGI_PARAM[LICZBA_NOG] =
{
    {NAN, 40.0, NAN, NAN, 40.0},   // PL (siada na TP)
    {NAN, NAN, NAN, NAN, NAN},     // PP (siada na TL)
    {NAN, NAN, NAN, NAN, NAN},     // TL (siada na PP)
    {NAN, NAN, NAN, NAN, NAN}      // TP (siada na PL)
};

// Funkcja ustawiajaca parametry domyslne
void chod_param_domyslne(chod_param_t *p)
{
    p->cykle = 1;
    p->dlugosc = 50.0;
    p->unies = 40.0;
    p->kat = 3.0;
    p->max_h = 30.0;
    p->start_ulamek = 0.25;
    p->max_przyrost = 15.0;
    p->wypchnij = 0.5;
    p->wsp_modelu = 0.6;
    p->luz = 0.0;
    p->predkosc = 6.0;
    p->predkosc_petla = 8.0;
    p->imu_prog = 6.0;
    p->imu_max = 10.0;
    p->imu_bezwzgl = 15.0;
    p->tol = 1.0;
    p->iter = 4;
    p->ustal = 1.0;
    p->max_krok = 8.0;
    p->max_kor = 15.0;
    p->min_krok = 3.0;
    p->przereg = 3.0;
    p->k_petla = 0.8;
    p->blad_rosnie = 1.0;
    p->poziom_4 = 0;
    p->kolejnosc[0] = 2;
    p->kolejnosc[1] = 0;
    p->kolejnosc[2] = 3;
    p->kolejnosc[3] = 1;
    p->nadmiar = 0.0;
    p->kat_przod = NAN;
    p->kat_tyl = NAN;
    p->kontakt = 0.6;
    p->ostrozny = 1.5;
    p->przekr_kata = 2.5;
    p->bez_powrotu_start = 0;
    p->kontakt_krokow = 12;
    p->bok = 0.0;
    p->wychyl = 0.0;
    p->z_pomiaru = 0;
    p->wychyl_pom = 40.0;
    p->zapas_kata = 1.5;
}

// Funkcja liczaca parametry dla nogi przenoszonej
noga_param_t chod_param_nogi(const chod_param_t *p, int n)
{
    noga_param_t w = {p->kat, p->max_h, p->wypchnij, p->bok, p->wychyl};
    const noga_param_t *z = &NOGI_PARAM[n];

    if (n < 2 && !isnan(p->kat_przod)) { w.kat = p->kat_przod; }
    else if (n >= 2 && !isnan(p->kat_tyl)) { w.kat = p->kat_tyl; }

    if (p->z_pomiaru && POMIAR[n].ile > 0)
    {
        double wy = isnan(z->wychyl) ? p->wychyl_pom : z->wychyl;
        if (isnan(z->wychyl)) { w.wychyl = wy; }
        if (isnan(z->kat)) { w.kat = kat_z_pomiaru(&POMIAR[n], wy) + p->zapas_kata; }
    }

    if (!isnan(z->kat)) { w.kat = z->kat; }
    if (!isnan(z->max_h)) { w.max_h = z->max_h; }
    if (!isnan(z->wypchnij)) { w.wypchnij = z->wypchnij; }
    if (!isnan(z->bok)) { w.bok = z->bok; }
    if (!isnan(z->wychyl)) { w.wychyl = z->wychyl; }

    return w;
}

// Funkcja ustawiajaca stan algorytmu przed startem
void chod_init(chod_t *c, robot_t *r)
{
    c->r = r;
    chod_param_domyslne(&c->p);
    c->ref[0] = 0.0;
    c->ref[1] = 0.0;
    for (int i = 0; i < LICZBA_NOG; i++) { c->kor0[i] = 0.0; }
    c->petla_ok = 1;
    c->komunikat[0] = '\0';
    c->problemy = 0;
}

// Funkcja kontrolna IMU wolana w czasie ruchu
int kontrola_imu_zero(void *ctx)
{
    kontrola_imu_t *k = (kontrola_imu_t *)ctx;
    double roll, pitch;

    if (imu_aktualny(k->imu, teraz(), &roll, &pitch) == -1)
    {
        snprintf(k->opis, k->rozmiar, "IMU: brak swiezych odczytow (czujnik odlaczony?)");
        return KOD_PRZECHYL;
    }

    if (fabs(roll - k->zero[0]) > k->bezwzgl || fabs(pitch - k->zero[1]) > k->bezwzgl)
    {
        snprintf(k->opis, k->rozmiar, "korpus przechylony wzgledem pozy stania: roll %+.1f, pitch %+.1f st. (limit %g)", roll - k->zero[0], pitch - k->zero[1], k->bezwzgl);
        return KOD_PRZECHYL;
    }

    if (fabs(roll - k->baza[0]) > k->prog || fabs(pitch - k->baza[1]) > k->prog)
    {
        snprintf(k->opis, k->rozmiar, "przechyl korpusu: roll %+.1f, pitch %+.1f st. (prog %g)", roll - k->baza[0], pitch - k->baza[1], k->prog);
        return KOD_PRZECHYL;
    }

    return 0;
}

// Kontrola IMU z podana baza i progiem
kontrola_t chod_kontrola(chod_t *c, kontrola_imu_t *bufor, const double baza[2], double prog)
{
    kontrola_t k = {NULL, NULL};
    if (c->r->imu == NULL) { return k; }

    bufor->imu = c->r->imu;
    bufor->baza[0] = baza[0];
    bufor->baza[1] = baza[1];
    bufor->prog = prog;
    bufor->bezwzgl = c->p.imu_bezwzgl;
    bufor->zero[0] = c->ref[0];
    bufor->zero[1] = c->ref[1];
    bufor->opis = c->komunikat;
    bufor->rozmiar = sizeof(c->komunikat);

    k.fn = kontrola_imu_zero;
    k.ctx = bufor;

    return k;
}

// Kontrola wzgledem pozy stania
kontrola_t chod_kontrola_ref(chod_t *c, kontrola_imu_t *bufor)
{
    return chod_kontrola(c, bufor, c->ref, c->p.imu_max);
}

// Funkcja czekajaca az robot sie uspokoi i zwracajaca roll i pitch wzgledem pozy stania
int chod_zmierz(chod_t *c, const char *etykieta, kontrola_t k, double wynik[2])
{
    robot_t *r = c->r;

    int kod = pico_czekaj(&r->pico, c->p.ustal, k.fn, k.ctx);
    if (kod != 0) { return kod; }

    snprintf(r->imu->etykieta, sizeof(r->imu->etykieta), "%s", etykieta);

    for (int i = 0; i < 8; i++)
    {
        double d_roll, d_pitch;
        if (imu_rozrzut(r->imu, teraz(), 0.4, &d_roll, &d_pitch) == -1)
        {
            snprintf(c->komunikat, sizeof(c->komunikat), "IMU: brak swiezych odczytow (czujnik odlaczony?)");
            return KOD_PRZECHYL;
        }

        if (fmax(d_roll, d_pitch) < 0.8) { break; }

        kod = pico_czekaj(&r->pico, 0.3, k.fn, k.ctx);
        if (kod != 0) { return kod; }
    }

    double roll, pitch;
    if (imu_srednia(r->imu, teraz(), 0.5, &roll, &pitch) == -1)
    {
        snprintf(c->komunikat, sizeof(c->komunikat), "IMU: brak swiezych odczytow (czujnik odlaczony?)");
        return KOD_PRZECHYL;
    }

    wynik[0] = roll - c->ref[0];
    wynik[1] = pitch - c->ref[1];

    return 0;
}

// Funkcja zapisujaca komendy S pozy stania (przy zerowych korektach), do ktorych wracamy po przerwaniu
void chod_zapisz_poze_stania(chod_t *c)
{
    stan_t zero;
    double S[LICZBA_NOG][3];

    stan_zeruj(&zero);
    for (int n = 0; n < LICZBA_NOG; n++) { model_cel_nogi(&c->r->model, n, &zero, S[n]); }
    pico_cel_z_s(S, c->poza_stania);
}

// Funkcja wracajaca do pozy stania bez sprawdzania ramek (jak ruch() w Pythonie po przerwaniu)
int chod_do_pozy_stania(chod_t *c, double predkosc)
{
    return pico_ruch(&c->r->pico, c->poza_stania, predkosc, NULL, NULL);
}

// Etap z funkcja kontrolna
int chod_etap(chod_t *c, const char *nazwa, const stan_t *nowy, kontrola_t k, double predkosc, int cicho)
{
    c->r->kontrola = k.fn;
    c->r->kontrola_ctx = k.ctx;

    return robot_etap(c->r, nazwa, nowy, predkosc, cicho);
}

// Funkcja dodajaca korekty do model.kor i przesuwajaca nogi 
int chod_koryguj(chod_t *c, const korekta_t *zm, int ile, kontrola_t k, double predkosc)
{
    robot_t *r = c->r;
    double stare[LICZBA_NOG][2];

    for (int n = 0; n < LICZBA_NOG; n++)
    {
        stare[n][0] = r->model.kor[n][0];
        stare[n][1] = r->model.kor[n][1];
    }

    for (int i = 0; i < ile; i++)
    {
        r->model.kor[zm[i].noga][0] += zm[i].dx;
        r->model.kor[zm[i].noga][1] += zm[i].dy;
    }

    // Ten sam stan, ale z nowymi korektami: etap sprawdzi jedna ramke i dojedzie do niej
    stan_t ten_sam = r->stan;
    int kod = chod_etap(c, "korekta", &ten_sam, k, predkosc, 1);

    if (kod == ROBOT_BLAD_STANU)
    {
        for (int n = 0; n < LICZBA_NOG; n++)
        {
            r->model.kor[n][0] = stare[n][0];
            r->model.kor[n][1] = stare[n][1];
        }
    }

    return kod;
}

// Funkcja dobierajaca h 
int chod_regul_kata(chod_t *c, int D, int A, const noga_param_t *np, double *h, const double u[2], double gain0, kontrola_t k)
{
    robot_t *r = c->r;
    const chod_param_t *p = &c->p;
    double gain = gain0;
    double pop_h = 0.0;            // poprzednie h i przechyl (pierwszy pomiar daje zysk od zera: th / h)
    double pop_th = 0.0;

    for (int it = 0; it <= p->iter; it++)
    {
        char etykieta[24];
        double e[2];
        snprintf(etykieta, sizeof(etykieta), "kat%d", it);
        int kod = chod_zmierz(c, etykieta, k, e);
        if (kod != 0) { return kod; }

        double th = e[0] * u[0] + e[1] * u[1];
        double err = np->kat - th;

        if (it == 0 && th < -fmax(p->tol, 0.5))
        {
            snprintf(c->komunikat, sizeof(c->komunikat), "pochylenie poszlo w ODWROTNA strone (przechyl %+.1f st. zamiast %+g; roll %+.1f, pitch %+.1f) - zly znak osi IMU albo model nogi", th, np->kat, e[0], e[1]);
            return KOD_PRZECHYL;
        }

        if (fabs(*h - pop_h) > 1.0 && (th - pop_th) * (*h - pop_h) > 0)
        {
            gain = fmax(0.3 * gain0, fmin(5.0 * gain0, (th - pop_th) / (*h - pop_h)));
        }

        if (fabs(err) < p->tol)
        {
            printf("   pochylenie: %+.1f st. (cel %g), h = %.1f mm - w tolerancji\n", th, np->kat, *h);
            return 0;
        }

        if (it == p->iter)
        {
            printf("   pochylenie: po %d poprawkach %+.1f st. (cel %g, tol %g), h = %.1f mm - ide dalej\n", p->iter, th, np->kat, p->tol, *h);
            return 0;
        }

        double dh = p->k_petla * err / gain;
        if (err > 0) { dh /= fmax(1.0, p->ostrozny); }     // od dolu dochodzimy ostroznie: za male h kosztuje jedna poprawke, za duze - upadek

        double h_nowe = fmax(0.0, fmin(np->max_h, *h + fmax(-p->max_przyrost, fmin(p->max_przyrost, dh))));
        double d = h_nowe - *h;
        if (fabs(d) < 0.5)
        {
            printf("   pochylenie: %+.1f st. (cel %g), ale ruch jest na granicy (max-h %g mm) - ide dalej\n", th, np->kat, np->max_h);
            return 0;
        }

        printf("   pochylenie: %+.1f st. (cel %g)  ->  %s (skracana) %.1f -> %.1f mm, %s (wypychana) %.1f -> %.1f mm\n",
               th, np->kat, SKROT_NOGI[A], *h, h_nowe, SKROT_NOGI[D], np->wypchnij * *h, np->wypchnij * h_nowe);

        pop_h = *h;
        pop_th = th;

        if (fabs(d) < p->min_krok)
        {
            // Mala poprawka: z przeregulowaniem, zeby serwo na pewno ruszylo i wrocilo na zadana
            double przeg = fmax(0.0, fmin(np->max_h, h_nowe + copysign(p->przereg, d)));
            stan_t n1 = r->stan;
            n1.skrocenie_nogi[A] = przeg;
            n1.skrocenie_nogi[D] = -np->wypchnij * przeg;
            kod = chod_etap(c, "pochylenie (przeregulowanie)", &n1, k, p->predkosc_petla, 1);
            if (kod == ROBOT_BLAD_STANU)
            {
                printf("   pochylenie: poprawka wyszlaby poza obszar nogi, nie robie jej: %s\n", r->opis_bledu);
                *h = r->stan.skrocenie_nogi[A];
                return 0;
            }
            if (kod != 0) { return kod; }
        }

        stan_t n2 = r->stan;
        n2.skrocenie_nogi[A] = h_nowe;
        n2.skrocenie_nogi[D] = -np->wypchnij * h_nowe;
        kod = chod_etap(c, "pochylenie (poprawka)", &n2, k, p->predkosc_petla, 1);
        if (kod == ROBOT_BLAD_STANU)
        {
            printf("   pochylenie: poprawka wyszlaby poza obszar nogi, nie robie jej: %s\n", r->opis_bledu);
            *h = r->stan.skrocenie_nogi[A];
            return 0;
        }
        if (kod != 0) { return kod; }

        *h = h_nowe;
    }

    return 0;
}

// Funkcja poprawiajaca przechyl po kroku
int chod_poziom(chod_t *c, int noga, kontrola_t k)
{
    robot_t *r = c->r;
    const chod_param_t *p = &c->p;

    if (!c->petla_ok || r->imu == NULL || r->tylko_sprawdz) { return 0; }

    int ma_pop = 0;
    double pop = 0.0;

    for (int it = 0; it <= p->iter; it++)
    {
        char etykieta[24];
        double e[2];
        snprintf(etykieta, sizeof(etykieta), "poziom%d", it);
        int kod = chod_zmierz(c, etykieta, k, e);
        if (kod != 0) { return kod; }

        double er = e[0];
        double ep = e[1];
        double blad = fmax(fabs(er), fabs(ep));

        if (ma_pop && blad > pop + p->blad_rosnie)
        {
            c->petla_ok = 0;
            printf("   regulacja WYLACZONA: blad wzrosl po poprawce (%.1f -> %.1f st.) - zly znak osi IMU albo model nogi? Dalej bez regulacji.\n", pop, blad);
            return 0;
        }
        pop = blad;
        ma_pop = 1;

        double gr = 0.0;
        double gp = 0.0;
        double gn2 = 1.0;
        int ok;
        if (noga < 0)
        {
            ok = fabs(er) < p->tol && fabs(ep) < p->tol;
        }
        else
        {
            wzmocnienie(noga, &gr, &gp);
            gn2 = gr * gr + gp * gp;
            ok = fabs((er * gr + ep * gp) / sqrt(gn2)) < p->tol;
        }

        if (ok)
        {
            printf("   regulacja: roll %+.1f, pitch %+.1f st. - w tolerancji (%g)\n", er, ep, p->tol);
            return 0;
        }

        if (it == p->iter)
        {
            printf("   regulacja: po %d poprawkach nadal roll %+.1f, pitch %+.1f st. (tol %g) - ide dalej\n", p->iter, er, ep, p->tol);
            return 0;
        }

        double dy[LICZBA_NOG] = {0.0, 0.0, 0.0, 0.0};
        if (noga < 0)
        {
            double dphi = -er * (PI / 180.0);
            double dpsi = -ep * (PI / 180.0);
            for (int n = 0; n < LICZBA_NOG; n++)
            {
                double X = BIODRO[n][0] * ROZSTAW_L / 2 * 1000.0;
                double Y = BIODRO[n][1] * ROZSTAW_W / 2 * 1000.0;
                dy[n] = p->k_petla * (Y * dphi - X * dpsi);
            }
        }
        else
        {
            dy[noga] = -p->k_petla * (er * gr + ep * gp) / gn2;     // mm wydluzenia stopy, ktore najlepiej kasuje blad
        }

        double d[LICZBA_NOG];
        int male[LICZBA_NOG];
        int jakies = 0;
        int jakies_male = 0;
        for (int n = 0; n < LICZBA_NOG; n++)
        {
            double krok = fmax(-p->max_krok, fmin(p->max_krok, dy[n]));
            double nowa = c->kor0[n] + fmax(-p->max_kor, fmin(p->max_kor, r->model.kor[n][1] - c->kor0[n] + krok));
            d[n] = nowa - r->model.kor[n][1];
            if (fabs(d[n]) < 0.5) { d[n] = 0.0; }
            male[n] = d[n] != 0.0 && fabs(d[n]) < p->min_krok;
            if (d[n] != 0.0) { jakies = 1; }
            if (male[n]) { jakies_male = 1; }
        }

        if (!jakies)
        {
            printf("   regulacja: roll %+.1f, pitch %+.1f st., ale poprawki sa za male albo na granicy (max-kor %g mm) - ide dalej\n", er, ep, p->max_kor);
            return 0;
        }

        printf("   regulacja: roll %+.1f, pitch %+.1f st.  ->  poprawki y [mm]:", er, ep);
        int pierwsza = 1;
        for (int n = 0; n < LICZBA_NOG; n++)
        {
            if (d[n] != 0.0) { printf("%s %s %+.1f", pierwsza ? "" : ",", SKROT_NOGI[n], d[n]); pierwsza = 0; }
        }
        if (jakies_male)
        {
            printf("  (z przeregulowaniem %g mm:", p->przereg);
            pierwsza = 1;
            for (int n = 0; n < LICZBA_NOG; n++)
            {
                if (male[n]) { printf("%s %s", pierwsza ? "" : ",", SKROT_NOGI[n]); pierwsza = 0; }
            }
            printf(")");
        }
        printf("\n");

        korekta_t zm[LICZBA_NOG];
        for (int n = 0; n < LICZBA_NOG; n++)
        {
            zm[n].noga = n;
            zm[n].dx = 0.0;
            zm[n].dy = d[n] + (male[n] ? copysign(p->przereg, d[n]) : 0.0);
        }

        kod = chod_koryguj(c, zm, LICZBA_NOG, k, p->predkosc_petla);
        if (kod == ROBOT_BLAD_STANU)
        {
            printf("   regulacja: poprawka wyszlaby poza obszar nogi, nie robie jej: %s\n", r->opis_bledu);
            return 0;
        }
        if (kod != 0) { return kod; }

        if (jakies_male)
        {
            korekta_t wr[LICZBA_NOG];
            int ile = 0;
            for (int n = 0; n < LICZBA_NOG; n++)
            {
                if (male[n]) { wr[ile].noga = n; wr[ile].dx = 0.0; wr[ile].dy = -copysign(p->przereg, d[n]); ile++; }
            }

            kod = chod_koryguj(c, wr, ile, k, p->predkosc_petla);
            if (kod == ROBOT_BLAD_STANU)
            {
                printf("   regulacja: poprawka wyszlaby poza obszar nogi, nie robie jej: %s\n", r->opis_bledu);
                return 0;
            }
            if (kod != 0) { return kod; }
        }
    }

    return 0;
}

// Kontekst kontroli podczas opuszczania nogi: zwykla kontrola IMU plus sledzenie, o ile zmienil sie przechyl od chwili przed opuszczaniem
typedef struct
{
    kontrola_t baza;               // kontrola IMU (moze byc pusta)
    imu_t *imu;
    double ref[2];                 // odczyt IMU w pozie stania
    double bm[2];                  // przechyl tuz przed opuszczaniem (wzgledem pozy stania)
    double zmiana;                 // najwieksza zmiana przechylu od bm w biezacym kroku [st.]
    char *opis;
    size_t rozmiar;
} kontrola_kontaktu_t;

static int kontrola_kontaktu(void *ctx)
{
    kontrola_kontaktu_t *k = (kontrola_kontaktu_t *)ctx;

    if (k->baza.fn != NULL)
    {
        int kod = k->baza.fn(k->baza.ctx);
        if (kod != 0) { return kod; }
    }

    double roll, pitch;
    if (imu_aktualny(k->imu, teraz(), &roll, &pitch) == -1)
    {
        snprintf(k->opis, k->rozmiar, "IMU: brak swiezych odczytow (czujnik odlaczony?)");
        return KOD_PRZECHYL;
    }

    double d = hypot(roll - k->ref[0] - k->bm[0], pitch - k->ref[1] - k->bm[1]);
    if (d > k->zmiana) { k->zmiana = d; }

    return 0;
}

// Funkcja opuszczajaca przeniesiona noge D
// Z IMU na biezaco: gdy stopa dotknie ziemi (przechyl zmieni sie o p->kontakt st.), noga nie schodzi nizej
int chod_opusc(chod_t *c, int D, double h, double wypchnij, kontrola_t kt)
{
    robot_t *r = c->r;
    const chod_param_t *p = &c->p;
    char nazwa[96];

    snprintf(nazwa, sizeof(nazwa), "%s: opuszczenie (na wysokosc sprzed uniesienia, korpus nadal pochylony)", SKROT_NOGI[D]);

    stan_t cel_k = r->stan;
    cel_k.podniesienie[D] = 0.0;
    cel_k.skrocenie_nogi[D] = -wypchnij * h;

    if (r->tylko_sprawdz || r->imu == NULL || p->kontakt <= 0.0 || p->kontakt_krokow < 2)
    {
        return chod_etap(c, nazwa, &cel_k, kt, 0, 0);
    }

    stan_t st0 = r->stan;
    double bm[2];
    int kod = chod_zmierz(c, "przed_opuszczeniem", kt, bm);
    if (kod != 0) { return kod; }

    kontrola_kontaktu_t kk = {kt, r->imu, {c->ref[0], c->ref[1]}, {bm[0], bm[1]}, 0.0, c->komunikat, sizeof(c->komunikat)};
    kontrola_t k = {kontrola_kontaktu, &kk};

    int n_k = p->kontakt_krokow;
    for (int i = 1; i <= n_k; i++)
    {
        double f = (double)i / n_k;
        stan_t s = st0;
        s.podniesienie[D] = st0.podniesienie[D] + f * (cel_k.podniesienie[D] - st0.podniesienie[D]);
        s.skrocenie_nogi[D] = st0.skrocenie_nogi[D] + f * (cel_k.skrocenie_nogi[D] - st0.skrocenie_nogi[D]);

        kk.zmiana = 0.0;
        kod = chod_etap(c, nazwa, &s, k, p->predkosc_petla, i > 1);
        if (kod != 0) { return kod; }

        if (kk.zmiana > p->kontakt && i < n_k)
        {
            printf("   opuszczenie: stopa %s dotknela ziemi po %.0f%% drogi (zmiana przechylu %.1f st.) - nizej nie schodze\n", SKROT_NOGI[D], f * 100.0, kk.zmiana);
            break;
        }
    }

    return 0;
}

// Wynik etapu w trybie "tylko sprawdz": zla faza jest tylko liczona i algorytm idzie dalej; poza tym kod wraca bez zmian
static int dalej(chod_t *c, int kod)
{
    if (c->r->tylko_sprawdz && kod == ROBOT_BLAD_STANU)
    {
        c->problemy++;
        return 0;
    }

    return kod;
}

// Kontekst kontroli podczas pochylenia: zwykla kontrola IMU plus przerwanie, gdy przechyl w kierunku pochylenia przekroczy cel
typedef struct
{
    kontrola_t baza;
    imu_t *imu;
    double ref[2];
    double u[2];                   // kierunek (roll, pitch) pochylenia
    double kat;
    double przekr;
    int D;
    int A;
    char *opis;
    size_t rozmiar;
} kontrola_pochylenia_t;

static int kontrola_pochylenia(void *ctx)
{
    kontrola_pochylenia_t *k = (kontrola_pochylenia_t *)ctx;

    if (k->baza.fn != NULL)
    {
        int kod = k->baza.fn(k->baza.ctx);
        if (kod != 0) { return kod; }
    }

    if (k->kat > 0.0 && k->przekr > 0.0)
    {
        double roll, pitch;
        if (imu_aktualny(k->imu, teraz(), &roll, &pitch) == -1)
        {
            snprintf(k->opis, k->rozmiar, "IMU: brak swiezych odczytow (czujnik odlaczony?)");
            return KOD_PRZECHYL;
        }

        double th = (roll - k->ref[0]) * k->u[0] + (pitch - k->ref[1]) * k->u[1];
        if (th > k->kat + k->przekr)
        {
            snprintf(k->opis, k->rozmiar, "pochylenie %s->%s przekroczylo cel: %+.1f st. (cel %g, limit +%g); roll %+.1f, pitch %+.1f",
                     SKROT_NOGI[k->D], SKROT_NOGI[k->A], th, k->kat, k->przekr, roll - k->ref[0], pitch - k->ref[1]);
            return KOD_PRZECHYL;
        }
    }

    return 0;
}

// Funkcja przenoszaca jedna noge n z podanymi parametrami: wychylenie, pochylenie (z regulacja IMU), uniesienie, krok, opuszczenie, powrot
int chod_noga_jedna(chod_t *c, int n, const noga_param_t *np)
{
    robot_t *r = c->r;
    const chod_param_t *p = &c->p;
    int D = n;
    int A = 3 - n;
    int suchy = r->tylko_sprawdz;
    int imu = (r->imu != NULL);
    char nazwa[256];
    int kod;

    double g[2];
    wzmocnienie(D, &g[0], &g[1]);
    double gn = hypot(g[0], g[1]);
    double u[2] = {g[0] / gn, g[1] / gn};                   // kierunek (roll, pitch) obrotu: stopa D w gore, A w dol
    double gain0 = (1.0 + np->wypchnij) * gn * p->wsp_modelu;   // st. przechylu na 1 mm skrocenia A (z wypchnieciem N), z poprawka na luzy
    // Na robocie pochylenie startuje od ulamka h i dochodzi z IMU; w trybie tylko_sprawdz sprawdzamy od razu PELNE h (najgorszy przypadek)
    double h = np->kat > 0.0 ? fmin(np->max_h, (suchy ? 1.0 : p->start_ulamek) * np->kat / gain0) : 0.0;

    kontrola_imu_t kb_p;
    kontrola_pochylenia_t kp = {chod_kontrola_ref(c, &kb_p), r->imu, {c->ref[0], c->ref[1]}, {u[0], u[1]}, np->kat, p->przekr_kata, D, A, c->komunikat, sizeof(c->komunikat)};
    kontrola_t kontrola = {NULL, NULL};
    if (imu) { kontrola.fn = kontrola_pochylenia; kontrola.ctx = &kp; }

    // Wychylenie po skosie: do przodu / w lewo [mm] (korpus wzgledem stop)
    double bf = 0.0;
    double bl = 0.0;
    if (np->wychyl != 0.0)
    {
        double stopy[LICZBA_NOG][2];
        double nx, ny;
        stopy_nominalne(&r->model, stopy);
        normalna_ku_a(stopy, D, &nx, &ny);
        bf = np->wychyl * nx;
        bl = np->wychyl * ny;
    }

    if (np->bok != 0.0 || np->wychyl != 0.0)
    {
        stan_t s = r->stan;
        s.przechylenie = -STRONA[A] * np->bok - bl;        // + = korpus w prawo wzgledem stop; bok: do strony nogi A, wychyl: wzdluz normalnej ku A
        for (int k = 0; k < LICZBA_NOG; k++) { s.x[k] -= bf; }     // korpus do przodu o bf = wszystkie stopy do tylu (cofniete po kroku)

        char opis_w[96] = "";
        char opis_b[64] = "";
        if (np->wychyl != 0.0) { snprintf(opis_w, sizeof(opis_w), "%g mm po skosie ku %s (do przodu %+.0f, w lewo %+.0f mm)", np->wychyl, SKROT_NOGI[A], bf, bl); }
        if (np->bok != 0.0) { snprintf(opis_b, sizeof(opis_b), "%g mm w bok ku %s", np->bok, SKROT_NOGI[A]); }
        snprintf(nazwa, sizeof(nazwa), "%s: wychylenie korpusu: %s%s%s (stopy stoja)", SKROT_NOGI[D], opis_w, (np->wychyl != 0.0 && np->bok != 0.0) ? " + " : "", opis_b);

        kod = dalej(c, chod_etap(c, nazwa, &s, kontrola, 0, 0));
        if (kod != 0) { return kod; }
    }

    stan_t s = r->stan;
    s.skrocenie_nogi[A] = h;
    s.skrocenie_nogi[D] = -np->wypchnij * h;
    if (np->kat > 0.0)
    {
        snprintf(nazwa, sizeof(nazwa), "%s: pochylenie ku %s (%s w gore o %.1f mm, %s wypchnieta w dol o %.1f mm, cel %g st.)",
                 SKROT_NOGI[D], SKROT_NOGI[A], SKROT_NOGI[A], h, SKROT_NOGI[D], np->wypchnij * h, np->kat);
        kod = dalej(c, chod_etap(c, nazwa, &s, kontrola, 0, 0));
        if (kod != 0) { return kod; }
    }

    if (imu && !suchy && np->kat > 0.0)
    {
        kod = chod_regul_kata(c, D, A, np, &h, u, gain0, kontrola);
        if (kod != 0) { return kod; }
    }

    // Od tej chwili kontrola wzgledem przechylu tuz przed uniesieniem (nie wzgledem pozy stania)
    kontrola_imu_t kb_t;
    kontrola_t kt = {NULL, NULL};
    if (imu && !suchy)
    {
        double e[2];
        kod = chod_zmierz(c, "przed_uniesieniem", kontrola, e);
        if (kod != 0) { return kod; }

        double baza[2] = {c->ref[0] + e[0], c->ref[1] + e[1]};
        kt = chod_kontrola(c, &kb_t, baza, p->imu_prog);
    }

    s = r->stan;
    s.skrocenie_nogi[D] = 0.0;
    s.podniesienie[D] = p->unies;
    snprintf(nazwa, sizeof(nazwa), "%s: uniesienie o %g mm (z wypchnietej pozycji)", SKROT_NOGI[D], p->unies);
    kod = dalej(c, chod_etap(c, nazwa, &s, kt, 0, 0));
    if (kod != 0) { return kod; }

    s = r->stan;
    s.x[D] += p->dlugosc;
    snprintf(nazwa, sizeof(nazwa), "%s: do przodu o %g mm", SKROT_NOGI[D], p->dlugosc);
    kod = dalej(c, chod_etap(c, nazwa, &s, kt, 0, 0));
    if (kod != 0) { return kod; }

    kod = dalej(c, chod_opusc(c, D, h, np->wypchnij, kt));
    if (kod != 0) { return kod; }

    if (p->luz != 0.0 && h > 0.0)
    {
        s = r->stan;
        s.skrocenie_nogi[A] = -p->luz;
        s.skrocenie_nogi[D] = 0.0;
        s.podniesienie[D] = 0.0;
        snprintf(nazwa, sizeof(nazwa), "%s: wraca w dol z zapasem na luzy (%g mm dalej), %s sie prostuje", SKROT_NOGI[A], p->luz, SKROT_NOGI[D]);
        kod = dalej(c, chod_etap(c, nazwa, &s, kontrola, 0, 0));
        if (kod != 0) { return kod; }

        s = r->stan;
        s.skrocenie_nogi[A] = 0.0;
        snprintf(nazwa, sizeof(nazwa), "%s: wraca na miejsce (po zapasie na luzy)", SKROT_NOGI[A]);
        kod = dalej(c, chod_etap(c, nazwa, &s, kontrola, 0, 0));
        if (kod != 0) { return kod; }
    }
    else
    {
        s = r->stan;
        s.skrocenie_nogi[A] = 0.0;
        s.skrocenie_nogi[D] = 0.0;
        s.podniesienie[D] = 0.0;
        snprintf(nazwa, sizeof(nazwa), "%s: wraca w dol, %s sie prostuje", SKROT_NOGI[A], SKROT_NOGI[D]);
        kod = dalej(c, chod_etap(c, nazwa, &s, kontrola, 0, 0));
        if (kod != 0) { return kod; }
    }

    if (np->bok != 0.0 || np->wychyl != 0.0)
    {
        s = r->stan;
        s.przechylenie = 0.0;
        for (int k = 0; k < LICZBA_NOG; k++) { s.x[k] += bf; }
        snprintf(nazwa, sizeof(nazwa), "%s: korpus z powrotem na srodek (stopy stoja)", SKROT_NOGI[D]);
        kod = dalej(c, chod_etap(c, nazwa, &s, kontrola, 0, 0));
        if (kod != 0) { return kod; }
    }

    return chod_poziom(c, p->poziom_4 ? -1 : D, kontrola);
}

// Funkcja przenoszaca noge n z jej parametrami (tabela NOGI_PARAM, pomiar, wartosci ogolne)
int chod_noga(chod_t *c, int n)
{
    const chod_param_t *p = &c->p;
    noga_param_t np = chod_param_nogi(p, n);

    if (p->z_pomiaru && POMIAR[n].ile > 0 && isnan(NOGI_PARAM[n].kat))
    {
        double wy = isnan(NOGI_PARAM[n].wychyl) ? p->wychyl_pom : NOGI_PARAM[n].wychyl;
        printf("   %s: z pomiaru: wychylenie %g mm, kat oderwania %.1f st. + zapas %g = cel %.1f st.\n", SKROT_NOGI[n], wy, kat_z_pomiaru(&POMIAR[n], wy), p->zapas_kata, np.kat);
    }

    printf("   %s: wychylenie %g mm ku %s, bok %g mm, cel pochylenia %g st., max-h %g mm, wypchnij %g\n",
           SKROT_NOGI[n], np.wychyl, SKROT_NOGI[3 - n], np.bok, np.kat, np.max_h, np.wypchnij);

    return chod_noga_jedna(c, n, &np);
}

// Funkcja odpychajaca: wszystkie 4 stopy do tylu o dlugosc kroku (korpus jedzie do przodu)
int chod_odepchniecie(chod_t *c)
{
    robot_t *r = c->r;
    const chod_param_t *p = &c->p;
    char nazwa[160];
    char dod[64] = "";

    stan_t s = r->stan;
    for (int k = 0; k < LICZBA_NOG; k++) { s.x[k] -= p->dlugosc + p->nadmiar; }

    kontrola_imu_t kb;
    kontrola_t kontrola = chod_kontrola_ref(c, &kb);

    if (p->nadmiar != 0.0) { snprintf(dod, sizeof(dod), " (w tym %g mm zapasu)", p->nadmiar); }
    snprintf(nazwa, sizeof(nazwa), "odepchniecie: 4 stopy o %g mm do tylu%s (korpus do przodu)", p->dlugosc + p->nadmiar, dod);

    int kod = dalej(c, chod_etap(c, nazwa, &s, kontrola, 0, 0));
    if (kod != 0) { return kod; }

    return chod_poziom(c, -1, kontrola);
}

// Funkcja cofajaca zapas po ostatniej nodze: 4 stopy o nadmiar do przodu (korpus cofa sie o zapas)
int chod_powrot(chod_t *c)
{
    robot_t *r = c->r;
    const chod_param_t *p = &c->p;
    char nazwa[160];

    if (p->nadmiar == 0.0) { return 0; }

    stan_t s = r->stan;
    for (int k = 0; k < LICZBA_NOG; k++) { s.x[k] += p->nadmiar; }

    kontrola_imu_t kb;
    kontrola_t kontrola = chod_kontrola_ref(c, &kb);

    snprintf(nazwa, sizeof(nazwa), "powrot: 4 stopy o %g mm do przodu (korpus cofa sie o zapas)", p->nadmiar);
    int kod = dalej(c, chod_etap(c, nazwa, &s, kontrola, 0, 0));
    if (kod != 0) { return kod; }

    return chod_poziom(c, -1, kontrola);
}

// Funkcja konczaca cykl: wraca JAWNIE do pozy startowej - korekty z regulacji kasowane do wartosci startowych, stopy x i korpus juz sa jak na starcie
int chod_poza_startowa(chod_t *c)
{
    robot_t *r = c->r;
    const chod_param_t *p = &c->p;

    if (p->bez_powrotu_start) { return 0; }

    kontrola_imu_t kb;
    kontrola_t kontrola = chod_kontrola_ref(c, &kb);

    stan_t s = r->stan;
    s.przechylenie = 0.0;
    for (int k = 0; k < LICZBA_NOG; k++) { s.skrocenie_nogi[k] = 0.0; s.podniesienie[k] = 0.0; }

    korekta_t zm[2 * LICZBA_NOG];
    int ile = 0;
    for (int n = 0; n < LICZBA_NOG; n++)
    {
        if (fabs(c->kor0[n] - r->model.kor[n][1]) > 0.3) { zm[ile].noga = n; zm[ile].dx = 0.0; zm[ile].dy = c->kor0[n] - r->model.kor[n][1]; ile++; }
    }
    for (int n = 0; n < LICZBA_NOG; n++)
    {
        if (fabs(r->model.kor[n][0]) > 0.3) { zm[ile].noga = n; zm[ile].dx = -r->model.kor[n][0]; zm[ile].dy = 0.0; ile++; }
    }

    if (ile > 0)
    {
        printf("   poza startowa: kasuje korekty z regulacji: ");
        for (int i = 0; i < ile; i++) { printf("%s%s x %+.1f y %+.1f", i > 0 ? ", " : "", SKROT_NOGI[zm[i].noga], zm[i].dx, zm[i].dy); }
        printf("\n");
    }

    if (r->tylko_sprawdz)
    {
        r->licznik++;
        printf("[%d] powrot do pozy startowej (korekty z regulacji kasowane)\n", r->licznik);
        return 0;
    }

    if (ile > 0)
    {
        int kod = chod_koryguj(c, zm, ile, kontrola, p->predkosc);
        if (kod != 0) { return kod; }
    }

    int kod = chod_etap(c, "powrot do pozy startowej", &s, kontrola, 0, 0);
    if (kod != 0) { return kod; }

    if (r->imu == NULL) { return 0; }

    double e[2];
    kod = chod_zmierz(c, "poza_startowa", kontrola, e);
    if (kod != 0) { return kod; }
    printf("   poza startowa: roll %+.1f, pitch %+.1f st. wzgledem odniesienia\n", e[0], e[1]);

    return chod_poziom(c, -1, kontrola);
}

// Funkcja wykonujaca zadana liczbe cykli: dwie pierwsze nogi, odepchniecie, dwie pozostale, powrot, poza startowa
int chod_przebieg(chod_t *c)
{
    const chod_param_t *p = &c->p;

    for (int cykl = 0; cykl < p->cykle; cykl++)
    {
        int kod;

        for (int i = 0; i < 2; i++)
        {
            kod = chod_noga(c, p->kolejnosc[i]);
            if (kod != 0) { return kod; }
        }

        kod = chod_odepchniecie(c);
        if (kod != 0) { return kod; }

        for (int i = 2; i < LICZBA_NOG; i++)
        {
            kod = chod_noga(c, p->kolejnosc[i]);
            if (kod != 0) { return kod; }
        }

        kod = chod_powrot(c);
        if (kod != 0) { return kod; }

        kod = chod_poza_startowa(c);
        if (kod != 0) { return kod; }
    }

    return 0;
}

// Podsumowanie trybu "tylko sprawdz": ile faz, ktore byly poza obszarem, zakresy stop i wzmocnienie nog
void chod_podsumowanie_sprawdzenia(const chod_t *c)
{
    const robot_t *r = c->r;
    const chod_param_t *p = &c->p;

    if (c->problemy > 0) { printf("Sprawdzono %d faz (%d cykli): %d faz POZA obszarem nog.\n", r->licznik, p->cykle, c->problemy); }
    else { printf("Sprawdzono %d faz (%d cykli): wszystko w obszarach nog.\n", r->licznik, p->cykle); }

    for (int n = 0; n < LICZBA_NOG; n++)
    {
        printf("   %s: stopa x %.0f..%.0f, y %.0f..%.0f mm\n", SKROT_NOGI[n], r->zakres[n][0], r->zakres[n][1], r->zakres[n][2], r->zakres[n][3]);
    }

    for (int n = 0; n < LICZBA_NOG; n++)
    {
        double g[2];
        wzmocnienie(n, &g[0], &g[1]);
        printf("   %s: 1 mm dluzszej nogi = roll %+.3f, pitch %+.3f st.  (przy kacie %g st. h = %.1f mm)\n", SKROT_NOGI[n], g[0], g[1], p->kat,
               p->kat / ((1.0 + p->wypchnij) * hypot(g[0], g[1]) * p->wsp_modelu));
    }
}