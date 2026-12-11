// Biblioteki
#include "protokol.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

// Funkcja formujaca ramke do przekaznywania zadanego kata
int buduj_ramke_kat(char *bufor, size_t rozmiar, int kanal, float kat)
{
    return snprintf(bufor, rozmiar, "S %d %.2f\n", kanal, kat);
}

// Funkcja odczytujaca z ramki numer nogi, ktora doszla do zadanej pozycji
int parsuj_ramke_gotowa(const char *linia, int *noga)
{
    int n;
    int pozycja;

    if (sscanf(linia, "G %d%n", &n, &pozycja) != 1) { return 0; }
    if (linia[pozycja] != '\0') { return 0; }
    if (n < 0 || n > 1) { return 0; }

    *noga = n;

    return 1;
}

// Funkcja odczytuje z ramki kanal i wartosc kata
int parsuj_ramke_kat(const char *linia, int *kanal, float *kat)
{
    if (linia[0] != 'S' || linia[1] != ' ') { return 0; }

    char *koniec_kanalu;
    long k = strtol(linia + 2, &koniec_kanalu, 10);

    if (k < 0 || k > 255) { return 0; }
    if (koniec_kanalu == linia + 2 || *koniec_kanalu != ' ') { return 0; }

    char *koniec_kata;
    float a = strtof(koniec_kanalu, &koniec_kata);

    if (!isfinite(a)) { return 0; }
    if (koniec_kanalu == koniec_kata) { return 0; }

    *kanal = (int)k;
    *kat = a;

    return 1;
}

// Funkcja parsujaca ramke sterowania przekaznikiem
int parsuj_ramke_zasilanie(const char *linia, int *numer_przekaznika, int *stan)
{
    int n;
    int s;
    int pozycja;

    int wczytane = sscanf(linia, "Z %d %d%n", &n, &s, &pozycja);

    if (wczytane != 2) { return 0; }
    while (linia[pozycja] == ' ' || linia[pozycja] == '\n' || linia[pozycja] == '\r') { pozycja++; }
    if(linia[pozycja] != '\0') { return 0; }

    if (n < 0 || n > 2 || s < 0 || s > 1) { return 0; }

    *numer_przekaznika  = n;
    *stan = s;

    return 1;
}

// Funkcja budujaca ramke sterowania przekaznikiem
int buduj_ramke_zasilanie(char *bufor, size_t rozmiar, int numer_przekaznika, int stan)
{
    return snprintf(bufor, rozmiar, "Z %d %d\n", numer_przekaznika, stan);
}

// Funkcja budujaca ramke mowiaca ze noga doszla do zadanej pozycji
int buduj_ramke_gotowa(char *bufor, size_t rozmiar, int noga)
{
    return snprintf(bufor, rozmiar, "G %d\n", noga);
}

// Funkcja budujaca ramke ruchu przegubu chwytaka
int buduj_ramke_chwytak_ruch(char *bufor, size_t rozmiar, int przegub, float kat)
{
    return snprintf(bufor, rozmiar, "R %d %.2f\n", przegub, kat);
}

// Funkcja budujaca ramke chwytu
int buduj_ramke_chwytak_chwyt(char *bufor, size_t rozmiar, int chwyc)
{
    return snprintf(bufor, rozmiar, "RO %d\n", chwyc);
}

int buduj_ramke_chwytak_ruch(char *bufor, size_t rozmiar, int przegub, float kat, float predkosc)
{
    return snprintf(bufor, rozmiar, "R %d %.2f %.2f\n", przegub, kat, predkosc);
}