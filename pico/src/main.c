// Biblioteki
#include <stdio.h>
#include "pico/stdlib.h"
#include "serwo.h"
#include "serwo_pwm.h"
#include "protokol.h"
#include "przekaznik.h"

// Definicje parametrow
#define ROZMIAR_BUFORA 32
#define LICZBA_SERW 6
#define PREDKOSC_MAX_DEG_S 30.0f
#define OKRES_RAMPY_US 20000
#define LIMIT_BARK_DEG 90.0f
#define LIMIT_UDO_DEG 90.0f
#define LICZBA_NOG 2
#define SERWA_NA_NOGE 3

// Main
int main()
{
    przekaznik_init(PRZEKAZNIK_NOGA_A_PIN);
    przekaznik_init(PRZEKAZNIK_NOGA_B_PIN);
    przekaznik_init(PRZEKAZNIK_GLOWNY_PIN);
    stdio_init_all();

    serwo_t serwa [LICZBA_SERW] = 
    {
        {   // Kanal 0: barkL
            .numer_pinu = 0,
            .kierunek = 1,
            .kat_minimalny_deg = -LIMIT_BARK_DEG,
            .kat_maksymalny_deg = LIMIT_BARK_DEG,
            .trym_zera_us = 0
        },

        {   // Kanal 1: udo_FL
            .numer_pinu = 1,
            .kierunek = 1,
            .kat_minimalny_deg = -LIMIT_UDO_DEG,
            .kat_maksymalny_deg = LIMIT_UDO_DEG,
            .trym_zera_us = 0,
            .offset_deg = 90
        },

        {   // Kanal 2: udo_BL
            .numer_pinu = 2,
            .kierunek = 1,
            .kat_minimalny_deg = -LIMIT_UDO_DEG,
            .kat_maksymalny_deg = LIMIT_UDO_DEG,
            .trym_zera_us = 0,
            .offset_deg = 90
        },

        {   // Kanal 3: barkR
            .numer_pinu = 3,
            .kierunek = 1,
            .kat_minimalny_deg = -LIMIT_BARK_DEG,
            .kat_maksymalny_deg = LIMIT_BARK_DEG,
            .trym_zera_us = 0,
            .offset_deg = 0
        },

        {   // Kanal 4: udo_FR
            .numer_pinu = 4,
            .kierunek = 1,
            .kat_minimalny_deg = -LIMIT_UDO_DEG,
            .kat_maksymalny_deg = LIMIT_UDO_DEG,
            .trym_zera_us = 0,
            .offset_deg = 90
        },

        {   // Kanal 5: udo_BR
            .numer_pinu = 5,
            .kierunek = 1,
            .kat_minimalny_deg = -LIMIT_UDO_DEG,
            .kat_maksymalny_deg = LIMIT_UDO_DEG,
            .trym_zera_us = 0,
            .offset_deg = 90
        }
    };

    float aktualny_kat[LICZBA_SERW];
    float cel_kat[LICZBA_SERW];
    bool noga_w_ruchu[LICZBA_NOG] = {false, false};

    for(int i = 0; i < LICZBA_SERW; i++)
    {
        serwo_init(&serwa[i]);
        serwo_ustaw_kat(&serwa[i], serwa[i].offset_deg);
        aktualny_kat[i] = serwa[i].offset_deg;
        cel_kat[i] = serwa[i].offset_deg;
    }


    char bufor[ROZMIAR_BUFORA];
    uint8_t pojemnosc_bufora = 0;
    bool bufor_overflow_flag = false;
    uint32_t czas_ostatniej_rampy = 0;

    while (1)
    {
        int temp_znak = getchar_timeout_us(0);
        int kanal;
        float kat;

        int numer_przekaznika;
        int stan;

        if (temp_znak != PICO_ERROR_TIMEOUT && bufor_overflow_flag != true)
        {
            if (pojemnosc_bufora == ROZMIAR_BUFORA - 1 && temp_znak != '\n')
            {
                printf("Bufor przepelniony!, kasuje bufor\n");
                pojemnosc_bufora = 0;
                bufor_overflow_flag = true;

            }
            else
            {
                if (temp_znak != '\n')
                {
                    bufor[pojemnosc_bufora] = temp_znak;
                    pojemnosc_bufora++;
                }
                else
                {
                    if (pojemnosc_bufora > 0 && bufor[pojemnosc_bufora - 1] == '\r')
                    {
                        pojemnosc_bufora--;
                    }
                    bufor[pojemnosc_bufora] = '\0';
                

                    if (parsuj_ramke_kat(bufor, &kanal, &kat) && kanal < LICZBA_SERW)
                    {
                        cel_kat[kanal] = kat;
                        noga_w_ruchu[kanal / SERWA_NA_NOGE] = true;
                    }
                    if (parsuj_ramke_zasilanie(bufor, &numer_przekaznika, &stan))
                    {
                        if (numer_przekaznika == 0) { przekaznik_zasilanie(PRZEKAZNIK_NOGA_A_PIN, stan == 1); }
                        if (numer_przekaznika == 1) { przekaznik_zasilanie(PRZEKAZNIK_NOGA_B_PIN, stan == 1); }
                        if (numer_przekaznika == 2) { przekaznik_zasilanie(PRZEKAZNIK_GLOWNY_PIN, stan == 1); }

                    }

                    pojemnosc_bufora = 0;
                }

            }
        }
        
        if (temp_znak == '\n') { bufor_overflow_flag = false; }

        uint32_t teraz = time_us_32();
        
        if (teraz - czas_ostatniej_rampy >= OKRES_RAMPY_US) 
        {    
            czas_ostatniej_rampy = teraz;
            float krok;
            krok = PREDKOSC_MAX_DEG_S * (OKRES_RAMPY_US / 1e6f);

            for (int i = 0; i < LICZBA_SERW; i++)
                {
                    float roznica_kat = cel_kat[i] - aktualny_kat[i];

                    if (roznica_kat > krok) { aktualny_kat[i] += krok; }
                    else if (roznica_kat < -krok) { aktualny_kat[i] -= krok; }
                    else { aktualny_kat[i] = cel_kat[i]; }

                    serwo_ustaw_kat(&serwa[i], aktualny_kat[i]);
                }

            for (int n = 0; n < LICZBA_NOG; n++)
            {
                if (!noga_w_ruchu[n]) { continue; }

                bool na_miejscu = true;
                for (int s = 0; s < SERWA_NA_NOGE; s++)
                {
                    int i = n * SERWA_NA_NOGE + s;
                    if (aktualny_kat[i] != cel_kat[i]) { na_miejscu = false; }
                }

                if (na_miejscu)
                {
                    char ramka[8];
                    buduj_ramke_gotowa(ramka, sizeof(ramka), n);
                    fputs(ramka, stdout);
                    noga_w_ruchu[n] = false;
                }
            }
        }
    }

    return 0;
}