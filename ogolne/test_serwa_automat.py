"""Test powtarzalnosci i dokladnosci pozycjonowania serw jednej nogi.

Po uruchomieniu pyta o noge (PL / PP / TL / TP). Potem dla kazdego z trzech
przegubow tej nogi (biodro, udo przednie, udo tylne) wykonuje sekwencje katow
KATY wokol zera danego przegubu, a przez caly czas odczytuje WSZYSTKIE trzy
enkodery tej nogi (ramka E) i zapisuje je do pliku CSV.

Noga powinna wisiec swobodnie (bez kontaktu z podlozem).
"""
import math
import sys
import time
from datetime import datetime
from pathlib import Path

import serial

BAUD = 115200

# numer Pico -> port COM (popraw na swoje)
PORTY = {0: '/dev/ttyACM0', 1: '/dev/ttyACM1'}

# nazwa nogi: (pico, lok), lok = miejsce nogi na Pico (0: kanaly 0-2, 1: kanaly 3-5)
# przepisz z nogi.json, jesli wpisano tam inne okablowanie
NOGI = {
    'PL': (0, 0), 'PP': (0, 1),
    'TL': (1, 0), 'TP': (1, 1),
}

PRZEGUBY = ['biodro', 'udo przednie', 'udo tylne']
ZERO_S = [0.0, 90.0, 90.0]     # zero serwa w komendzie S (jak w robot.py)

KATY = [0, 10, 0, -10, 0, 20, 0, -20, 0]   # kolejne katy zadane wzgledem zera przegubu [deg]
CZAS_NA_KAT_S = 2.0                         # ile sekund trzymac kazdy kat
CZAS_USTALENIA_S = 3.0                      # czas na dojscie do zera przed kazda seria
OKRES_ODCZYTU_S = 0.05                      # przerwa miedzy kolejnymi odczytami enkoderow
ENKODER_LICZBA = 6                          # tyle wartosci zwraca Pico w ramce E


def wyslij(ser, tekst):
    ser.write((tekst + "\n").encode())


def odczytaj_enkodery(ser):
    """Wysyla ramke E i zwraca liste 6 surowych wartosci (0-4095, -1 blad I2C, -2 brak magnesu)."""
    ser.reset_input_buffer()
    wyslij(ser, "E")
    koniec = time.monotonic() + 0.3
    while time.monotonic() < koniec:
        linia = ser.readline().decode('utf-8', errors='ignore').strip()
        if linia.startswith("E "):
            czesci = linia.split()[1:]
            if len(czesci) == ENKODER_LICZBA:
                try:
                    return [int(x) for x in czesci]
                except ValueError:
                    pass
    return None


def na_stopnie(raw):
    return raw * 360.0 / 4096.0 if raw >= 0 else math.nan


def ustaw_zera(ser, kanaly):
    for przegub, kanal in enumerate(kanaly):
        wyslij(ser, f"S {kanal} {ZERO_S[przegub]:.2f}")


# --- wybor nogi -------------------------------------------------------------
nazwa = input("Ktora noga (PL / PP / TL / TP): ").strip().upper()
if nazwa not in NOGI:
    sys.exit(f"Nieznana noga: {nazwa!r}. Dozwolone: {', '.join(NOGI)}")

pico, lok = NOGI[nazwa]
PORT = PORTY[pico]
KANALY = [3 * lok + p for p in range(3)]    # kanaly serw (i enkoderow) tej nogi

print(f"Noga {nazwa}: Pico {pico} ({PORT}), kanaly {KANALY[0]}-{KANALY[-1]}")
print("Noga ma wisiec swobodnie. Test ruszy kazdym z 3 przegubow o +/-20 stopni wokol zera.")
input("Enter = start, Ctrl+C = przerwanie: ")

folder = Path(__file__).parent.parent / "dane"
folder.mkdir(exist_ok=True)
plik_wyjsciowy = folder / f"pomiar_{nazwa}_{datetime.now():%Y%m%d_%H%M%S}.csv"

with serial.Serial(PORT, baudrate=BAUD, timeout=0.05) as ser, \
        open(plik_wyjsciowy, 'w', newline='') as plik:

    time.sleep(2)               # chwila na ustabilizowanie polaczenia
    ser.reset_input_buffer()

    plik.write("czas_s,przegub,zadany_deg,komenda_S,"
               "enk_biodro_raw,enk_udo_przednie_raw,enk_udo_tylne_raw\n")

    try:
        # najpierw zera, dopiero potem zasilanie nogi (zeby serwa nie skoczyly gdzie indziej)
        ustaw_zera(ser, KANALY)
        time.sleep(0.5)
        wyslij(ser, f"Z {lok} 1")
        t0 = time.monotonic()

        for przegub, nazwa_przegubu in enumerate(PRZEGUBY):
            kanal = KANALY[przegub]
            zero = ZERO_S[przegub]
            print(f"\n--- {nazwa_przegubu} (kanal {kanal}) ---")

            ustaw_zera(ser, KANALY)
            time.sleep(CZAS_USTALENIA_S)

            for kat in KATY:
                komenda = zero + kat
                wyslij(ser, f"S {kanal} {komenda:.2f}")
                koniec = time.monotonic() + CZAS_NA_KAT_S

                while time.monotonic() < koniec:
                    raw = odczytaj_enkodery(ser)
                    if raw is None:
                        print("brak odpowiedzi na ramke E")
                        continue
                    mojeraw = [raw[k] for k in KANALY]
                    czas = time.monotonic() - t0
                    plik.write(f"{czas:.3f},{nazwa_przegubu},{kat},{komenda:.2f},"
                               + ",".join(str(r) for r in mojeraw) + "\n")
                    opis = "  ".join(f"{na_stopnie(r):7.2f}" for r in mojeraw)
                    print(f"zadany {kat:+4d}  enkodery [deg]: {opis}")
                    time.sleep(OKRES_ODCZYTU_S)
    finally:
        # zawsze: zera i odciecie zasilania nogi
        try:
            ustaw_zera(ser, KANALY)
            time.sleep(CZAS_USTALENIA_S)
            wyslij(ser, f"Z {lok} 0")
        except serial.SerialException:
            pass

print("Zapisano:", plik_wyjsciowy)