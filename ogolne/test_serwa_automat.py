"""Test powtarzalnosci, dokladnosci i histerezy serw jednej nogi (z odczytem jej enkoderow).

Uruchomienie (z katalogu rpi, bo stamtad czytany jest nogi.json):
    python3 ../ogolne/test_serwa_automat.py

Program pyta o noge (PL / PP / TL / TP) oraz o to, o ile mm unieść stopę w pozycji
startowej (jak --start-gora w robot.py; Enter = 0). Potem:
  1. wysyla pozycje startowa (poza stania z nogi.json albo zero, ze stopa uniesiona),
  2. sprawdza zakres: dla kazdego serwa (b, f, t) amplituda ruchu jest zmniejszana, jesli
     ktorys punkt wyszedlby poza zakres serwa albo poza dozwolony obszar nogi,
  3. po Enter wlacza zasilanie nogi i dla KAZDEGO serwa wykonuje ruch wokol pozycji startowej
     (biodro +-30, uda +-15 stopni) z kilkoma predkosciami, kilka razy,
  4. po dojechaniu do kazdego punktu odczytuje ramka E WSZYSTKIE 6 enkoderow Pico (takze innych nog),
  5. zapisuje wszystko do dane/pomiar_<noga>_<data>.csv i wypisuje podsumowanie
     (histereza, powtarzalnosc).

Noga ma wisiec swobodnie. Ctrl+C przerywa test i odcina zasilanie nogi.
"""
import math
import os
import statistics
import sys
import time
from datetime import datetime
from pathlib import Path

KATALOG_RPI = Path(__file__).resolve().parent.parent / "rpi"
sys.path.insert(0, str(KATALOG_RPI))
import robot as R  # noqa: E402  (robot.py z katalogu rpi)

# numer Pico -> port (popraw na swoje; na malince zwykle /dev/ttyACM0 i /dev/ttyACM1)
PORTY = {0: '/dev/ttyACM0', 1: '/dev/ttyACM1'}
# Pico, do ktorego podlaczone sa enkodery (multiplekser). None = to samo Pico, ktore steruje badana noga.
# Gdy enkodery sa tylko na Pico 1, a mierzysz noge z Pico 0 (PL, PP), zostaw 1: skrypt otworzy oba porty.
ENKODERY_NA_PICO = 1

AMPLITUDY = {"b": 15.0, "f": 25.0, "t": 25.0}   # [st.] wokol pozycji startowej: biodro, udo F, udo T
UKLAD = [0, 0.5, 1, 0.5, 0, -0.5, -1, -0.5, 0]  # kolejne cele jako ulamek amplitudy (kazdy punkt z obu stron)
PREDKOSCI = [5, 10, 20, 30]                     # [st./s]; 30 = max rampa firmware (jeden skok)
POWTORZEN = 2                                   # ile razy powtorzyc caly ukladu celow dla kazdej predkosci
CZAS_NA_KAT_S = 1.5                             # ile sekund mierzyc po dojechaniu do punktu
OKRES_ODCZYTU_S = 0.05                          # przerwa miedzy odczytami enkoderow
CZAS_USTALENIA_S = 1.0                          # pauza po dojechaniu do pozycji bazowej
V_DOJAZD = 10.0                                 # predkosc dojazdu do pozycji bazowej [st./s]
KROK_AMPLITUDY = 2.0                            # o tyle zmniejszana jest amplituda, gdy sie nie miesci
MIN_AMPLITUDA = 4.0                             # mniejszej amplitudy nie ma sensu mierzyc
NAZWY = {"b": "biodro", "f": "udo przednie (F)", "t": "udo tylne (T)"}


# ---------------------------------------------------------------- sprawdzanie zakresu
def powod_punktu(ust, n, s, baza, d):
    """None = punkt (serwo s przesuniete o d od pozycji bazowej, reszta w bazie) jest dozwolony; inaczej powod."""
    kat = baza[s] + d
    lo, hi = R.zakres_serwa(ust, n, s)
    if not lo <= kat <= hi:
        return f"serwo {s}: {kat:.1f} poza zakresem {lo:.1f}..{hi:.1f}"
    if s == "b":
        return None
    uf = baza["f"] + (d if s == "f" else 0.0)
    ut = baza["t"] + (d if s == "t" else 0.0)
    alfy = R.alfy_z_u(ust, n, uf, ut)
    if alfy is None:
        return None           # brak 'pion' - geometrii nogi nie da sie sprawdzic (ostrzezenie wypisane wczesniej)
    x, y = R.fk(ust["model"], alfy[0], alfy[1])
    return R.powod_alfy(ust, n, alfy[0], alfy[1], x, y)


def dobierz_amplitude(ust, n, s, baza, zadana):
    """Najwieksza amplituda <= zadana, dla ktorej wszystkie punkty (+-amp, +-amp/2) sa dozwolone; None gdy < MIN."""
    amp = zadana
    while amp >= MIN_AMPLITUDA - 1e-9:
        powody = [powod_punktu(ust, n, s, baza, znak * ulamek * amp)
                  for znak in (1, -1) for ulamek in (0.5, 1.0)]
        powody = [p for p in powody if p]
        if not powody:
            return amp
        amp -= KROK_AMPLITUDY
    return None


# ---------------------------------------------------------------- enkodery
def odczytaj_enkodery(pico):
    """Ramka E -> surowe wartosci WSZYSTKICH 6 enkoderow tego Pico (0-4095, -1 blad I2C, -2 brak magnesu) albo None."""
    pico.lacze.reset_input_buffer()
    pico.wyslij("E")
    koniec = time.monotonic() + 0.4
    while time.monotonic() < koniec:
        tekst = pico.lacze.readline().decode(errors="replace").strip()
        if tekst.startswith("E "):
            wartosci = tekst.split()[1:]
            if len(wartosci) == 6:
                try:
                    return [int(w) for w in wartosci]
                except ValueError:
                    return None
    return None


def wzgledny_kat(raw, ref):
    """Kat enkodera wzgledem odczytu odniesienia [st.], z uwzglednieniem przejscia 4095 -> 0."""
    return ((raw - ref + 2048) % 4096 - 2048) * 360.0 / 4096.0


# ---------------------------------------------------------------- test
def main():
    os.chdir(KATALOG_RPI)                                   # nogi.json jest obok robot.py

    nazwa = input("Ktora noga (PL / PP / TL / TP): ").strip().upper()
    n = R.nr_nogi(nazwa)
    tekst = input("O ile mm unieść stopę w pozycji startowej [Enter = 0]: ").strip().replace(",", ".")
    gora = float(tekst) if tekst else 0.0

    ust = R.wczytaj()
    nr_pico = ust["nogi"][str(n)]["pico"]
    lok = ust["nogi"][str(n)]["lok"]
    kanaly = [3 * lok + i for i in range(3)]               # kanaly serw (i enkoderow) tej nogi: b, f, t
    port = PORTY[nr_pico]
    print(f"\nNoga {R.ET[n]}: Pico {nr_pico} ({port}), kanaly {kanaly[0]}-{kanaly[-1]}, uniesienie {gora:g} mm")

    pico = R.Pico(port, nr_pico)
    nr_enk = nr_pico if ENKODERY_NA_PICO is None else ENKODERY_NA_PICO
    if nr_enk == nr_pico:
        pico_enk = pico
    else:
        print(f"Enkodery odczytywane z Pico {nr_enk} ({PORTY[nr_enk]}), serwa nogi na Pico {nr_pico}.")
        pico_enk = R.Pico(PORTY[nr_enk], nr_enk)
    robot = None
    plik = None
    try:
        robot = R.Robot(ust, {nr_pico: pico}, [n], start_poza=True, start_gora=gora, start_bark_prawe=0.0)
        baza = {s: robot.kat_startowy(n, s) for s in R.SERWA}
        if R.alfy_z_u(ust, n, baza["f"], baza["t"]) is None:
            print("[UWAGA] brak zapisanego 'pion' ud w nogi.json: geometria nogi nie jest sprawdzana "
                  "(uniesienie stopy tez nie dziala), sprawdzany jest tylko zakres serw.")

        # --- sprawdzenie zakresu
        amp = {}
        print("\nZakres testu (kąty programu: + na zewnątrz):")
        for s in R.SERWA:
            a = dobierz_amplitude(ust, n, s, baza, AMPLITUDY[s])
            amp[s] = a
            if a is None:
                print(f"  {NAZWY[s]:18s}: baza {baza[s]:7.1f}  POMINIETE (nie miesci sie nawet +-{MIN_AMPLITUDA:g})")
            else:
                uwaga = "" if a == AMPLITUDY[s] else f"  (zmniejszona z +-{AMPLITUDY[s]:g}, bo punkt poza dozwolonym obszarem)"
                print(f"  {NAZWY[s]:18s}: baza {baza[s]:7.1f}  +-{a:g}  [{baza[s] - a:.1f} ... {baza[s] + a:.1f}]{uwaga}")
        if all(a is None for a in amp.values()):
            print("Nic do zmierzenia. Koniec.")
            return
        ruchow = sum(len(UKLAD) for a in amp.values() if a) * len(PREDKOSCI) * POWTORZEN
        print(f"Predkosci {PREDKOSCI} st./s, {POWTORZEN} powtorzenia, {ruchow} ruchow - to potrwa kilkanascie minut.")

        # --- plik wynikowy
        folder = Path(__file__).resolve().parent.parent / "dane"
        folder.mkdir(exist_ok=True)
        sciezka = folder / f"pomiar_{R.ET[n]}_{datetime.now():%Y%m%d_%H%M%S}.csv"
        plik = open(sciezka, "w", newline="", encoding="utf-8")
        plik.write(f"# noga {R.ET[n]}, Pico {nr_pico}, kanaly {kanaly}, enkodery z Pico {nr_enk}, uniesienie {gora:g} mm\n")
        plik.write("# baza (kat programu): " + ", ".join(f"{s}={baza[s]:.2f}" for s in R.SERWA) + "\n")
        plik.write("# amplitudy: " + ", ".join(f"{s}={amp[s]}" for s in R.SERWA) + f"; predkosci {PREDKOSCI}; powtorzen {POWTORZEN}\n")
        plik.write("# enkN_raw: surowy odczyt AS5600 na kanale N multipleksera (0-4095; -1 blad I2C, -2 brak magnesu), kat = raw*360/4096; zapisane WSZYSTKIE 6 kanalow Pico\n")
        plik.write("czas_s,przegub,predkosc_deg_s,powtorzenie,nr_celu,zadany_kat,komenda_S,od_dojazdu_s,"
                   "enk0_raw,enk1_raw,enk2_raw,enk3_raw,enk4_raw,enk5_raw\n")

        # --- pozycja startowa i zasilanie
        robot.odetnij_wszystko()
        robot.wyslij_start_szybko()
        print("\nPico stoi w pozycji startowej (zasilanie nogi jeszcze odciete).")
        print("Jesli serwa zasilasz z zasilacza: wlacz teraz Output. Noga ma wisiec swobodnie, bez kontaktu z podlozem.")
        if input("Enter = wlacz zasilanie nogi i zacznij test (q = koniec): ").strip().lower() == "q":
            return
        robot.przekaznik(n, True)
        time.sleep(1.0)

        # --- ruchy
        t0 = time.monotonic()
        wiersze = {}          # (s, v, powtorzenie, nr_celu) -> lista (od_dojazdu, [enk b, f, t])
        for s in R.SERWA:
            if amp[s] is None:
                continue
            print(f"\n=== {NAZWY[s]} (kanal {kanaly[R.SERWA.index(s)]}), +-{amp[s]:g} st. ===")
            for v in PREDKOSCI:
                for powt in range(1, POWTORZEN + 1):
                    robot.jedz({(n, q): baza[q] for q in R.SERWA}, v=V_DOJAZD)
                    time.sleep(CZAS_USTALENIA_S)
                    print(f"  predkosc {v:g} st./s, powtorzenie {powt}/{POWTORZEN}")
                    for nr_celu, ulamek in enumerate(UKLAD):
                        cel = baza[s] + ulamek * amp[s]
                        robot.jedz({(n, s): cel}, v=v)
                        if robot.zablokowano:
                            print("    [UWAGA] ruch skrocony przez 'blokade' (bark + udo T); punkt nie osiagniety")
                        zadany = robot.cmd[(n, s)] - baza[s]
                        komenda = robot.surowe(n, s, robot.cmd[(n, s)])
                        poczatek = time.monotonic()
                        probek = 0
                        while time.monotonic() - poczatek < CZAS_NA_KAT_S:
                            enk = odczytaj_enkodery(pico_enk)
                            if enk is None:
                                continue
                            od = time.monotonic() - poczatek
                            plik.write(f"{time.monotonic() - t0:.3f},{s},{v:g},{powt},{nr_celu},{zadany:.2f},"
                                       f"{komenda:.2f},{od:.3f}," + ",".join(str(w) for w in enk) + "\n")
                            wiersze.setdefault((s, v, powt, nr_celu), []).append((od, enk))
                            probek += 1
                            time.sleep(OKRES_ODCZYTU_S)
                        if probek == 0:
                            print(f"    brak odpowiedzi enkoderow w punkcie {nr_celu} (ramka E)")
        plik.flush()

        # --- powrot do bazy
        robot.jedz({(n, q): baza[q] for q in R.SERWA}, v=V_DOJAZD)

        # --- podsumowanie
        podsumuj(wiersze, amp)
        print(f"\nZapisano: {sciezka}")
    except KeyboardInterrupt:
        print("\nPrzerwano (Ctrl+C).")
    finally:
        if robot:
            robot.odetnij_wszystko()
            print("[zasilanie] noga ODCIETA")
        pico.zamknij()
        if nr_enk != nr_pico:
            pico_enk.zamknij()
        if plik:
            plik.close()


def kanal_ruchomy(klucze, wiersze):
    """Kanal enkodera (0-5), ktory najbardziej sie poruszyl w tej serii (rozstep kata) i ten rozstep [st.]; (None, 0) gdy zaden."""
    najlepszy, rozstep_max = None, 0.0
    for kanal in range(6):
        wart = [e[kanal] for k in klucze for _, e in wiersze[k] if e[kanal] >= 0]
        if len(wart) < 2:
            continue
        ref = wart[0]
        katy = [wzgledny_kat(w, ref) for w in wart]
        rozstep = max(katy) - min(katy)
        if rozstep > rozstep_max:
            najlepszy, rozstep_max = kanal, rozstep
    return najlepszy, rozstep_max


def podsumuj(wiersze, amp):
    """Histereza i powtarzalnosc z enkodera, ktory poruszal sie razem z badanym serwem (kat wzgledny, ustalone odczyty)."""
    print("\n================ PODSUMOWANIE ================")
    print("Enkoder badanego serwa jest wykrywany automatycznie: bierzemy kanal, ktory sie najbardziej poruszyl.")
    print("histereza = roznica sredniego odczytu w tym samym punkcie po dojechaniu z dwoch stron;")
    print("powtarzalnosc = rozstep sredniego odczytu miedzy powtorzeniami (ten sam punkt, ten sam kierunek).")
    for s in R.SERWA:
        if amp.get(s) is None:
            continue
        klucze = [k for k in wiersze if k[0] == s]
        if not klucze:
            continue
        idx, ruch = kanal_ruchomy(klucze, wiersze)
        if idx is None or ruch < 1.0:
            print(f"\n{NAZWY[s]}: zaden enkoder nie poruszyl sie o wiecej niz 1 st. "
                  "(blad I2C / brak magnesu / enkoder niepodlaczony?)")
            continue
        ref = next(e[idx] for k in sorted(klucze) for _, e in wiersze[k] if e[idx] >= 0)
        print(f"\n{NAZWY[s]} (+-{amp[s]:g} st.), enkoder na kanale {idx} (zmierzony zakres {ruch:.1f} st.):")
        print("  predkosc   histereza w punktach (-A/2, 0, +A/2) [st.]      powtarzalnosc max [st.]   skok -A..+A [st.]")
        for v in sorted({k[1] for k in klucze}):
            # srednie ustalonych odczytow: (ulamek, kierunek dojazdu) -> lista srednich z kolejnych powtorzen
            srednie = {}
            for (ss, vv, powt, nr), probki in wiersze.items():
                if ss != s or vv != v:
                    continue
                ulamek = UKLAD[nr]
                poprz = UKLAD[nr - 1] if nr > 0 else 0
                kier = 1 if ulamek > poprz else (-1 if ulamek < poprz else 0)
                ust_ = [wzgledny_kat(e[idx], ref) for od, e in probki if od >= 0.5 and e[idx] >= 0]
                if ust_ and kier != 0:
                    srednie.setdefault((ulamek, kier), []).append(statistics.mean(ust_))
            hist = []
            for u in (-0.5, 0.0, 0.5):
                gora_, dol_ = srednie.get((u, 1)), srednie.get((u, -1))
                hist.append(abs(statistics.mean(gora_) - statistics.mean(dol_)) if gora_ and dol_ else None)
            rozstepy = [max(w) - min(w) for w in srednie.values() if len(w) > 1]
            skok = None
            plus = srednie.get((1.0, 1))
            minus = srednie.get((-1.0, -1))
            if plus and minus:
                skok = abs(statistics.mean(plus) - statistics.mean(minus))
            f = lambda x: "  -  " if x is None else f"{x:5.2f}"
            print(f"  {v:5g}      {f(hist[0])}  {f(hist[1])}  {f(hist[2])}"
                  f"                         {f(max(rozstepy) if rozstepy else None)}"
                  f"                    {f(skok)}  (zadano {2 * amp[s]:g})")


if __name__ == "__main__":
    main()