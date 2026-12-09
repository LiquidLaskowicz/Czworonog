#!/bin/sh
# Start robota: blynk.py przekazuje komendy z Blynka do programu robota
# Kompilacja (raz, w katalogu rpi): gcc -O2 -o robot *.c -lm
# Token Blynka w zmiennej BLYNK_TOKEN (ustawia ja usluga robot.service z pliku ~/blynk.env)
cd "$(dirname "$0")"
python3 -u ../ogolne/blynk.py | ./robot