import os
import sys
import time

import paho.mqtt.client as mqtt

HOST = os.environ.get("BLYNK_HOST", "blynk.cloud")
PORT = 8883  # TLS
KEEPALIVE = 45  # zalecane przez Blynk
GRACE_S = float(os.environ.get("BLYNK_GRACE", "2"))  # tuz po polaczeniu Blynk moze dosylac stare wartosci - pomijamy je

# Nazwa datastreamu w Blynku -> pin, ktorego uzywa main.c (wielkosc liter bez znaczenia)
PINY = {
    "bark": "V0",
    "ramie_r": "V1",
    "ramie_l": "V2",
    "tryb": "V3",
    "ruch_przod": "V4",
    "ruch_tyl": "V5",
    "obrot_prawo": "V6",
    "obrot_lewo": "V7",
    "chwytak": "V8",
    "zasilanie": "V9",
    "chwykat_gora": "V10",
    "chwykat_dol": "V11",
    "wybor_nogi_test": "V12",
}

polaczono_o = 0.0


def on_connect(client, userdata, flags, reason_code, properties):
    global polaczono_o
    if reason_code.is_failure:
        print(f"Blad polaczenia: {reason_code}", file=sys.stderr)
        return
    polaczono_o = time.monotonic()
    print("Polaczono z Blynkiem (urzadzenie powinno byc online)", file=sys.stderr)
    client.subscribe("downlink/#")


def on_disconnect(client, userdata, disconnect_flags, reason_code, properties):
    print(f"Rozlaczono z Blynkiem: {reason_code} (probuje polaczyc ponownie)", file=sys.stderr)
    print("ROZLACZONO", flush=True)


def on_message(client, userdata, msg):
    tekst = msg.payload.decode(errors="replace").strip()

    if msg.topic == "downlink/redirect":
        # Blynk wskazuje serwer regionalny; uzyj go w BLYNK_HOST
        print(f"Redirect na serwer: {tekst} (ustaw BLYNK_HOST)", file=sys.stderr)
        return

    if not msg.topic.startswith("downlink/ds/"):
        return

    nazwa = msg.topic.split("/")[-1]
    pin = PINY.get(nazwa.lower(), nazwa)
    if not pin.startswith("V"):
        print(f"Nieznany datastream '{nazwa}' - dopisz go do PINY", file=sys.stderr)
        return

    try:
        wartosc = float(tekst)
    except ValueError:
        print(f"Pomijam {pin}: wartosc '{tekst}' nie jest liczba", file=sys.stderr)
        return

    if time.monotonic() - polaczono_o < GRACE_S:
        return

    print(f"{pin} {wartosc:g}", flush=True)


def main():
    token = os.environ.get("BLYNK_TOKEN")
    if not token:
        print("Brak zmiennej srodowiskowej BLYNK_TOKEN", file=sys.stderr)
        return 1

    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    client.username_pw_set("device", token)
    client.tls_set()
    client.on_connect = on_connect
    client.on_disconnect = on_disconnect
    client.on_message = on_message

    client.connect_async(HOST, PORT, KEEPALIVE)  # bez internetu przy starcie nie konczy sie bledem, tylko probuje dalej
    try:
        client.loop_forever(retry_first_connection=True)
    except KeyboardInterrupt:
        pass
    finally:
        client.disconnect()
    return 0


if __name__ == "__main__":
    sys.exit(main())