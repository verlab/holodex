#!/usr/bin/env python3
"""Spin one motor at a time and note which wheel moved (robot lifted, wheels off the floor).

  python3 motor_check.py <esp ip>            # asks after each motor, then prints the wiring found
  python3 motor_check.py <esp ip> --auto     # just spins FL, FR, RR, RL in turn

Every motor is commanded in the sense that should roll its wheel FORWARD. Ctrl-C stops everything.
"""
import argparse
import os
import sys
import tempfile
import time

import client as fw

WHEELS = ("FL", "RL", "FR", "RR")                      # expected wheel of M0..M3
NAMES = dict(FL="frente esquerda", FR="frente direita", RL="tras esquerda", RR="tras direita")
PINS = ("STEP 19 DIR 18 ENA 17", "STEP 27 DIR 14 ENA 13", "STEP 23 DIR 22 ENA 32", "STEP 33 DIR 25 ENA 26")
ORDER = (0, 2, 3, 1)                                   # FL, FR, RR, RL: clockwise seen from above


def ask(question, options):
    while True:
        r = input(question).strip().lower()
        if r in options:
            return r
        print("   responda com: " + " / ".join(options))


def command(link, cmd):
    for _ in range(3):
        r = link.request(cmd)
        if r:
            return r[1]
    return ""


def spin(link, m, speed, seconds):
    w = [0.0] * 4
    w[m] = fw.FWD[m] * speed
    fw.profile_stream(link, w, seconds, 25.0)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("host")
    ap.add_argument("--speed", type=float, default=2.0, help="wheel speed [rad/s]")
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--auto", action="store_true", help="no questions")
    a = ap.parse_args()
    if not 0 < a.speed <= 4 or not 0 < a.seconds <= 10:
        ap.error("--speed up to 4 rad/s, --seconds up to 10")

    link = fw.Link(a.host, fw.DEFAULT_PORT, os.path.join(tempfile.gettempdir(), time.strftime("motor_check_%H%M%S.csv")))
    found, rc = {}, 1
    try:
        if not command(link, "STATUS"):
            print("a ESP32 nao respondeu: confira o IP e o Wi-Fi")
            return 1
        input("\nRobo SUSPENSO, rodas livres, mao perto da chave geral. Enter para comecar (Ctrl-C para tudo) ")
        if not command(link, "ENABLE").startswith("ACK"):
            print("ENABLE recusado")
            return 1
        for n, m in enumerate(ORDER, 1):
            while True:
                print(f"\n[{n}/4] M{m}: deve girar a {WHEELS[m]} ({NAMES[WHEELS[m]]}), para a FRENTE")
                time.sleep(1.0)
                spin(link, m, a.speed, a.seconds)
                if a.auto:
                    break
                r = ask("   qual girou? fl / fr / rl / rr / n (nenhuma) / r (repetir): ", ("fl", "fr", "rl", "rr", "n", "r"))
                if r == "r":
                    continue
                d = "-" if r == "n" else ask("   para onde? f (frente) / t (tras): ", ("f", "t"))
                found[m] = (r.upper(), d)
                break
        rc = 0
        if found:
            print("\n=== RESULTADO ===")
            for m in range(4):
                w, d = found[m]
                bad = []
                if w == "N":
                    bad.append("nao girou")
                else:
                    if w != WHEELS[m]:
                        bad.append(f"girou a {w}")
                    if d == "t":
                        bad.append("sentido invertido")
                print(f"M{m} ({PINS[m]}) esperado {WHEELS[m]}: " + (", ".join(bad) if bad else "OK"))
            ws = [w for w, _ in found.values() if w != "N"]
            if len(set(ws)) < len(ws):
                print("ATENCAO: a mesma roda foi anotada duas vezes; repita o teste")
    except (KeyboardInterrupt, EOFError):
        print("\ninterrompido")
    except RuntimeError as e:
        print(f"erro: {e}")
    finally:
        fw.emergency(link)
        print("motores desligados" if command(link, "DISABLE").startswith("ACK")
              else "SEM RESPOSTA ao DISABLE: desligue a alimentacao dos motores")
        link.close()
    return rc


if __name__ == "__main__":
    sys.exit(main())
