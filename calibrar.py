#!/usr/bin/env python3
"""
Calibra el pan-tilt (no usa la cámara): eje X = paso a paso 28BYJ-48, eje Y = servo SG90.

1. Sentido: pulsa "d" -> la cámara debe girar a la DERECHA; "s" -> debe BAJAR.
   Si no, arranca seguidor.py con --inv-pan / --inv-tilt.
2. Centro del PAN: gira con a/d hasta que la cámara mire al frente y pulsa "z".
   (El paso a paso no sabe dónde está al encenderse: hay que repetirlo si se cortó la corriente
   con la cámara girada. Saliendo con "q" vuelve sola al centro y no hace falta.)
3. Centro del TILT: sube/baja con w/s hasta que la cámara quede horizontal y pulsa "t".
   Se guarda en el Arduino y no hay que repetirlo.
4. Límites: lleva cada eje hasta donde pueda llegar sin tensar cables ni chocar, y márcalo
   con 1/2 (pan) y 3/4 (tilt). "g" los guarda en el Arduino.

Teclas:
  a / d  -> pan  izquierda / derecha       w / s -> tilt arriba / abajo
  + / -  -> paso de 10° / 1°                c     -> ir al centro
  z      -> esta posición del PAN es el 0   t     -> esta posición del TILT es el centro
  1 / 2  -> marcar PAN mínimo / máximo      3 / 4 -> marcar TILT mínimo / máximo
  g      -> guardar límites                 q / ESC -> salir (vuelve al centro)
"""
import argparse
import time

import cv2
import numpy as np

from seguidor import Arduino, clamp, texto


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None, help="COM3 o /dev/ttyACM0 (por defecto: autodetecta)")
    args = ap.parse_args()

    ard = Arduino(args.port)
    if ard.ser is None:
        print("Hace falta el Arduino conectado con motores/motores.ino cargado.")
        return
    lim = list(ard.limites)
    pan = tilt = 0.0
    paso = 1
    msg, t_msg = "", 0.0
    cv2.namedWindow("Calibrar pan-tilt")

    def aviso(t):
        nonlocal msg, t_msg
        msg, t_msg = t, time.perf_counter()

    while True:
        ard.envia(f"R,{round(pan * 10)},{round(tilt * 10)}")  # también mantiene vivo el watchdog
        img = np.full((390, 680, 3), 30, np.uint8)
        real = ard.hist[-1][1:] if ard.hist else (pan, tilt)
        lineas = [
            (f"PAN  (paso a paso) {pan:+6.1f} deg (real {real[0]:+6.1f})   marcados: {lim[0]} .. {lim[1]}",
             (255, 255, 255)),
            (f"TILT (servo)       {tilt:+6.1f} deg (real {real[1]:+6.1f})   marcados: {lim[2]} .. {lim[3]}",
             (255, 255, 255)),
            (f"Guardados en el Arduino: pan {ard.limites[0]}..{ard.limites[1]}  "
             f"tilt {ard.limites[2]}..{ard.limites[3]}", (0, 200, 0)),
            (f"Paso: {paso} deg", (200, 200, 200)),
            ("a/d pan   w/s tilt   +/- paso   c ir al centro", (200, 200, 200)),
            ("z = centro del PAN aqui     t = centro del TILT aqui", (200, 200, 200)),
            ("1/2 marcar PAN min/max   3/4 marcar TILT min/max   g guardar   q salir", (200, 200, 200)),
            ("'d' debe girar a la DERECHA y 's' BAJAR; si no: --inv-pan / --inv-tilt.", (0, 200, 255)),
            ("Orden: z (camara al frente) -> t (camara horizontal) -> limites -> g", (0, 200, 255)),
        ]
        for i, (t, col) in enumerate(lineas):
            texto(img, t, (12, 30 + i * 36), col, 0.52)
        if time.perf_counter() - t_msg < 3:
            texto(img, msg, (12, 375), (0, 255, 255), 0.6, 2)
        cv2.imshow("Calibrar pan-tilt", img)

        k = cv2.waitKey(60) & 0xFF
        if k in (27, ord("q")) or cv2.getWindowProperty("Calibrar pan-tilt", cv2.WND_PROP_VISIBLE) < 1:
            break
        if k == ord("a"):
            pan -= paso
        elif k == ord("d"):
            pan += paso
        elif k == ord("w"):
            tilt -= paso
        elif k == ord("s"):
            tilt += paso
        elif k == ord("+"):
            paso = 10
        elif k == ord("-"):
            paso = 1
        elif k == ord("c"):
            pan = tilt = 0.0
        elif k == ord("z"):
            ard.envia("Z")
            pan = 0.0
            aviso("Esta posicion del PAN es ahora el 0")
        elif k == ord("t"):
            ard.error = None
            ard.listo.clear()
            ard.envia("T")
            if ard.listo.wait(1.5) and ard.error is None:
                tilt = 0.0
                lim[2:] = ard.limites[2:]
                aviso("Centro del TILT guardado (limites del tilt recortados si hacia falta)")
            else:
                aviso("Centro del TILT rechazado: demasiado cerca de 0 o 180 grados del servo")
        elif k in (ord("1"), ord("2")):
            lim[k - ord("1")] = round(pan)
        elif k in (ord("3"), ord("4")):
            lim[k - ord("1")] = round(tilt)
        elif k == ord("g"):
            if not (lim[0] <= 0 <= lim[1] and lim[2] <= 0 <= lim[3]):
                aviso("El centro (0) debe quedar entre el minimo y el maximo de cada eje")
            elif lim[1] - lim[0] < 10 or lim[3] - lim[2] < 10:
                aviso("Rango demasiado corto: al menos 10 grados por eje")
            else:
                ard.error = None
                ard.listo.clear()
                ard.envia("L,{},{},{},{}".format(*lim))
                ok = ard.listo.wait(1.5) and ard.error is None
                aviso("Limites guardados en el Arduino" if ok else
                      "Rechazados: el tilt no puede pasar de 0-180 grados fisicos del servo")
        pan, tilt = clamp(pan, -360, 360), clamp(tilt, -180, 180)

    cv2.destroyAllWindows()
    print("Volviendo al centro...")
    ard.al_centro()


if __name__ == "__main__":
    main()
