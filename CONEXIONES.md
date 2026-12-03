# Guía de montaje, conexiones y calibración
### Eje X (pan): motor paso a paso 28BYJ-48 + placa ULN2003 · Eje Y (tilt): servo SG90 de 180°

Orden recomendado: **1) conexiones en la mesa → 2) cargar el programa → 3) montaje mecánico → 4) calibración → 5) uso diario.** Así el servo ya está centrado cuando le pongas el brazo y nada queda torcido.

---

## Material

| Cant. | Componente | Notas |
|---|---|---|
| 1 | Arduino UNO (o Nano) + cable USB | |
| 1 | Motor paso a paso **28BYJ-48 (5 V)** + placa **ULN2003** | suelen venir juntos |
| 1 | Servo **SG90** (el normal de 180°, no el de 360°) | |
| — | Alimentación: el pin **5V del Arduino** (por USB) | **no uses las pilas de 9 V**: directas queman el servo y el motor, y no dan corriente suficiente |
| 2 | Condensador electrolítico de **100 µF** (≥ 6,3 V) | los que ya tienes |
| 1 | Protoboard + cables dupont | |
| 3 | LED (verde, rojo, amarillo) + 3 resistencias de 220 Ω | opcional: indican el modo |
| 1 | Sensor PIR HC-SR501 | opcional: solo para el filtro IR (tecla `i`) |
| — | Mecánica: base, plataforma giratoria, acoplador para eje de 5 mm con planos (el del 28BYJ-48), soporte en "L" para el servo, tornillos M3, bridas | ideal: un **rodamiento giratorio** ("lazy susan") bajo la plataforma |

Colores del SG90: **marrón = GND**, **rojo = +5 V**, **naranja = señal**.

---

## 1. Conexiones (sobre la mesa, sin montar todavía)

> ⚠️ Haz todas las conexiones con el **USB desconectado**.

Llamamos **raíl +** a la línea roja de la protoboard y **raíl −** a la azul. Si tu protoboard tiene los raíles cortados a la mitad, une las dos mitades con un cable.

### Alimentación
1. **5V del Arduino** → **raíl +**
2. **GND del Arduino** → **raíl −**
3. **Condensador 1 (100 µF):** pata larga → **raíl +**, pata de la franja → **raíl −**. Ponlo junto a donde irá el servo.
4. **Condensador 2 (100 µF):** igual, junto a donde llegan los cables de la ULN2003.
5. Comprueba con la vista que ningún cable une el **raíl +** con el **raíl −**.

> El USB da unos 500 mA: alcanza justo para los dos motores. Usa un puerto USB del propio PC (mejor USB 3, azul), sin hub. Si el Arduino se reinicia, el puerto COM se desconecta o el servo tiembla, falta corriente: la solución es una fuente de 5 V / 2 A.

### Motor paso a paso (eje X, pan)
6. Enchufa el **conector blanco del 28BYJ-48** en el conector blanco de la **ULN2003**. Solo entra en una posición.
7. ULN2003 **"+"** (junto al jumper, también marcado 5-12V) → **raíl +**
8. ULN2003 **"−"** → **raíl −**
9. Deja puesto el **jumper ON/OFF** de la ULN2003 (alimenta el motor).
10. ULN2003 **IN1** → **D8**
11. ULN2003 **IN2** → **D9**
12. ULN2003 **IN3** → **D10**
13. ULN2003 **IN4** → **D11**

### Servo (eje Y, tilt)
14. Cable **marrón** → **raíl −**
15. Cable **rojo** → **raíl +**
16. Cable **naranja** → **D5**

### LEDs de estado (opcional)
Pin → resistencia de 220 Ω → pata **larga** del LED; pata **corta** → **raíl −**.

17. **A1** → 220 Ω → LED **verde** (modo libre)
18. **A2** → 220 Ω → LED **rojo** (objetivo fijado)
19. **A3** → 220 Ω → LED **amarillo** (objetivo perdido, parpadea)

### Sensor PIR (opcional)
20. VCC → **raíl +**; GND → **raíl −**; OUT → **D2**

### Resumen de pines

| Arduino | Va a |
|---|---|
| D8 / D9 / D10 / D11 | ULN2003 IN1 / IN2 / IN3 / IN4 (paso a paso, pan) |
| D5 | Servo, cable naranja (tilt) |
| A1 / A2 / A3 | LED verde / rojo / amarillo (con 220 Ω) |
| D2 | OUT del PIR |
| 5V | raíl + |
| GND | raíl − |

```
 Arduino 5V  ──┬──────────── raíl + ── ULN2003 "+" ── servo rojo ── VCC PIR
         [C1 100µF] [C2 100µF]
 Arduino GND ──┴──────────── raíl − ── ULN2003 "−" ── servo marrón ── LEDs ── GND PIR
 Arduino D8 ── IN1   D9 ── IN2   D10 ── IN3   D11 ── IN4      (ULN2003 ── 28BYJ-48)
 Arduino D5 ── servo naranja
 Arduino A1/A2/A3 ── 220Ω ── LED verde/rojo/amarillo
 Arduino D2 ── OUT PIR
```

---

## 2. Cargar el programa

1. Conecta el **USB** del Arduino al PC. Si la subida falla, quita el cable raíl + → 5V, sube, desconecta el USB y vuelve a ponerlo.
2. Abre **`motores/motores.ino`** en el Arduino IDE → Placa **Arduino UNO** → Puerto **COMx** → **Subir**.
3. Cierra el Monitor Serie si lo abriste: si está abierto, Python no puede usar el puerto.
4. Al arrancar, el servo se coloca en su centro (90° la primera vez). El paso a paso no se mueve.
5. Los LEDs A–D de la ULN2003 se encienden solo mientras el motor gira. Parado más de 1 s, se apagan para que el motor no se caliente.

---

## 3. Montaje mecánico

1. **Base y motor de pan:** atornilla el 28BYJ-48 a la base con el **eje hacia arriba**. Tiene dos orejas con agujeros para M3, a 35 mm entre centros.
2. **Plataforma giratoria:** une la plataforma al eje con un **acoplador de 5 mm con planos**, o con una pieza con agujero en "D" que encaje sin holgura. Si puedes, apoya la plataforma en un **rodamiento giratorio**: así el peso no carga el eje del motor y gira más suave.
3. **Servo sobre la plataforma:** atornilla el SG90 de lado, con su eje **horizontal**, lo más centrado posible sobre el eje del pan.
4. **Centra el servo ANTES de ponerle el brazo:** con el Arduino encendido y el programa cargado, el servo ya está en su centro. Coloca el brazo de forma que el soporte de la cámara quede **horizontal**, y atorníllalo. Si no queda exacto por un diente del engranaje, no pasa nada: se corrige con la tecla `t` al calibrar.
5. **Cámara:** sujétala al brazo del servo con un soporte en "L", con el eje del servo **lo más cerca posible del centro de gravedad de la cámara**. Equilibrada, el servo no se esfuerza ni tiembla.
6. **Cables:** pasa el cable USB de la cámara y los del servo **por el centro del eje de giro**. Deja un lazo con holgura para todo el recorrido del pan y sujétalo con una brida al soporte fijo. No deben tirar ni enrollarse.
7. **No gires el paso a paso con la mano con fuerza:** su reductora 1:64 es frágil. Para moverlo usa `calibrar.py`.

---

## 4. Calibración (una sola vez)

```powershell
python calibrar.py
```

Haz los pasos **en este orden**:

1. **Sentido de giro.** Pulsa **`d`** varias veces: la cámara debe girar a la **derecha**. Pulsa **`s`**: la cámara debe **bajar**. Si alguno va al revés, anota que hay que arrancar `seguidor.py` con `--inv-pan` o `--inv-tilt`.
2. **Centro del pan.** Con `a` y `d` (pulsa `+` para pasos de 10° y `-` para volver a 1°), gira hasta que la cámara mire **justo al frente**. Pulsa **`z`**: esa posición pasa a ser el 0 del pan.
3. **Centro del tilt.** Con `w` y `s`, deja la cámara **horizontal**. Pulsa **`t`**: el centro del servo se guarda en el Arduino y no se pierde al apagarlo.
4. **Límites del pan.** Gira con `a` hasta el punto más a la izquierda que admitas: el cable con holgura y el soporte sin chocar. Pulsa **`1`**. Luego gira con `d` hasta el máximo a la derecha y pulsa **`2`**.
5. **Límites del tilt.** Sube con `w` hasta el máximo sin chocar y pulsa **`3`**. Baja con `s` hasta el mínimo y pulsa **`4`**. Si el servo **zumba** en un extremo, es que está forzando: retrocede 3–5° antes de marcarlo.
6. Pulsa **`g`**: los límites se guardan en el Arduino.
7. Pulsa **`c`**: la cámara vuelve al centro. Comprueba que mira al frente y horizontal.
8. Sal con **`q`**: la cámara vuelve al centro antes de cerrar.

---

## 5. Uso diario (para no dejarlo mal posicionado)

```powershell
python seguidor.py
```

Añade `--inv-pan` / `--inv-tilt` si los necesitaste en la calibración.

- **El paso a paso no sabe dónde está al encenderse.** Su 0 es la posición en que está al conectar el programa, porque el Arduino se reinicia al abrir el puerto. Por eso:
  - **Sal siempre con `q` o `ESC`**: la cámara vuelve al centro antes de cerrar, y la próxima vez arrancará bien.
  - Si se cortó la corriente o cerraste la consola de golpe con la cámara girada, abre `calibrar.py`, llévala al frente con `a`/`d` y pulsa **`z`**. Ya está.
- **El servo no necesita nada:** su centro está guardado en el Arduino.
- **Volver al centro en cualquier momento:** tecla `c` en el seguidor.
- **Si sale "LIMITE PAN" o "LIMITE TILT"** en pantalla, el objetivo está fuera del rango que marcaste. El motor no se fuerza: se queda en el límite.
- **Si el pan se queda corto o se pasa al corregir:** ajusta `--hfov` al campo de visión de tu cámara (60–78° es lo típico en webcams).
- **Si el paso a paso hace ruido pero no gira** (pierde pasos): la plataforma pesa o roza demasiado. Equilíbrala, añade el rodamiento o baja `PAN_VEL` en `motores/motores.ino`.
