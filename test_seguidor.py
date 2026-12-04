"""Pruebas rápidas de la lógica sin cámara ni Arduino:  python -m pytest test_seguidor.py"""
from seguidor import PERSONA, Eje, asigna_caras, zona_mira


def test_eje_solo_actua_al_salir_y_vuelve_al_centro():
    e = Eje(-90, 90, 60, signo=1)
    e.actualiza(0.3, False, 0, borde=0.55, vuelta=0.12)
    assert e.cmd == 0 and not e.activo                  # dentro de la zona: quieto
    e.actualiza(0.8, False, 0, borde=0.55, vuelta=0.12)
    assert e.activo and 0 < e.cmd < 30                  # a la derecha -> ángulo sube (signo +1)
    e.actualiza(0.3, False, 10, borde=0.55, vuelta=0.12)
    assert e.activo                                     # histéresis: sigue corrigiendo
    e.actualiza(0.05, False, 15, borde=0.55, vuelta=0.12)
    assert not e.activo
    e.actualiza(1.0, True, 85, borde=0.55, vuelta=0.12)
    assert e.cmd == 90 and e.en_limite()                # respeta el límite


def test_persona_apunta_a_su_cara_o_a_la_cabeza():
    p = dict(cls=PERSONA, box=(100, 100, 200, 400))
    asigna_caras([p], [(130, 110, 170, 150, 0.9), (130, 350, 170, 390, 0.95)])  # la 2ª está en las piernas
    assert zona_mira(p) == (130, 110, 170, 150)
    sin_cara = dict(cls=PERSONA, box=(100, 100, 200, 400))
    x1, y1, x2, y2 = zona_mira(sin_cara)
    assert y1 == 100 and y2 < 200 and x1 > 100 and x2 < 200


def test_una_cara_no_se_asigna_a_dos_personas_solapadas():
    personas = [
        dict(cls=PERSONA, box=(0, 0, 120, 240)),
        dict(cls=PERSONA, box=(40, 0, 160, 240)),
    ]
    asigna_caras(personas, [(70, 20, 90, 45, 0.95)])
    assert sum("cara" in p for p in personas) == 1


class CarasSinDeteccion:
    def detecta(self, frame, region=None):
        return []

    def huella(self, frame, fila):
        return None


def test_persona_sin_cara_conserva_seguimiento_del_cuerpo():
    from seguidor import Objetivo

    cuerpo = (100, 50, 200, 350)
    objetivo = Objetivo(
        None, CarasSinDeteccion(), None, None,
        dict(cls=PERSONA, id=7, box=cuerpo), 0.0,
    )
    mira, cuerpo_real = objetivo._persona(None, cuerpo, 640, 480, None, 0.1)
    assert cuerpo_real == cuerpo
    assert mira == zona_mira(dict(cls=PERSONA, box=cuerpo))
