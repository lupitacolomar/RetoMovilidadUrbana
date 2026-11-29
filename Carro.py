"""Lógica multiagente de la ciudad (AgentPy).

Agentes:
    CarroAgente              basado en objetivos (híbrido): frena, planea giros, cambia de carril
    ControladorInterseccion  basado en modelo: semáforo con memoria y árbitro de paso
Comunicación:
    mensajes tipo FIPA-ACL (REQUEST, AGREE, REFUSE, INFORM) entre carro y controlador;
    entre carros solo hay percepción (distancia al de adelante).
Modelo:
    ModeloCiudad crea los agentes, avanza la simulación y mide el tráfico.
"""

import math
import random
from collections import deque

import agentpy as ap



# ===========================================================================
# MENSAJES
# ===========================================================================

def crear_mensaje(performative, sender, receiver, content):
    return {
        'performative': performative,
        'sender': sender,
        'receiver': receiver,
        'content': content,
    }


# ===========================================================================
# GEOMETRIA: TRAMOS Y CRUCES
# ===========================================================================

LARGO_CARRO = 4.4
D_LINEA = 10.0                       # línea de alto: distancia al centro de la intersección
D_ALTO = D_LINEA + LARGO_CARRO / 2   # distancia a la que se detiene el CENTRO del carro
RADIO_GIRO = 7.0
PASOS_CURVA = 20

PRIORIDAD_VIA = {"autopista": 3, "avenida": 2, "calle": 1}


def unitario(dx, dz):
    L = math.hypot(dx, dz) or 1.0
    return dx / L, dz / L


def dif_angulo(a, b):
    """Diferencia a -> b en radianes, dentro de (-pi, pi]."""
    d = (b - a) % (2 * math.pi)
    return d - 2 * math.pi if d > math.pi else d


class Tramo:
    def __init__(self, a, b, arista, adelante, eje, acceso):
        (ax, _, az), (bx, _, bz) = arista.ruta[0], arista.ruta[-1]
        ux, uz = unitario(bx - ax, bz - az)
        self.n = (-uz, ux)                        # normal del sentido a -> b de la arista
        if adelante:
            self.inicio, self.fin = (ax, az), (bx, bz)
            self.u = (ux, uz)
            self.offs = list(arista.carriles_ab)  # 0 = carril interior ... último = exterior
        else:
            self.inicio, self.fin = (bx, bz), (ax, az)
            self.u = (-ux, -uz)
            self.offs = list(arista.carriles_ba)
        self.a, self.b = a, b
        self.largo = math.dist(self.inicio, self.fin)
        self.rumbo = math.degrees(math.atan2(self.u[0], self.u[1]))
        self.tipo = arista.tipo
        self.prioridad = PRIORIDAD_VIA[arista.tipo]
        self.eje = eje          # "EW" o "NS"
        self.acceso = acceso    # lado de la intersección b por el que llega: norte, sur, este, oeste


def crear_tramos(ciudad):
    """Devuelve ({(a, b): Tramo} para los dos sentidos de cada calle, {nodo: [vecinos]})."""
    col_fila = {i: cf for cf, i in ciudad.idx.items()}
    tramos = {}
    vecinos = {i: [] for i in range(len(ciudad.nodos))}
    for ar in ciudad.aristas:
        for adelante in (True, False):
            a, b = (ar.a, ar.b) if adelante else (ar.b, ar.a)
            (ca, fa), (cb, fb) = col_fila[a], col_fila[b]
            if fa == fb:
                eje, acceso = "EW", ("oeste" if ca < cb else "este")
            else:
                eje, acceso = "NS", ("norte" if fa < fb else "sur")
            tramos[(a, b)] = Tramo(a, b, ar, adelante, eje, acceso)
            vecinos[a].append(b)
    return tramos, vecinos


def giro_entre(t1, t2):
    """'recto', 'izquierda' o 'derecha' al pasar del tramo t1 al t2."""
    cruz = t1.u[0] * t2.u[1] - t1.u[1] * t2.u[0]
    if abs(cruz) < 0.3:
        return "recto"
    return "izquierda" if cruz > 0 else "derecha"


class Cruce:
    """Trayectoria dentro de la intersección, desde la línea de alto hasta el
    inicio del tramo de salida (curva Bézier cuadrática en los giros)."""

    def __init__(self, p0, t1, k1, t2, k2):
        u1, u2 = t1.u, t2.u
        s1 = (t1.inicio[0] + t1.n[0] * t1.offs[k1], t1.inicio[1] + t1.n[1] * t1.offs[k1])
        s2 = (t2.inicio[0] + t2.n[0] * t2.offs[k2], t2.inicio[1] + t2.n[1] * t2.offs[k2])
        fin = (s2[0] + u2[0] * D_ALTO, s2[1] + u2[1] * D_ALTO)
        r1 = math.atan2(u1[0], u1[1])
        r2 = math.atan2(u2[0], u2[1])
        cruz = u1[0] * u2[1] - u1[1] * u2[0]

        self.puntos = [p0]
        self.rumbos = [r1]
        if abs(cruz) < 0.3:                                # derecho
            self.puntos.append(fin)
            self.rumbos.append(r2)
        else:                                              # giro
            wx, wz = s2[0] - s1[0], s2[1] - s1[1]
            t = (wx * u2[1] - wz * u2[0]) / cruz
            pc = (s1[0] + t * u1[0], s1[1] + t * u1[1])    # esquina entre los dos carriles
            r = min(RADIO_GIRO, 0.9 * math.dist(p0, pc), 0.9 * math.dist(pc, fin))
            pa = (pc[0] - u1[0] * r, pc[1] - u1[1] * r)
            pb = (pc[0] + u2[0] * r, pc[1] + u2[1] * r)
            self.puntos.append(pa)
            self.rumbos.append(r1)
            for k in range(1, PASOS_CURVA + 1):
                s = k / PASOS_CURVA
                x = (1 - s) ** 2 * pa[0] + 2 * (1 - s) * s * pc[0] + s ** 2 * pb[0]
                z = (1 - s) ** 2 * pa[1] + 2 * (1 - s) * s * pc[1] + s ** 2 * pb[1]
                tx = 2 * (1 - s) * (pc[0] - pa[0]) + 2 * s * (pb[0] - pc[0])
                tz = 2 * (1 - s) * (pc[1] - pa[1]) + 2 * s * (pb[1] - pc[1])
                self.puntos.append((x, z))
                self.rumbos.append(math.atan2(tx, tz))
            self.puntos.append(fin)
            self.rumbos.append(r2)

        self.acum = [0.0]
        for p, q in zip(self.puntos[:-1], self.puntos[1:]):
            self.acum.append(self.acum[-1] + math.dist(p, q))
        self.longitud = self.acum[-1]

    def punto_en(self, s):
        """Posición (x, z) y rumbo (grados) a la distancia s dentro del cruce."""
        s = max(0.0, min(s, self.longitud))
        j = 0
        while j < len(self.acum) - 2 and self.acum[j + 1] < s:
            j += 1
        largo = self.acum[j + 1] - self.acum[j]
        f = (s - self.acum[j]) / largo if largo > 0 else 0.0
        p, q = self.puntos[j], self.puntos[j + 1]
        r0, r1 = self.rumbos[j], self.rumbos[j + 1]
        rumbo = r0 + dif_angulo(r0, r1) * f
        return (p[0] + (q[0] - p[0]) * f, p[1] + (q[1] - p[1]) * f, math.degrees(rumbo))


# ===========================================================================
# AGENTE: CONTROLADOR DE INTERSECCION
# ===========================================================================

class ControladorInterseccion(ap.Agent):

    def setup(self):
        self.nodo = None
        self.semaforos = []
        self.fases = []             # (luz del eje EW, luz del eje NS, duración en s)
        self.fase = 0
        self.t_fase = 0.0
        self.autorizados = {}       # id del carro -> contenido de su solicitud
        self.buzon = []

    def configurar(self, nodo, semaforos, t_verde, t_amarillo, t_despeje, desfase):
        self.nodo = nodo
        self.semaforos = semaforos
        self.fases = [
            ("verde", "rojo", t_verde),
            ("amarillo", "rojo", t_amarillo),
            ("rojo", "rojo", t_despeje),
            ("rojo", "verde", t_verde),
            ("rojo", "amarillo", t_amarillo),
            ("rojo", "rojo", t_despeje),
        ]
        self.actualizar_fase(desfase)

    # fase del semáforo
    def luz(self, eje):
        return self.fases[self.fase][0 if eje == "EW" else 1]

    def actualizar_fase(self, dt):
        self.t_fase += dt
        while self.t_fase >= self.fases[self.fase][2]:
            self.t_fase -= self.fases[self.fase][2]
            self.fase = (self.fase + 1) % len(self.fases)
        for sem in self.semaforos:
            sem.estado = self.luz(sem.eje)

    # coordinación con los carros
    @staticmethod
    def hay_conflicto(a, b):
        if a['eje'] != b['eje']:
            return True
        if a['acceso'] == b['acceso']:
            # mismo acceso: solo hay conflicto si un giro cruza el carril del otro
            # (carril 0 = interior/izquierda, el último = exterior/derecha)
            for x, y in ((a, b), (b, a)):
                if x['giro'] == "izquierda" and x['carril'] > y['carril']:
                    return True
                if x['giro'] == "derecha" and x['carril'] < y['carril']:
                    return True
            return False
        return a['giro'] == "izquierda" or b['giro'] == "izquierda"

    def atender(self):
        solicitudes = []
        for msg in self.buzon:
            if msg['performative'] == "INFORM":
                self.autorizados.pop(msg['sender'], None)
            elif msg['performative'] == "REQUEST":
                solicitudes.append(msg)
        self.buzon = []

        solicitudes.sort(key=lambda m: (m['content']['desde'], -m['content']['prioridad']))
        for msg in solicitudes:
            self.responder(msg)

    def responder(self, msg):
        pedido = msg['content']
        emisor = msg['sender']
        luz = self.luz(pedido['eje'])

        motivo = None
        if luz == "rojo":
            motivo = "semaforo_rojo"
        elif luz == "amarillo" and pedido['puede_frenar']:
            motivo = "semaforo_amarillo"
        elif any(self.hay_conflicto(pedido, otro)
                 for id_otro, otro in self.autorizados.items() if id_otro != emisor):
            motivo = "interseccion_ocupada"
        elif not self.model.salida_libre(pedido['salida']):
            motivo = "salida_bloqueada"

        if motivo is None:
            self.autorizados[emisor] = pedido
            respuesta = crear_mensaje("AGREE", self.id, emisor, "paso_autorizado")
        else:
            respuesta = crear_mensaje("REFUSE", self.id, emisor, motivo)
        self.model.enviar(respuesta)


# ===========================================================================
# AGENTE: CARRO
# ===========================================================================

A_ACEL = 5.5          # aceleración (u/s^2)
B_CONF = 6.0          # frenado cómodo
B_MAX = 10.0          # frenado máximo
V_GIRO = 6.0          # velocidad al dar una vuelta
V_LAT = 3.0           # velocidad lateral en un cambio de carril
DIST_MIN = 1.5        # separación mínima con el carro de adelante
T_SEG = 1.0           # tiempo de separación (s)
ALCANCE = 18.0        # hasta dónde "ve" al carro de adelante
SONDAS = (2.5, 5.0, 7.5, 10.0, 12.5, 15.0, 18.0)   # puntos de su camino que revisa
RADIO_SONDA = 2.0
RADIO_SONDA_CRUCE = 2.4   # un poco más amplio dentro de la intersección (los carros van girando)
ANCHO_CONO = 1.9
D_MIN_CAMBIO = 14.0   # un carro solo se cambia de carril si ya avanzó esto en el tramo
D_FIN_CAMBIO = 4.0    # ...y si le falta al menos esto antes de la línea de alto
DIST_CAMBIO = 12.0    # espacio libre que necesita en el carril destino
T_REINTENTO = 0.3     # cada cuánto repite su solicitud si se la rechazan
T_ATORADO = 3.0       # si tiene permiso pero lleva este tiempo detenido lejos de la línea, lo devuelve


class CarroAgente(ap.Agent):

    def setup(self):
        self.tramo = None           # calle (y sentido) en la que va
        self.carril = 0
        self.carril_prev = 0        # carril del que viene mientras se cambia
        self.d = 0.0                # distancia recorrida en el tramo
        self.lat = 0.0              # desplazamiento lateral actual
        self.lat_obj = 0.0
        self.v_lat = 0.0
        self.cambiando = False

        self.velocidad = 0.0
        self.vel_crucero = 10.0
        self.vel_obj = 0.0
        self.estado = "RECTO"
        self.color = 0

        self.tramo_sig = None       # siguiente calle que va a tomar
        self.giro = "recto"
        self.k_obj = 0              # carril en el que debe llegar a la intersección
        self.k_sig = 0              # carril en el que sale de ella

        self.cruce = None           # trayectoria dentro de la intersección (si está en una)
        self.s_cruce = 0.0
        self.permiso = False
        self.espera_desde = None
        self.ultimo_request = -99.0
        self.t_atorado = 0.0
        self.buzon = []

        self.x = self.z = self.angulo = 0.0
        self.llanta_ang = 0.0
        self.volante_ang = 0.0

        self.cruces = 0
        self.tiempo_espera = 0.0

    # preparación
    def colocar(self, tramo, carril, d, velocidad):
        self.tramo = tramo
        self.carril = carril
        self.d = d
        self.lat = self.lat_obj = tramo.offs[carril]
        self.velocidad = velocidad
        self.vel_crucero = self.model.azar.uniform(15.0, 20.0)
        self.planear_siguiente()
        self.colocar_en_tramo()

    def planear_siguiente(self):
        modelo = self.model
        t1 = self.tramo
        opciones = [modelo.tramos[(t1.b, n)] for n in modelo.vecinos[t1.b] if n != t1.a]
        rectos = [t for t in opciones if giro_entre(t1, t) == "recto"]
        if rectos and modelo.azar.random() < 0.5:
            t2 = rectos[0]
        else:
            t2 = modelo.azar.choice(opciones)

        self.tramo_sig = t2
        self.giro = giro_entre(t1, t2)
        if self.giro == "izquierda":
            self.k_obj, self.k_sig = 0, 0
        elif self.giro == "derecha":
            self.k_obj, self.k_sig = len(t1.offs) - 1, len(t2.offs) - 1
        else:
            self.k_obj = self.carril
            self.k_sig = min(self.carril, len(t2.offs) - 1)

    # percepción
    def puntos_adelante(self):
        """Puntos sobre el camino que va a seguir (la curva si está en un cruce)."""
        puntos = []
        if self.cruce is not None:
            for dd in SONDAS:
                s = self.s_cruce + dd
                if s <= self.cruce.longitud:
                    x, z, _ = self.cruce.punto_en(s)
                else:
                    fin, u = self.cruce.puntos[-1], self.tramo_sig.u
                    x, z = fin[0] + u[0] * (s - self.cruce.longitud), fin[1] + u[1] * (s - self.cruce.longitud)
                puntos.append((dd, x, z))
        else:
            rad = math.radians(self.angulo)
            fx, fz = math.sin(rad), math.cos(rad)
            puntos = [(dd, self.x + fx * dd, self.z + fz * dd) for dd in SONDAS]
        return puntos

    def distancia_libre(self):
        """Espacio hasta el carro que va adelante (None si no hay ninguno cerca).

        Combina dos percepciones y se queda con la más cercana:
          - un cono recto hacia donde apunta el carro, y
          - sondas sobre el camino que va a seguir (sirven en las curvas)."""
        rad = math.radians(self.angulo)
        fx, fz = math.sin(rad), math.cos(rad)
        cercanos = []
        for otro in self.model.carros:
            if otro is self:
                continue
            if (otro.x - self.x) ** 2 + (otro.z - self.z) ** 2 > (ALCANCE + 3.0) ** 2:
                continue
            rad_o = math.radians(otro.angulo)
            if fx * math.sin(rad_o) + fz * math.cos(rad_o) < 0.2:
                continue
            cercanos.append(otro)
        if not cercanos:
            return None

        mejor = None
        for otro in cercanos:                       # cono recto
            rx, rz = otro.x - self.x, otro.z - self.z
            adelante = rx * fx + rz * fz
            if 0 < adelante <= ALCANCE and abs(rx * fz - rz * fx) <= ANCHO_CONO:
                hueco = adelante - LARGO_CARRO
                if mejor is None or hueco < mejor:
                    mejor = hueco
        radio = RADIO_SONDA_CRUCE if self.cruce is not None else RADIO_SONDA
        for dd, px, pz in self.puntos_adelante():   # sondas por la trayectoria
            for otro in cercanos:
                if (px - otro.x) ** 2 + (pz - otro.z) ** 2 < radio ** 2:
                    hueco = max(0.0, dd - LARGO_CARRO)
                    if mejor is None or hueco < mejor:
                        mejor = hueco
                    break
        return mejor

    def hay_carro_antes_de_la_linea(self):
        limite = self.tramo.largo - D_ALTO + 0.5
        for otro in self.model.carros:
            if (otro is not self and otro.cruce is None and otro.tramo is self.tramo
                    and otro.carril == self.carril and self.d < otro.d <= limite):
                return True
        return False

    # comunicación
    def pedir_paso(self):
        if self.cruce is not None or self.permiso:
            return
        modelo = self.model
        t = self.tramo
        dist = (t.largo - D_ALTO) - self.d
        frenado = self.velocidad ** 2 / (2 * B_CONF)
        if dist > frenado + 6.0 or self.hay_carro_antes_de_la_linea():
            return
        if self.espera_desde is None:
            self.espera_desde = modelo.tiempo
        if modelo.tiempo - self.ultimo_request < T_REINTENTO:
            return
        self.ultimo_request = modelo.tiempo

        pedido = {
            'accion': 'solicitar_paso',
            'acceso': t.acceso,
            'eje': t.eje,
            'giro': self.giro,
            'carril': self.carril,
            'puede_frenar': dist >= frenado - 0.5,
            'desde': self.espera_desde,
            'prioridad': t.prioridad,
            'salida': (self.tramo_sig.a, self.tramo_sig.b, self.k_sig),
        }
        controlador = modelo.ctrl_por_nodo[t.b]
        modelo.enviar(crear_mensaje("REQUEST", self.id, controlador.id, pedido))

    def leer_buzon(self):
        for msg in self.buzon:
            if msg['performative'] == "AGREE":
                self.permiso = True
            elif msg['performative'] == "REFUSE":
                self.permiso = False
        self.buzon = []

    # acción
    def actuar(self):
        dt = self.model.dt
        x0, z0, a0 = self.x, self.z, self.angulo
        self.leer_buzon()
        if self.cruce is not None:
            self.avanzar_en_cruce(dt)
        else:
            self.avanzar_en_tramo(dt)
        self.actualizar_estado()
        self.animar_llantas(dt, x0, z0, a0)
        if self.velocidad < 0.5:
            self.tiempo_espera += dt

    def acelerar(self, objetivo, dt):
        self.vel_obj = objetivo
        if objetivo > self.velocidad:
            self.velocidad = min(objetivo, self.velocidad + A_ACEL * dt)
        else:
            self.velocidad = max(objetivo, self.velocidad - B_MAX * dt)

    def avanzar_en_tramo(self, dt):
        t = self.tramo
        d_alto = t.largo - D_ALTO

        self.decidir_cambio_carril(d_alto)
        self.mover_lateral(dt)

        objetivo = self.vel_crucero
        hueco = self.distancia_libre()
        if hueco is not None:
            if hueco < 0.5:
                self.velocidad = 0.0
            objetivo = min(objetivo, max(0.0, hueco - DIST_MIN) / T_SEG)
        # perfil de frenado hacia la línea de alto
        if self.permiso:
            v_linea = V_GIRO if self.giro != "recto" else self.vel_crucero
        else:
            v_linea = 0.0
        objetivo = min(objetivo, math.sqrt(v_linea ** 2 + 2 * B_CONF * max(0.0, d_alto - self.d)))
        self.acelerar(objetivo, dt)

        self.d += self.velocidad * dt
        self.revisar_atorado(d_alto, dt)
        if not self.permiso:
            self.d = min(self.d, d_alto)
        if self.permiso and self.d >= d_alto:
            self.entrar_cruce(d_alto)
        else:
            self.colocar_en_tramo()

    def revisar_atorado(self, d_alto, dt):
        """Si tiene permiso pero no avanza (algo le estorba lejos de la línea), lo devuelve."""
        if self.permiso and self.velocidad < 0.3 and d_alto - self.d > 8.0:
            self.t_atorado += dt
            if self.t_atorado >= T_ATORADO:
                self.permiso = False
                self.t_atorado = 0.0
                controlador = self.model.ctrl_por_nodo[self.tramo.b]
                self.model.enviar(crear_mensaje("INFORM", self.id, controlador.id, "permiso_devuelto"))
        else:
            self.t_atorado = 0.0

    def decidir_cambio_carril(self, d_alto):
        if self.cambiando or self.carril == self.k_obj:
            return
        if not (D_MIN_CAMBIO <= self.d <= d_alto - D_FIN_CAMBIO):
            return
        nuevo = self.carril + (1 if self.k_obj > self.carril else -1)
        for otro in self.model.carros:
            if otro is self or otro.cruce is not None or otro.tramo is not self.tramo:
                continue
            cerca = abs(otro.d - self.d) < DIST_CAMBIO
            if otro.cambiando and cerca:
                return                      # alguien más se está cambiando aquí
            if otro.carril != nuevo and not (otro.cambiando and otro.carril_prev == nuevo):
                continue
            if otro.d >= self.d:
                if otro.d - self.d < DIST_CAMBIO:
                    return
            elif self.d - otro.d < DIST_CAMBIO + 1.5 * max(0.0, otro.velocidad - self.velocidad):
                return                      # viene alguien más rápido por atrás
        self.carril_prev = self.carril
        self.carril = nuevo
        self.lat_obj = self.tramo.offs[nuevo]
        self.cambiando = True

    def mover_lateral(self, dt):
        if not self.cambiando:
            self.v_lat = 0.0
            return
        rapidez = V_LAT * (0.3 + 0.7 * min(1.0, self.velocidad / 8.0))
        falta = self.lat_obj - self.lat
        if abs(falta) <= rapidez * dt:
            self.lat = self.lat_obj
            self.cambiando = False
            self.v_lat = 0.0
        else:
            signo = 1.0 if falta > 0 else -1.0
            self.lat += signo * rapidez * dt
            self.v_lat = signo * rapidez

    def colocar_en_tramo(self):
        t = self.tramo
        self.x = t.inicio[0] + t.u[0] * self.d + t.n[0] * self.lat
        self.z = t.inicio[1] + t.u[1] * self.d + t.n[1] * self.lat
        vx = t.u[0] * max(self.velocidad, 4.0) + t.n[0] * self.v_lat
        vz = t.u[1] * max(self.velocidad, 4.0) + t.n[1] * self.v_lat
        self.angulo = math.degrees(math.atan2(vx, vz))

    def entrar_cruce(self, d_alto):
        self.cruce = Cruce((self.x, self.z), self.tramo, self.carril, self.tramo_sig, self.k_sig)
        self.s_cruce = max(0.0, self.d - d_alto)
        self.cambiando = False
        self.v_lat = 0.0
        self.model.registrar_entrada(self)
        self.x, self.z, self.angulo = self.cruce.punto_en(self.s_cruce)

    def avanzar_en_cruce(self, dt):
        objetivo = self.vel_crucero
        if self.giro != "recto":
            objetivo = min(objetivo, V_GIRO)
        hueco = self.distancia_libre()
        if hueco is not None:
            if hueco < 0.5:
                self.velocidad = 0.0
            objetivo = min(objetivo, max(0.0, hueco - DIST_MIN) / T_SEG)
        self.acelerar(objetivo, dt)

        self.s_cruce += self.velocidad * dt
        if self.s_cruce >= self.cruce.longitud:
            self.salir_cruce(self.s_cruce - self.cruce.longitud)
        else:
            self.x, self.z, self.angulo = self.cruce.punto_en(self.s_cruce)

    def salir_cruce(self, sobrante):
        modelo = self.model
        nodo = self.tramo.b
        self.tramo = self.tramo_sig
        self.carril = self.k_sig
        self.d = D_ALTO + sobrante
        self.lat = self.lat_obj = self.tramo.offs[self.carril]
        self.cruce = None
        self.permiso = False
        self.espera_desde = None
        self.cruces += 1
        modelo.cruces += 1
        controlador = modelo.ctrl_por_nodo[nodo]
        modelo.enviar(crear_mensaje("INFORM", self.id, controlador.id, "interseccion_libre"))
        self.planear_siguiente()
        self.colocar_en_tramo()

    def actualizar_estado(self):
        if self.cruce is not None:
            self.estado = "GIRANDO" if self.giro != "recto" else "CRUZANDO"
        elif self.cambiando:
            self.estado = "CAMBIANDO_CARRIL"
        elif self.velocidad < 0.3 and self.vel_obj < 0.3:
            self.estado = "ESPERANDO"
        elif self.vel_obj < self.velocidad - 0.1:
            self.estado = "FRENANDO"
        else:
            self.estado = "RECTO"

    def animar_llantas(self, dt, x0, z0, a0):
        ds = math.hypot(self.x - x0, self.z - z0)
        radio_llanta = 0.707 * 0.45
        self.llanta_ang = (self.llanta_ang + math.degrees(ds / radio_llanta)) % 360.0

        objetivo = 0.0
        if ds > 1e-4:
            d_ang = dif_angulo(math.radians(a0), math.radians(self.angulo))
            objetivo = max(-35.0, min(35.0, math.degrees(math.atan(2.6 * d_ang / ds))))
        self.volante_ang += (objetivo - self.volante_ang) * min(1.0, dt * 10.0)


# ===========================================================================
# MODELO
# ===========================================================================

class ModeloCiudad(ap.Model):

    def setup(self):
        self.ciudad = self.p.ciudad
        self.azar = random.Random(self.p.get("semilla", 7))
        self.dt = self.p.get("dt", 1 / 60)
        self.tiempo = 0.0

        self.tramos, self.vecinos = crear_tramos(self.ciudad)

        # un controlador por intersección
        t_verde = self.p.get("t_verde", 8.0)
        t_amarillo = self.p.get("t_amarillo", 2.0)
        t_despeje = self.p.get("t_despeje", 1.5)
        ciclo = 2 * (t_verde + t_amarillo + t_despeje)
        self.controladores = ap.AgentList(self, len(self.ciudad.nodos), ControladorInterseccion)
        self.ctrl_por_nodo = {}
        for nodo, ctrl in enumerate(self.controladores):
            sems = [s for s in self.ciudad.semaforos if s.nodo == nodo]
            ctrl.configurar(nodo, sems, t_verde, t_amarillo, t_despeje,
                            self.azar.uniform(0.0, ciclo))
            self.ctrl_por_nodo[nodo] = ctrl

        # los carros
        self.carros = ap.AgentList(self, self.p.get("n_carros", 20), CarroAgente)
        self.colocar_carros()

        self.agente_por_id = {a.id: a for a in list(self.controladores) + list(self.carros)}

        # mensajes y métricas
        self.conteo_mensajes = {"REQUEST": 0, "AGREE": 0, "REFUSE": 0, "INFORM": 0}
        self.ultimos_mensajes = deque(maxlen=30)
        self.cruces = 0
        self.entradas = 0
        self.entradas_en_rojo = 0

    def colocar_carros(self):
        lista_tramos = list(self.tramos.values())
        puestos = []
        for i, carro in enumerate(self.carros):
            for _ in range(1000):
                tramo = self.azar.choice(lista_tramos)
                carril = self.azar.randrange(len(tramo.offs))
                d = self.azar.uniform(D_ALTO + 1.0, tramo.largo - D_ALTO - 6.0)
                if all(not (t is tramo and k == carril and abs(d - d2) < 12.0)
                       for t, k, d2 in puestos):
                    break
            else:
                raise ValueError("No hay espacio suficiente para tantos carros")
            puestos.append((tramo, carril, d))
            carro.color = i % 6
            carro.colocar(tramo, carril, d, 5.0)

    # comunicación
    def enviar(self, mensaje):
        self.conteo_mensajes[mensaje['performative']] += 1
        self.ultimos_mensajes.append(mensaje)
        self.agente_por_id[mensaje['receiver']].buzon.append(mensaje)

    def salida_libre(self, salida):
        """¿Hay espacio al inicio del tramo de salida para que quepa un carro más?"""
        a, b, carril = salida
        tramo = self.tramos[(a, b)]
        for c in self.carros:
            if (c.cruce is None and c.tramo is tramo and c.carril == carril
                    and c.d < D_ALTO + LARGO_CARRO + 3.0):
                return False
        return True

    def registrar_entrada(self, carro):
        self.entradas += 1
        if self.ctrl_por_nodo[carro.tramo.b].luz(carro.tramo.eje) == "rojo":
            self.entradas_en_rojo += 1

    # simulación
    def step(self):
        self.tiempo += self.dt
        for ctrl in self.controladores:
            ctrl.actualizar_fase(self.dt)
        for carro in self.carros:
            carro.pedir_paso()
        for ctrl in self.controladores:
            ctrl.atender()
        for carro in self.carros:
            carro.actuar()

    # métricas
    def velocidad_promedio(self):
        return sum(c.velocidad for c in self.carros) / len(self.carros)

    def carros_detenidos(self):
        return sum(1 for c in self.carros if c.velocidad < 0.5)

    def espera_promedio(self):
        return sum(c.tiempo_espera for c in self.carros) / len(self.carros)

    def cruces_por_minuto(self):
        return self.cruces * 60.0 / self.tiempo if self.tiempo > 0 else 0.0