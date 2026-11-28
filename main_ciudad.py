"""Simulación de tránsito en Gotham con agentes (AgentPy) y visor OpenGL.

Controles
    Arrastrar con el mouse (botón izquierdo) ... rotar / inclinar la cámara
    W / S ..................................... acercar / alejar
"""

import pygame
from pygame.locals import DOUBLEBUF, OPENGL
from OpenGL import GL as gl
from OpenGL import GLU as glu

from Ciudad import Ciudad
from Carro import ModeloCiudad
from VistaCarro import VistaCarros

ANCHO, ALTO = 1280, 800
FONDO = (38 / 255, 44 / 255, 62 / 255)

YAW0, PITCH0, DIST0 = 0.0, 40.0, 250.0
FOV = 48.0            # grados (campo de visión vertical)

# Parámetros de la simulación (las variables del análisis)
N_CARROS = 20         # cantidad de carros
T_VERDE = 8.0         # segundos de verde de cada semáforo


def configurar_gl():
    gl.glClearColor(*FONDO, 1.0)
    gl.glEnable(gl.GL_DEPTH_TEST)
    gl.glDepthFunc(gl.GL_LEQUAL)
    gl.glEnable(gl.GL_BLEND)
    gl.glBlendFunc(gl.GL_SRC_ALPHA, gl.GL_ONE_MINUS_SRC_ALPHA)
    gl.glEnable(gl.GL_LINE_SMOOTH)
    gl.glHint(gl.GL_LINE_SMOOTH_HINT, gl.GL_NICEST)
    gl.glLineWidth(1.0)

    gl.glViewport(0, 0, ANCHO, ALTO)
    gl.glMatrixMode(gl.GL_PROJECTION)
    gl.glLoadIdentity()
    glu.gluPerspective(FOV, ANCHO / ALTO, 1.0, 4000.0)
    gl.glMatrixMode(gl.GL_MODELVIEW)
    
    gl.glEnable(gl.GL_FOG)
    gl.glFogfv(gl.GL_FOG_COLOR, (*FONDO, 1.0))
    gl.glFogi(gl.GL_FOG_MODE, gl.GL_EXP2)
    gl.glFogf(gl.GL_FOG_DENSITY, 0.0018)
    gl.glHint(gl.GL_FOG_HINT, gl.GL_NICEST)


def colocar_camara(yaw, pitch, dist):
    """Cámara orbital alrededor del centro de la ciudad (el origen)."""
    gl.glLoadIdentity()
    gl.glTranslatef(0.0, 0.0, -dist)
    gl.glRotatef(pitch, 1.0, 0.0, 0.0)      # 90 = vista cenital
    gl.glRotatef(yaw, 0.0, 1.0, 0.0)
    gl.glScalef(1.0, 1.0, -1.0)             # el norte (z grande) queda al fondo


def main():
    pygame.init()
    pygame.display.set_mode((ANCHO, ALTO), DOUBLEBUF | OPENGL)
    titulo = "Gotham City - simulación de tránsito"
    pygame.display.set_caption(titulo)
    reloj = pygame.time.Clock()

    configurar_gl()
    ciudad = Ciudad()
    ciudad.auto_reloj = False               # el color de los semáforos lo manda el controlador
    vista_carros = VistaCarros()

    modelo = ModeloCiudad({"ciudad": ciudad, "n_carros": N_CARROS, "t_verde": T_VERDE})
    if hasattr(modelo, "sim_setup"):
        modelo.sim_setup()
    else:
        modelo.setup()

    yaw, pitch, dist = YAW0, PITCH0, DIST0
    arrastrando = False
    dt = 0.0
    t_titulo = 0.0

    corriendo = True
    while corriendo:
        for evento in pygame.event.get():
            if evento.type == pygame.QUIT:
                corriendo = False
            elif evento.type == pygame.MOUSEBUTTONDOWN and evento.button == 1:
                arrastrando = True
            elif evento.type == pygame.MOUSEBUTTONUP and evento.button == 1:
                arrastrando = False
            elif evento.type == pygame.MOUSEMOTION and arrastrando:
                yaw += evento.rel[0] * 0.4
                pitch += evento.rel[1] * 0.4

        teclas = pygame.key.get_pressed()
        if teclas[pygame.K_w]:
            dist *= 0.98
        if teclas[pygame.K_s]:
            dist *= 1.02

        pitch = max(5.0, min(90.0, pitch))
        dist = max(30.0, min(1500.0, dist))

        # Un paso de la simulación por cuadro; la vista solo lee el resultado
        modelo.dt = dt
        modelo.step()

        # Métricas en el título de la ventana (dos veces por segundo)
        if modelo.tiempo - t_titulo >= 0.5:
            t_titulo = modelo.tiempo
            pygame.display.set_caption(
                f"{titulo} | carros: {N_CARROS} | vel. prom: {modelo.velocidad_promedio():.1f} "
                f"| detenidos: {modelo.carros_detenidos()} | cruces/min: {modelo.cruces_por_minuto():.0f}")

        gl.glClear(gl.GL_COLOR_BUFFER_BIT | gl.GL_DEPTH_BUFFER_BIT)
        colocar_camara(yaw, pitch, dist)
        ciudad.dibujar()
        vista_carros.dibujar(modelo.carros)
        pygame.display.flip()

        dt = min(reloj.tick(60) / 1000.0, 0.05)

    pygame.quit()


if __name__ == "__main__":
    main()