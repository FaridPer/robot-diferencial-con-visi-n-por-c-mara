"""
Control autonomo del robot por vision con planificacion
- Planea 3 movimientos, los ejecuta, espera 5 segundos y corrige
- Detecta robot (verde) y meta (cuadrado negro)

Controles:
  A -> modo autonomo on/off
  S -> stop manual
  Q -> salir
"""

import cv2
import numpy as np
import requests
import time

# --- Configuracion ---
"""
Control autonomo del robot por vision con orientacion real
- Verde:    cuerpo del robot
- Amarillo: frente del robot
- Negro:    cuadrado meta

Ciclo: Observar -> Planear 3 pasos -> Ejecutar -> Esperar 5s -> Repetir

Controles:
  A -> autonomo on/off
  S -> stop manual
  Q -> salir
"""

import cv2
import numpy as np
import requests
import time

# --- Configuracion ---
FUENTE = 'http://0.0.0.0:4747/video'

robot_ip = input("IP del NodeMCU (Enter para usar 192.168.137.239): ").strip()
if not robot_ip:
    robot_ip = "192.xxx.xxx.xxx"
robot_ip = f"http://{robot_ip.replace('http://', '').replace('/', '')}"
print(f"Usando IP: {robot_ip}")

# --- Valores HSV calibrados ---

VERDE_MIN    = np.array([35, 50, 50])
VERDE_MAX    = np.array([85, 255, 255])
AMARILLO_MIN = np.array([23,  160, 108])
AMARILLO_MAX = np.array([29,  255, 255])
NEGRO_MIN    = np.array([0,   0,   0])
NEGRO_MAX    = np.array([180, 255, 94])
AREA_MIN_META  = 5578
AREA_MIN_ROBOT = 500

# --- Parametros ---
PASOS_POR_CICLO = 3
DURACION_PASO   = 0.6   # segundos por comando
ESPERA_REEVAL   = 5.0   # segundos antes de re-evaluar
TOL_DISTANCIA   = 40    # pixeles para considerar que llego
TOL_ANGULO      = 15    # grados de tolerancia de orientacion

# --- Estado ---
autonomo      = False
plan          = []
paso_actual   = 0
estado        = "observar"
tiempo_estado = 0

def es_cuadrado(contorno, tolerancia=0.3):
    peri  = cv2.arcLength(contorno, True)
    aprox = cv2.approxPolyDP(contorno, 0.04 * peri, True)
    if len(aprox) != 4:
        return False
    x, y, w, h = cv2.boundingRect(aprox)
    return (1 - tolerancia) < float(w) / h < (1 + tolerancia)

def enviar_comando(cmd):
    try:
        requests.get(f"{robot_ip}/cmd?v={cmd}", timeout=0.5)
        print(f"  -> {cmd}")
    except:
        print(f"  -> Error mandando {cmd}")

def normalizar_angulo(a):
    """Normaliza angulo entre -180 y 180"""
    while a >  180: a -= 360
    while a < -180: a += 360
    return a

def planear(robot_cx, robot_cy, frente_cx, frente_cy, meta_cx, meta_cy):
    """
    Genera comandos considerando la orientacion real del robot.
    - Calcula angulo actual del robot (cuerpo -> frente)
    - Calcula angulo hacia la meta (cuerpo -> meta)
    - La diferencia dice si girar izquierda o derecha
    """
    distancia = np.sqrt((meta_cx-robot_cx)**2 + (meta_cy-robot_cy)**2)

    if distancia < TOL_DISTANCIA:
        return ['S']

    # Angulo actual del robot
    angulo_robot = np.degrees(np.arctan2(
        frente_cy - robot_cy,
        frente_cx - robot_cx))

    # Angulo hacia la meta
    angulo_meta = np.degrees(np.arctan2(
        meta_cy - robot_cy,
        meta_cx - robot_cx))

    # Diferencia: positivo = meta a la derecha del robot, negativo = izquierda
    error = normalizar_angulo(angulo_meta - angulo_robot)

    pasos = []
    for _ in range(PASOS_POR_CICLO):
        if abs(error) > TOL_ANGULO:
            # Necesita girar — R gira a la derecha real, L a la izquierda real
            pasos.append('R' if error > 0 else 'L')
        else:
            pasos.append('F')

    print(f"Robot:{angulo_robot:.1f} Meta:{angulo_meta:.1f} Error:{error:.1f} Plan:{pasos}")
    return pasos

def detectar(frame):
    hsv    = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    kernel = np.ones((5, 5), np.uint8)

    m_verde    = cv2.morphologyEx(cv2.inRange(hsv, VERDE_MIN,    VERDE_MAX),    cv2.MORPH_OPEN, kernel)
    m_amarillo = cv2.morphologyEx(cv2.inRange(hsv, AMARILLO_MIN, AMARILLO_MAX), cv2.MORPH_OPEN, kernel)
    m_negro    = cv2.morphologyEx(cv2.inRange(hsv, NEGRO_MIN,    NEGRO_MAX),    cv2.MORPH_OPEN, kernel)

    robot_cx = robot_cy = frente_cx = frente_cy = meta_cx = meta_cy = None

    # Cuerpo (verde)
    cv, _ = cv2.findContours(m_verde, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if cv:
        mayor = max(cv, key=cv2.contourArea)
        if cv2.contourArea(mayor) > AREA_MIN_ROBOT:
            M = cv2.moments(mayor)
            if M["m00"] > 0:
                robot_cx = int(M["m10"] / M["m00"])
                robot_cy = int(M["m01"] / M["m00"])

    # Frente (amarillo)
    ca, _ = cv2.findContours(m_amarillo, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if ca:
        mayor = max(ca, key=cv2.contourArea)
        if cv2.contourArea(mayor) > 300:
            M = cv2.moments(mayor)
            if M["m00"] > 0:
                frente_cx = int(M["m10"] / M["m00"])
                frente_cy = int(M["m01"] / M["m00"])

    # Meta (negro cuadrado)
    cn, _ = cv2.findContours(m_negro, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in cn:
        if cv2.contourArea(c) > AREA_MIN_META and es_cuadrado(c):
            M = cv2.moments(c)
            if M["m00"] > 0:
                meta_cx = int(M["m10"] / M["m00"])
                meta_cy = int(M["m01"] / M["m00"])
                break

    return robot_cx, robot_cy, frente_cx, frente_cy, meta_cx, meta_cy

def dibujar(frame, robot_cx, robot_cy, frente_cx, frente_cy, meta_cx, meta_cy):
    if robot_cx:
        cv2.circle(frame, (robot_cx, robot_cy), 10, (0, 255, 0), -1)
        cv2.putText(frame, "ROBOT", (robot_cx+12, robot_cy),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
    if frente_cx:
        cv2.circle(frame, (frente_cx, frente_cy), 8, (0, 255, 255), -1)
    if robot_cx and frente_cx:
        cv2.arrowedLine(frame, (robot_cx, robot_cy), (frente_cx, frente_cy), (255,255,255), 2)
    if meta_cx:
        cv2.circle(frame, (meta_cx, meta_cy), 10, (0, 0, 255), -1)
        cv2.putText(frame, "META", (meta_cx+12, meta_cy),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
    if robot_cx and meta_cx:
        cv2.line(frame, (robot_cx, robot_cy), (meta_cx, meta_cy), (255,255,0), 1)
        dist = int(np.sqrt((meta_cx-robot_cx)**2 + (meta_cy-robot_cy)**2))
        cv2.putText(frame, f"Dist: {dist}px", (10, 90),
            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255,255,0), 2)

# --- Main ---
cap = cv2.VideoCapture(FUENTE)
if not cap.isOpened():
    print("Error abriendo camara.")
    exit()

print("\nListo. A = autonomo | S = stop | Q = salir\n")

while True:
    ret, frame = cap.read()
    if not ret:
        break

    frame = cv2.resize(frame, (640, 480))
    robot_cx, robot_cy, frente_cx, frente_cy, meta_cx, meta_cy = detectar(frame)
    dibujar(frame, robot_cx, robot_cy, frente_cx, frente_cy, meta_cx, meta_cy)

    ahora = time.time()

    if autonomo:
        if estado == "observar":
            cv2.putText(frame, "Observando...", (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0,255,255), 2)
            if robot_cx and frente_cx and meta_cx:
                plan        = planear(robot_cx, robot_cy, frente_cx, frente_cy, meta_cx, meta_cy)
                paso_actual = 0
                if plan == ['S']:
                    print("Meta alcanzada!")
                    enviar_comando('S')
                    autonomo = False
                else:
                    estado        = "ejecutar"
                    tiempo_estado = ahora
            else:
                cv2.putText(frame, "No veo todos los marcadores", (10, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0,0,255), 2)
                enviar_comando('S')

        elif estado == "ejecutar":
            if paso_actual < len(plan):
                cmd = plan[paso_actual]
                cv2.putText(frame, f"Ejecutando: {cmd} ({paso_actual+1}/{len(plan)})",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0,255,255), 2)
                plan_str = " -> ".join(plan)
                cv2.putText(frame, f"Plan: {plan_str}", (10, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200,200,0), 1)
                enviar_comando(cmd)
                time.sleep(DURACION_PASO)
                paso_actual += 1
            else:
                enviar_comando('S')
                estado        = "esperar"
                tiempo_estado = ahora
                print(f"Plan ejecutado. Esperando {ESPERA_REEVAL}s...")

        elif estado == "esperar":
            restante = ESPERA_REEVAL - (ahora - tiempo_estado)
            cv2.putText(frame, f"Esperando {restante:.1f}s...", (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0,200,255), 2)
            if ahora - tiempo_estado >= ESPERA_REEVAL:
                estado = "observar"
                print("Re-evaluando...")
    else:
        cv2.putText(frame, "MANUAL  (A = autonomo)", (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200,200,200), 2)

    cv2.imshow("Control Robot", frame)

    key = cv2.waitKey(1) & 0xFF
    if key == ord('q'):
        enviar_comando('S')
        break
    elif key == ord('a'):
        autonomo = not autonomo
        estado   = "observar"
        print(f"Autonomo: {'ON' if autonomo else 'OFF'}")
        if not autonomo:
            enviar_comando('S')
    elif key == ord('s'):
        enviar_comando('S')
        autonomo = False

cap.release()
cv2.destroyAllWindows()

# --- Valores HSV calibrados ---
VERDE_MIN = np.array([35,  50,  50])
VERDE_MAX = np.array([85,  255, 255])
NEGRO_MIN = np.array([0,   0,   0])
NEGRO_MAX = np.array([179, 236, 97])
AREA_MIN_META  = 952
AREA_MIN_ROBOT = 500

# --- Parametros de planificacion ---
PASOS_POR_CICLO   = 3      # cuantos comandos ejecuta antes de re-evaluar
DURACION_PASO     = 0.6    # segundos que dura cada comando
ESPERA_REEVAL     = 5.0    # segundos de espera antes de re-evaluar
TOL_CENTRO        = 40     # pixeles para considerar que llego
TOL_ANGULO        = 25     # pixeles de tolerancia lateral

# --- Estado ---
autonomo      = False
plan          = []          # lista de comandos a ejecutar
paso_actual   = 0
estado        = "observar"  # observar | ejecutar | esperar
tiempo_estado = 0

def es_cuadrado(contorno, tolerancia=0.3):
    peri  = cv2.arcLength(contorno, True)
    aprox = cv2.approxPolyDP(contorno, 0.04 * peri, True)
    if len(aprox) != 4:
        return False
    x, y, w, h = cv2.boundingRect(aprox)
    ratio = float(w) / h
    return (1 - tolerancia) < ratio < (1 + tolerancia)

def enviar_comando(cmd):
    try:
        requests.get(f"{robot_ip}/cmd?v={cmd}", timeout=0.5)
        print(f"  -> {cmd}")
    except:
        print(f"  -> Error mandando {cmd}")

def planear(robot_cx, robot_cy, meta_cx, meta_cy):
    """Genera una lista de PASOS_POR_CICLO comandos hacia la meta"""
    dx = meta_cx - robot_cx
    dy = meta_cy - robot_cy
    distancia = np.sqrt(dx**2 + dy**2)
    pasos = []

    if distancia < TOL_CENTRO:
        return ['S']  # Ya llegó

    for _ in range(PASOS_POR_CICLO):
        if abs(dx) > TOL_ANGULO:
            pasos.append('R' if dx > 0 else 'L')
        else:
            pasos.append('F')

    print(f"Plan generado: {pasos} | dx:{dx:.0f} dy:{dy:.0f} dist:{distancia:.0f}px")
    return pasos

def detectar(frame):
    """Detecta posicion del robot y la meta en el frame"""
    hsv    = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    kernel = np.ones((5, 5), np.uint8)

    m_verde = cv2.morphologyEx(
        cv2.inRange(hsv, VERDE_MIN, VERDE_MAX), cv2.MORPH_OPEN, kernel)
    m_negro = cv2.morphologyEx(
        cv2.inRange(hsv, NEGRO_MIN, NEGRO_MAX), cv2.MORPH_OPEN, kernel)

    robot_cx = robot_cy = meta_cx = meta_cy = None

    # Robot
    contornos_v, _ = cv2.findContours(m_verde, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if contornos_v:
        mayor = max(contornos_v, key=cv2.contourArea)
        if cv2.contourArea(mayor) > AREA_MIN_ROBOT:
            M = cv2.moments(mayor)
            if M["m00"] > 0:
                robot_cx = int(M["m10"] / M["m00"])
                robot_cy = int(M["m01"] / M["m00"])

    # Meta
    contornos_n, _ = cv2.findContours(m_negro, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in contornos_n:
        if cv2.contourArea(c) > AREA_MIN_META and es_cuadrado(c):
            M = cv2.moments(c)
            if M["m00"] > 0:
                meta_cx = int(M["m10"] / M["m00"])
                meta_cy = int(M["m01"] / M["m00"])
                break

    return robot_cx, robot_cy, meta_cx, meta_cy

def dibujar(frame, robot_cx, robot_cy, meta_cx, meta_cy):
    """Dibuja indicadores en el frame"""
    if robot_cx:
        cv2.circle(frame, (robot_cx, robot_cy), 10, (0, 255, 0), -1)
        cv2.putText(frame, "ROBOT", (robot_cx + 12, robot_cy),
            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    if meta_cx:
        cv2.circle(frame, (meta_cx, meta_cy), 10, (0, 0, 255), -1)
        cv2.putText(frame, "META", (meta_cx + 12, meta_cy),
            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
    if robot_cx and meta_cx:
        cv2.line(frame, (robot_cx, robot_cy), (meta_cx, meta_cy), (255, 255, 0), 2)
        dist = int(np.sqrt((meta_cx-robot_cx)**2 + (meta_cy-robot_cy)**2))
        cv2.putText(frame, f"Dist: {dist}px", (10, 60),
            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)

# --- Main ---
cap = cv2.VideoCapture(FUENTE)
if not cap.isOpened():
    print("Error abriendo camara.")
    exit()

print("\nListo. A = autonomo | S = stop | Q = salir\n")

while True:
    ret, frame = cap.read()
    if not ret:
        break

    frame = cv2.resize(frame, (640, 480))
    robot_cx, robot_cy, meta_cx, meta_cy = detectar(frame)
    dibujar(frame, robot_cx, robot_cy, meta_cx, meta_cy)

    ahora = time.time()

    if autonomo:
        # --- Maquina de estados ---

        if estado == "observar":
            # Toma una foto, genera el plan y arranca
            cv2.putText(frame, "Observando...", (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            if robot_cx and meta_cx:
                plan       = planear(robot_cx, robot_cy, meta_cx, meta_cy)
                paso_actual = 0
                if plan == ['S']:
                    print("Meta alcanzada!")
                    enviar_comando('S')
                    autonomo = False
                else:
                    estado       = "ejecutar"
                    tiempo_estado = ahora
            else:
                cv2.putText(frame, "No veo robot o meta", (10, 90),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
                enviar_comando('S')

        elif estado == "ejecutar":
            # Ejecuta el plan paso a paso
            if paso_actual < len(plan):
                cmd = plan[paso_actual]
                cv2.putText(frame, f"Ejecutando: {cmd} ({paso_actual+1}/{len(plan)})",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

                # Dibujar plan completo en pantalla
                plan_str = " -> ".join(plan)
                cv2.putText(frame, f"Plan: {plan_str}", (10, 90),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 0), 1)

                enviar_comando(cmd)
                time.sleep(DURACION_PASO)
                paso_actual += 1
            else:
                # Plan terminado, detener y esperar
                enviar_comando('S')
                estado        = "esperar"
                tiempo_estado = ahora
                print(f"Plan ejecutado. Esperando {ESPERA_REEVAL}s para re-evaluar...")

        elif estado == "esperar":
            tiempo_restante = ESPERA_REEVAL - (ahora - tiempo_estado)
            cv2.putText(frame, f"Esperando... {tiempo_restante:.1f}s", (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 200, 255), 2)
            if ahora - tiempo_estado >= ESPERA_REEVAL:
                estado = "observar"
                print("Re-evaluando posicion...")

    else:
        cv2.putText(frame, "MANUAL (A = autonomo)", (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 2)

    cv2.imshow("Control Robot", frame)

    key = cv2.waitKey(1) & 0xFF
    if key == ord('q'):
        enviar_comando('S')
        break
    elif key == ord('a'):
        autonomo = not autonomo
        estado   = "observar"
        print(f"Modo autonomo: {'ON' if autonomo else 'OFF'}")
        if not autonomo:
            enviar_comando('S')
    elif key == ord('s'):
        enviar_comando('S')
        autonomo = False

cap.release()
cv2.destroyAllWindows()
