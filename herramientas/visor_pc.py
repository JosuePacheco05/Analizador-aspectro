"""
VISOR EN TIEMPO REAL DEL ANALIZADOR DE ESPECTRO (ESP32 -> PC)
==============================================================
Muestra en vivo lo que calcula la ESP32:
  1. La señal del micrófono en el tiempo (un bloque de 256 muestras).
  2. Su espectro (FFT) con las 8 bandas marcadas.
  3. La respuesta en frecuencia de los 8 filtros, calculada con los
     coeficientes que manda la propia ESP32, y la frecuencia del tono.
  4. El nivel de cada banda: LEDs encendidos (igual que la matriz) y dB.

Instalar una vez:   pip install pyserial numpy matplotlib
Uso:                python visor_pc.py          (busca el puerto solo)
                    python visor_pc.py COM5     (puerto específico)

IMPORTANTE: cierra el monitor serial de PlatformIO antes de abrir el visor
(solo un programa puede usar el puerto a la vez).
"""
import sys
import time
import numpy as np
import serial
import serial.tools.list_ports
import matplotlib

# ---- Elegir un "backend" que SÍ abra ventanas (en Windows a veces cae en uno que no)
BACKEND = None
for _b in ("TkAgg", "QtAgg", "Qt5Agg"):
    try:
        matplotlib.use(_b, force=True)
        import matplotlib.pyplot as plt
        plt.switch_backend(_b)
        BACKEND = _b
        break
    except Exception:
        continue
if BACKEND is None:
    sys.exit("ERROR: matplotlib no puede abrir ventanas en esta PC.\n"
             "Solución: ejecuta   pip install PyQt5   y vuelve a correr el visor.")
plt.ioff()
from matplotlib.animation import FuncAnimation
print(f"Ventanas con: {BACKEND}")

BAUDIOS = 921600
N = 256
NOMBRE_TIPO = {0: "PB", 1: "PBd", 2: "PA"}
COLORES = plt.cm.viridis(np.linspace(0.05, 0.9, 8))


# ------------------------------------------------------------------ puerto
def buscar_puerto():
    for p in serial.tools.list_ports.comports():
        d = f"{p.description} {p.hwid}".upper()
        if any(k in d for k in ("CP210", "CH340", "CH910", "USB", "UART")):
            return p.device
    lista = [p.device for p in serial.tools.list_ports.comports()]
    return lista[0] if lista else None


puerto = sys.argv[1] if len(sys.argv) > 1 else buscar_puerto()
if not puerto:
    sys.exit("No encontré la ESP32. Conéctala o indica el puerto: python visor_pc.py COM5")
# Se configuran DTR y RTS ANTES de abrir el puerto para NO reiniciar la ESP32
ser = serial.Serial()
ser.port, ser.baudrate, ser.timeout = puerto, BAUDIOS, 0
ser.dtr = False
ser.rts = False
try:
    ser.open()
except serial.SerialException as e:
    sys.exit(f"No pude abrir {puerto}: {e}\n¿Está abierto el monitor serial de PlatformIO? Ciérralo.")
print(f"Conectado a {puerto}. Esperando datos...")
time.sleep(0.5)
ser.reset_input_buffer()
ser.write(b"i")                 # Pide los coeficientes de los filtros

# ------------------------------------------------------------------ estado
coef = {}                       # (banda, etapa) -> (tipo, f0, Q, b, a)
fs = 8000.0                     # Se reemplaza por la fs que manda la ESP32
fs_real, tono, piso = 0.0, 0.0, 0.0
db = np.zeros(8)
alturas = np.zeros(8)
senal = np.zeros(N)
buffer_txt = ""
coef_dibujados = False
cuenta = {"L": 0, "S": 0, "B": 0, "otras": 0}
t_aviso = time.time()


def leer_serial():
    """Lee todo lo disponible y procesa las líneas completas."""
    global buffer_txt, fs, fs_real, tono, piso, db, alturas, senal
    datos = ser.read(ser.in_waiting or 1)
    if not datos:
        return
    buffer_txt += datos.decode("ascii", errors="ignore")
    *lineas, buffer_txt = buffer_txt.split("\n")
    for ln in lineas:
        p = ln.strip().split(",")
        cuenta[p[0] if p[0] in ("L", "S", "B") else "otras"] += 1
        try:
            if p[0] == "L" and len(p) == 20:
                fs_real, tono, piso = float(p[1]), float(p[2]), float(p[3])
                db = np.array(p[4:12], dtype=float)
                alturas = np.array(p[12:20], dtype=float)
            elif p[0] == "S" and len(p) == N + 1:
                senal = np.array(p[1:], dtype=float)
            elif p[0] == "B" and len(p) == 12:
                fs = float(p[1])
                banda, etapa, tipo = int(p[2]), int(p[3]), int(p[4])
                f0, Q = float(p[5]), float(p[6])
                b = np.array(p[7:10], dtype=float)
                a = np.array([1.0, float(p[10]), float(p[11])])
                coef[(banda, etapa)] = (tipo, f0, Q, b, a)
        except ValueError:
            pass                # Línea cortada o mensaje de texto: se ignora


def respuesta(b, a, f):
    """H(e^jw) de un biquad evaluada en las frecuencias f."""
    z1 = np.exp(-2j * np.pi * f / fs)
    return (b[0] + b[1] * z1 + b[2] * z1**2) / (a[0] + a[1] * z1 + a[2] * z1**2)


def etiquetas_bandas():
    if len(coef) < 16:
        return [f"B{k+1}" for k in range(8)]
    et = []
    for k in range(8):
        tipo, f0 = coef[(k, 0)][0], coef[(k, 0)][1]
        txt = f"<{f0:.0f}" if tipo == 0 else (f">{f0:.0f}" if tipo == 2 else f"{f0:.0f}")
        et.append(f"B{k+1}\n{txt} Hz")
    return et


def bordes_bandas():
    """Límites aproximados de cada banda (media geométrica entre centrales)."""
    f0s = [coef[(k, 0)][1] for k in range(8)]
    bordes = [20.0]
    for k in range(7):
        bordes.append(np.sqrt(f0s[k] * f0s[k + 1]))
    bordes.append(fs / 2)
    return bordes


# ------------------------------------------------------------------ figura
plt.rcParams.update({"font.size": 9})
fig, ((ax_t, ax_f), (ax_h, ax_b)) = plt.subplots(2, 2, figsize=(13, 8))
fig.canvas.manager.set_window_title("Analizador de espectro - visor en tiempo real")
titulo = fig.suptitle("Esperando datos de la ESP32...", fontsize=12, fontweight="bold")

# 1) Señal en el tiempo
t_ms = np.arange(N) / fs * 1000
lin_t, = ax_t.plot(t_ms, senal, lw=1)
ax_t.set_title("1) Señal del micrófono en el tiempo  x[n]")
ax_t.set_xlabel("Tiempo [ms]"); ax_t.set_ylabel("Amplitud [cuentas del ADC]")
ax_t.set_xlim(0, t_ms[-1]); ax_t.set_ylim(-600, 600); ax_t.grid(alpha=0.3)

# 2) Espectro FFT
ventana = np.hanning(N)
NFFT = 1024                      # Relleno de ceros: curva más suave
f_fft = np.fft.rfftfreq(NFFT, 1 / fs)
lin_f, = ax_f.semilogx(f_fft[1:], np.full(len(f_fft) - 1, -20.0), lw=1.2, color="C3")
ax_f.set_title("2) Espectro de la señal (FFT) y las 8 bandas")
ax_f.set_xlabel("Frecuencia [Hz]"); ax_f.set_ylabel("Magnitud [dB, cuentas]")
ax_f.set_xlim(50, fs / 2); ax_f.set_ylim(-10, 70); ax_f.grid(which="both", alpha=0.3)

# 3) Respuesta de los filtros
f_resp = np.logspace(np.log10(30), np.log10(fs / 2 * 0.999), 800)
lin_h = [ax_h.semilogx(f_resp, np.full_like(f_resp, -60), lw=1.5, color=COLORES[k])[0] for k in range(8)]
lin_tono = ax_h.axvline(1, color="red", lw=2, ls="--", visible=False)
txt_tono = ax_h.text(0.02, 0.05, "", transform=ax_h.transAxes, color="red", fontweight="bold")
ax_h.set_title("3) Respuesta en frecuencia de los 8 filtros IIR (4.º orden)")
ax_h.set_xlabel("Frecuencia [Hz]"); ax_h.set_ylabel("|H(f)| [dB]")
ax_h.set_xlim(30, fs / 2); ax_h.set_ylim(-40, 3); ax_h.axhline(-3, color="k", lw=0.6, ls=":")
ax_h.grid(which="both", alpha=0.3)

# 4) Barras
x = np.arange(8)
barras = ax_b.bar(x, np.zeros(8), color=COLORES, edgecolor="k")
txt_db = [ax_b.text(k, 0.2, "", ha="center", fontsize=8) for k in range(8)]
ax_b.set_title("4) Nivel de cada banda (lo que muestra la matriz)")
ax_b.set_ylabel("LEDs encendidos (0 a 8)"); ax_b.set_ylim(0, 9.5)
ax_b.set_xticks(x); ax_b.set_xticklabels(etiquetas_bandas())
ax_b.axhline(8, color="gray", lw=0.6, ls=":"); ax_b.grid(axis="y", alpha=0.3)
fig.tight_layout(rect=(0, 0, 1, 0.95))

sombras = []
textos_bandas = []


def dibujar_filtros():
    """Se ejecuta una vez, cuando llegan los coeficientes de la ESP32."""
    global coef_dibujados, t_ms, f_fft, f_resp
    # Ejes con la fs real del diseño (la manda la ESP32)
    t_ms = np.arange(N) / fs * 1000
    lin_t.set_xdata(t_ms); ax_t.set_xlim(0, t_ms[-1])
    f_fft = np.fft.rfftfreq(NFFT, 1 / fs)
    lin_f.set_xdata(f_fft[1:]); ax_f.set_xlim(50, fs / 2)
    f_resp = np.logspace(np.log10(30), np.log10(fs / 2 * 0.999), 800)
    for ln in lin_h:
        ln.set_xdata(f_resp)
    ax_h.set_xlim(30, fs / 2)
    for k in range(8):
        H = respuesta(coef[(k, 0)][3], coef[(k, 0)][4], f_resp) * \
            respuesta(coef[(k, 1)][3], coef[(k, 1)][4], f_resp)
        lin_h[k].set_ydata(20 * np.log10(np.abs(H) + 1e-12))
        tipo, f0 = coef[(k, 0)][0], coef[(k, 0)][1]
        lin_h[k].set_label(f"B{k+1} {NOMBRE_TIPO[tipo]} {f0:.0f} Hz")
    ax_h.legend(ncol=2, fontsize=7, loc="lower right")
    bordes = bordes_bandas()
    for k in range(8):
        sombras.append(ax_f.axvspan(bordes[k], bordes[k + 1], color=COLORES[k], alpha=0.12))
        textos_bandas.append(ax_f.text(np.sqrt(bordes[k] * bordes[k + 1]), ax_f.get_ylim()[1] - 5,
                                       f"B{k+1}", ha="center", fontsize=8))
    ax_b.set_xticklabels(etiquetas_bandas())
    coef_dibujados = True


def actualizar(_):
    global t_aviso
    leer_serial()
    if time.time() - t_aviso > 3:                   # Diagnóstico en la terminal cada 3 s
        t_aviso = time.time()
        print(f"Recibido -> niveles: {cuenta['L']}  señal: {cuenta['S']}  "
              f"coeficientes: {cuenta['B']}/16  otras líneas: {cuenta['otras']}")
        if cuenta["L"] == 0:
            print("   (No llegan datos: presiona el botón EN/RST de la ESP32 o revisa el puerto)")
            ser.write(b"i")
    if not coef_dibujados and len(coef) == 16:
        dibujar_filtros()

    # 1) Señal (con escala que se adapta)
    lin_t.set_ydata(senal)
    pico = max(100, np.max(np.abs(senal)) * 1.2)
    lim = ax_t.get_ylim()[1]
    if pico > lim or pico < lim * 0.4:
        ax_t.set_ylim(-pico, pico)

    # 2) FFT con ventana de Hann
    X = np.abs(np.fft.rfft(senal * ventana, NFFT)) / (N / 4)   # Amplitud en cuentas
    XdB = 20 * np.log10(X[1:] + 1e-3)
    lin_f.set_ydata(XdB)
    tope = max(50, np.max(XdB) + 10)
    if abs(tope - ax_f.get_ylim()[1]) > 8:
        ax_f.set_ylim(-10, tope)
        for t in textos_bandas: t.set_y(tope - 5)

    # 3) Tono del potenciómetro
    if tono > 0:
        lin_tono.set_xdata([tono, tono]); lin_tono.set_visible(True)
        txt_tono.set_text(f"Tono de la bocina: {tono:.0f} Hz")
    else:
        lin_tono.set_visible(False); txt_tono.set_text("Bocina apagada")

    # 4) Barras
    kmax = int(np.argmax(db))
    for k in range(8):
        barras[k].set_height(alturas[k])
        barras[k].set_linewidth(2.5 if k == kmax else 0.8)
        txt_db[k].set_y(alturas[k] + 0.2)
        txt_db[k].set_text(f"{db[k]:.0f} dB")

    banda_txt = f"banda más fuerte: B{kmax+1}" if np.max(alturas) > 0.5 else "silencio"
    titulo.set_text(f"fs real = {fs_real:.0f} Hz   |   {banda_txt}   |   "
                    f"{'tono ' + format(tono, '.0f') + ' Hz' if tono > 0 else 'bocina apagada'}")
    return []


anim = FuncAnimation(fig, actualizar, interval=50, cache_frame_data=False)
print("Abriendo la ventana... (ciérrala para terminar)")
plt.show(block=True)
ser.close()
print("Visor cerrado.")
