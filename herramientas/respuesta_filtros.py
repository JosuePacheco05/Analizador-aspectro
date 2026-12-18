"""
Respuesta en frecuencia del banco de 8 filtros biquad del analizador.
Usa los mismos parámetros y fórmulas que src/main.cpp.
Requiere: pip install numpy scipy matplotlib
"""
import numpy as np
import matplotlib.pyplot as plt
from scipy.signal import freqz

FS = 8000.0
BANDAS = [  # (tipo, f0, Q etapa 1, Q etapa 2) -> 4º orden (2 biquads en cascada)
    ("PB", 150, 0.5412, 1.3066),
    ("BP", 200, 1.4, 1.4),
    ("BP", 320, 1.4, 1.4),
    ("BP", 530, 1.4, 1.4),
    ("BP", 870, 1.4, 1.4),
    ("BP", 1400, 1.4, 1.4),
    ("BP", 2300, 1.4, 1.4),
    ("PA", 2900, 0.5412, 1.3066),
]


def biquad(tipo, f0, Q, fs):
    w0 = 2 * np.pi * f0 / fs
    c, s = np.cos(w0), np.sin(w0)
    alpha = s / (2 * Q)
    if tipo == "PB":
        b = [(1 - c) / 2, 1 - c, (1 - c) / 2]
    elif tipo == "PA":
        b = [(1 + c) / 2, -(1 + c), (1 + c) / 2]
    else:
        b = [alpha, 0, -alpha]
    a = [1 + alpha, -2 * c, 1 - alpha]
    return np.array(b) / a[0], np.array(a) / a[0]


if __name__ == "__main__":
    f = np.logspace(np.log10(20), np.log10(FS / 2), 2000)
    plt.figure(figsize=(10, 5))
    for i, (tipo, f0, Q1, Q2) in enumerate(BANDAS):
        h = np.ones_like(f, dtype=complex)
        for e, Q in enumerate((Q1, Q2)):
            b, a = biquad(tipo, f0, Q, FS)
            print(f"B{i+1}.{e+1} {tipo} f0={f0} Hz Q={Q}: b={np.round(b, 6)} a={np.round(a, 6)}")
            _, he = freqz(b, a, worN=f, fs=FS)
            h *= he
        plt.semilogx(f, 20 * np.log10(np.abs(h) + 1e-12), label=f"B{i+1} ({tipo} {f0} Hz)")
    plt.ylim(-40, 3)
    plt.xlim(20, FS / 2)
    plt.grid(True, which="both", alpha=0.3)
    plt.xlabel("Frecuencia [Hz]")
    plt.ylabel("Magnitud [dB]")
    plt.title(f"Banco de filtros IIR de 4º orden (fs = {FS:.0f} Hz)")
    plt.legend(fontsize=8, ncol=2)
    plt.tight_layout()
    plt.savefig("respuesta_filtros.png", dpi=150)
    plt.show()
