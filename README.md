# Analizador de espectro de audio de 8 bandas

Un ESP32 escucha el sonido con un micrófono, lo separa en **8 bandas de frecuencia** con un banco de **filtros digitales IIR de cuarto orden** y muestra la intensidad de cada banda como una barra en una matriz LED de 8 × 8, todo en tiempo real.

Proyecto de Procesamiento Digital de Señales, Ingeniería Mecatrónica, IPN UPIIH.

<p align="center">
  <img src="docs/fotos/voz_grave.jpg" width="56%" alt="La matriz LED mostrando las barras de una voz grave"/>
  <img src="docs/fotos/circuito.jpg" width="24%" alt="Circuito armado en protoboard: ESP32, micrófono, matriz y generador de tonos"/>
</p>

## Cadena de procesamiento

```
micrófono MAX9814 → ADC 12 bits a 8 kHz → quitar DC → 8 filtros IIR (4.º orden) → RMS por banda → dB → ganancia automática → matriz 8 × 8
```

- **Muestreo uniforme a 8 kHz** (Nyquist en 4 kHz): cada muestra se toma exactamente 125 µs después de la anterior; el instante objetivo se incrementa en lugar de reiniciarse, así el error no se acumula. La frecuencia real se mide en cada bloque.
- **Bloques de 256 muestras** (32 ms, unos 31 cuadros por segundo) para calcular el valor RMS de cada banda.
- **Escala en dB con ganancia automática:** las 8 filas cubren 30 dB por debajo del pico reciente, con un umbral para que el ruido de fondo no encienda LEDs en silencio. Las barras caen suavemente y un punto marca el pico.

## Banco de filtros

Cada filtro de cuarto orden son **dos biquads en cascada**, diseñados con la transformada bilineal y ejecutados en forma directa II transpuesta:

```
y[n] = b0·x[n] + b1·x[n−1] + b2·x[n−2] − a1·y[n−1] − a2·y[n−2]
```

| Banda | Tipo | Frecuencia | Diseño |
|---|---|---|---|
| B1 | Pasa bajas | < 150 Hz | Butterworth (Q = 0.5412 y 1.3066) |
| B2 a B7 | Pasa banda | 200, 320, 530, 870, 1400, 2300 Hz | 2 etapas con Q = 1.4 |
| B8 | Pasa altas | > 2.9 kHz | Butterworth (Q = 0.5412 y 1.3066) |

Las frecuencias centrales están espaciadas de forma logarítmica (razón ≈ 1.64). Con Q = 1.4 las bandas vecinas se cruzan cerca de −3.6 dB y cada banda atenúa unos 10 dB a su vecina y 22 dB a la siguiente. Las bandas agudas tienen una pequeña ganancia extra porque la música y la voz tienen menos energía ahí.

<p align="center">
  <img src="herramientas/respuesta_filtros.png" width="80%" alt="Respuesta en frecuencia de los 8 filtros"/>
</p>

## Visor en la PC

[`herramientas/visor_pc.py`](herramientas/visor_pc.py) recibe por USB lo que calcula el ESP32 y lo grafica en vivo: la señal en el tiempo, su espectro con FFT y las 8 bandas marcadas, la respuesta de los filtros calculada con los coeficientes que manda la propia placa, y el nivel de cada banda igual que en la matriz.

<p align="center">
  <img src="docs/fotos/visor_tono.png" width="80%" alt="Visor en la PC con un tono de prueba: señal, espectro, respuesta de los filtros y nivel por banda"/>
</p>

## Hardware

| Parte | Componente |
|---|---|
| Control | ESP32 DevKit (ESP-WROOM-32) |
| Micrófono | MAX9814 con control automático de ganancia, al GPIO34 |
| Pantalla | Matriz LED 8 × 8 1088BS, multiplexada por columnas |
| Generador de prueba | Bocina con transistor (GPIO15) y potenciómetro (GPIO35) para barrer tonos de 100 Hz a 4 kHz |

La matriz se refresca con un temporizador de hardware (`esp_timer`) cada 1 ms, una columna a la vez: 125 cuadros por segundo sin parpadeo e independiente del procesamiento de audio.

<p align="center">
  <img src="docs/fotos/generador.jpg" width="30%" alt="Probando con el generador de tonos"/>
</p>

## Cómo compilarlo

1. VS Code con la extensión **PlatformIO IDE**.
2. Abre esta carpeta, conecta el ESP32 y sube el programa (no necesita bibliotecas externas).
3. Para el visor: `pip install pyserial numpy matplotlib` y `python herramientas/visor_pc.py` (cierra antes el monitor serie).

Las opciones están al inicio de [`src/main.cpp`](src/main.cpp): `MODO_PC` para el visor, `GENERADOR_TONOS` para la bocina de prueba y los pines de la matriz.

## Documentación

El [reporte técnico](docs/reporte_analizador_espectro.pdf) explica el muestreo, el diseño de los filtros (polos y ceros, respuesta al impulso, comparación de orden 2 contra orden 4), la implementación y las pruebas con tonos, voz y música.
