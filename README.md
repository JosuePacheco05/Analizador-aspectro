# Analizador de espectro de audio de 8 bandas

Un ESP32 muestrea un micrófono a 8 kHz, separa el audio en 8 bandas con filtros IIR de cuarto orden y muestra el nivel de cada banda como una barra en una matriz LED de 8 × 8. Un visor en Python grafica en la PC lo que calcula la placa.

Proyecto de Procesador Digital de Señales, Ingeniería Mecatrónica, IPN UPIIH. Proyecto individual.

<p align="center">
  <img src="docs/fotos/voz_grave.jpg" width="56%" alt="La matriz LED mostrando las barras de una voz grave"/>
  <img src="docs/fotos/circuito.jpg" width="24%" alt="Circuito armado en protoboard: ESP32, micrófono, matriz y generador de tonos"/>
</p>

<p align="center">
  <a href="docs/video.mp4"><img src="docs/video_portada.jpg" width="35%" alt="Analizador de espectro con la matriz LED"/></a>
  <br><sub>▶ Video en funcionamiento</sub>
</p>

```
MAX9814 → ADC 12 bits a 8 kHz → quitar DC → 8 filtros IIR (2 biquads c/u) → RMS por banda → dB → ganancia automática → matriz 8 × 8
```

## Requisitos

**Hardware**

- ESP32 DevKit de 38 pines (ESP-WROOM-32)
- Micrófono MAX9814 (salida analógica con control automático de ganancia)
- Matriz LED roja 8 × 8 1088BS (ánodo común en filas) y sus resistencias
- Para el generador de tonos de prueba: bocina, transistor NPN con 1 kΩ en la base y potenciómetro

**Software**

- VS Code con la extensión **PlatformIO IDE** (el `platformio.ini` fija `espressif32@6.9.0`; no hay bibliotecas externas)
- Para el visor: Python 3 con `pyserial`, `numpy` y `matplotlib`
  ```
  pip install pyserial numpy matplotlib
  ```
- Para graficar la respuesta de los filtros sin la placa: además `scipy`

## Conexiones

| Señal | GPIO del ESP32 |
|---|---|
| Salida del MAX9814 | 34 (ADC1, solo entrada) |
| Filas de la matriz, de arriba hacia abajo | 23, 22, 21, 19, 18, 5, 17, 16 |
| Columnas de la matriz, de izquierda a derecha | 32, 33, 25, 26, 27, 14, 13, 4 |
| Bocina (base del transistor) | 15 |
| Cursor del potenciómetro | 35 (ADC1, solo entrada) |

Los pines de la matriz 1088BS que van a cada fila y columna están en el comentario de `src/main.cpp`.

## Cómo correrlo

1. Abre esta carpeta en VS Code; PlatformIO detecta el proyecto solo.
2. Conecta el ESP32 y presiona **Upload** (o `pio run -t upload` en la terminal de PlatformIO).
3. Habla o pon música cerca del micrófono: las barras deben moverse. Con la perilla del potenciómetro la bocina barre tonos de 100 Hz a 4 kHz y la barra encendida se recorre de banda en banda.
4. Para el visor, cierra el monitor serie y corre:
   ```
   python herramientas/visor_pc.py          (busca el puerto solo)
   python herramientas/visor_pc.py COM5     (o indica el puerto)
   ```
   Muestra la señal en el tiempo, su FFT con las 8 bandas marcadas, la respuesta de los filtros calculada con los coeficientes que manda la placa y el nivel de cada banda.

Para ver la respuesta de los filtros sin hardware: `python herramientas/respuesta_filtros.py`.

## Configuración

Al inicio de `src/main.cpp`:

| Opción | Para qué |
|---|---|
| `MODO_PC` | 1 = manda datos al visor a 921600 baudios |
| `DEBUG_SERIAL` | 1 = imprime los niveles en texto (solo con `MODO_PC 0`) |
| `FILAS_SON_ANODO` | 1 para la 1088BS; si no enciende nada, prueba con 0 |
| `GENERADOR_TONOS` | 1 = bocina y potenciómetro activos |
| `RANGO_DB`, `PICO_MIN_DB` | Rango de las 8 filas y nivel mínimo para que el ruido no encienda LEDs |
| `BANDAS[]` | Tipo, frecuencia, Q de cada etapa y ganancia de cada banda |

## Bandas

| Banda | Tipo | Frecuencia | Diseño |
|---|---|---|---|
| B1 | Pasa bajas | < 150 Hz | Butterworth de 4.º orden (Q = 0.5412 y 1.3066) |
| B2 a B7 | Pasa banda | 200, 320, 530, 870, 1400, 2300 Hz | 2 etapas iguales con Q = 1.4 |
| B8 | Pasa altas | > 2.9 kHz | Butterworth de 4.º orden |

<p align="center">
  <img src="herramientas/respuesta_filtros.png" width="80%" alt="Respuesta en frecuencia de los 8 filtros"/>
</p>

## Protocolo con el visor

Texto, una línea por mensaje, a 921600 baudios:

```
B,fs,banda,etapa,tipo,f0,Q,b0,b1,b2,a1,a2   coeficientes de cada biquad (cada ~5 s o al recibir 'i')
L,fsReal,tono,piso,dB1..dB8,h1..h8          niveles de cada bloque (~31 por segundo)
S,x0,x1,...,x255                            un bloque de muestras para la señal y la FFT (~10 por segundo)
```

## Si algo no funciona

- **`No pude abrir COM5`:** el monitor serie de PlatformIO sigue abierto; solo un programa puede usar el puerto.
- **`matplotlib no puede abrir ventanas`:** instala `pip install PyQt5` y vuelve a correr el visor.
- **La matriz no enciende o sale invertida:** cambia `FILAS_SON_ANODO`.
- **Todas las barras encendidas en silencio:** sube `PICO_MIN_DB`.

## Estructura

```
src/main.cpp                       muestreo, filtros, matriz, generador de tonos y envío al visor
platformio.ini                     placa y plataforma de PlatformIO
herramientas/visor_pc.py           visor en tiempo real en la PC
herramientas/respuesta_filtros.py  respuesta en frecuencia de las 8 bandas (scipy)
docs/                              fotos y reporte técnico
```

## Documentación

El [reporte técnico](docs/reporte_analizador_espectro.pdf) explica el muestreo, el diseño de los filtros (polos y ceros, respuesta al impulso, orden 2 contra orden 4) y las pruebas con tonos, voz y música.
