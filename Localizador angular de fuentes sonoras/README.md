# Localizador angular de fuentes sonoras

Equipo embebido que detecta de qué dirección viene un aplauso o un chasquido, en 360°, y la muestra en una pantalla. Usa tres micrófonos digitales y un STM32F446RE que hace todo el procesamiento.

<!-- VIDEO: borrar esta línea y arrastrar acá el .mp4 de menos de 10 MB -->

<p>
  <img src="img/equipo.png" alt="Equipo armado, con la pantalla, la placa NUCLEO y los tres micrófonos" width="400">
  <img src="img/deteccion.png" alt="Pantalla que marca un sonido detectado a 228,1 grados" width="295">
</p>

## Tecnologías

- **Hardware:** NUCLEO-F446RE (Cortex-M4), 3 micrófonos MEMS INMP441, display ST7920 de 128x64, sensor de temperatura LM35, PCB propia
- **Firmware:** C, FreeRTOS, HAL de STM32, CMSIS-DSP, u8g2
- **Interfaces:** I2S con DMA, SPI, ADC, UART

## Cómo funciona

El sonido llega a cada micrófono con una diferencia de tiempo mínima. Con esas diferencias y la geometría del arreglo, un triángulo equilátero de 6 cm de lado, se calcula el ángulo.

1. **Adquisición:** los tres micrófonos se leen a 48 kHz por I2S con DMA circular. Dos comparten un bus y el tercero usa otro periférico.
2. **Filtrado:** un filtro pasabanda de 300 Hz a 8 kHz atenúa el ruido fuera de la banda de interés.
3. **Detección:** se compara la energía de cada bloque con un piso de ruido que se adapta al ambiente.
4. **Retardos:** se estiman con correlación cruzada GCC-PHAT, con una FFT de 256 puntos e interpolación parabólica para lograr resolución menor a una muestra.
5. **Ángulo:** se resuelve la geometría y se obtiene la dirección con `atan2`.

La temperatura medida con el LM35 corrige la velocidad del sonido, que fija el retardo máximo posible entre micrófonos.

### Tareas de FreeRTOS

```mermaid
flowchart LR
    ISR[Interrupciones I2S/DMA] -->|notificación| DSP[DSP: filtrado y detección]
    DSP -->|cola| ANG[AngleCalc: GCC-PHAT y ángulo]
    ANG -->|cola| DIS[Display]
    ANG -->|cola| OUT[Salida por UART]
    TMP[Temperatura] -->|velocidad del sonido| ANG
```

La tarea de audio tiene la prioridad más alta, así el cálculo del ángulo no le hace perder muestras. Un semáforo contador administra tres buffers reutilizables para las ventanas de análisis.

## Conexiones

| Dispositivo | Señal | Pin |
| --- | --- | --- |
| Micrófonos 1 y 2 (I2S2) | SCK / WS / SD | PB10 / PB12 / PC1 |
| Micrófono 3 (I2S3) | SCK / WS / SD | PC10 / PA4 / PB0 |
| Display ST7920 (SPI1) | SCLK / SID / CS / RST | PA5 / PA7 / PB6 / PC7 |
| LM35 (ADC1, canal 9) | Salida filtrada | PB1 |

Los micrófonos 1 y 2 comparten las líneas y se distinguen por el pin L/R: a GND en el 1 y a 3,3 V en el 2.

<img src="img/esquematico.png" alt="Esquemático de conexiones" width="700">

## PCB

<p>
  <img src="img/pcb-3d.png" alt="Vista 3D de la PCB con los componentes" width="350">
  <img src="img/pcb-pistas.png" alt="Pistas de la PCB" width="350">
</p>

## Cómo usarlo

1. Verificar el jumper JP5 de la NUCLEO: `U5V` para alimentar por USB o `E5V` para alimentar con 5 V por la bornera.
2. Conectar la alimentación y esperar unos segundos a que se estabilice.
3. Aplaudir a un metro o más, en un ambiente sin mucho ruido de fondo.

La pantalla marca la dirección y el ángulo. El mismo resultado sale por UART a 115200 baudios:

```text
Aplauso | tau1=<muestras> tau2=<muestras> muestras | azimut=<grados> deg
```

## Resultados

- Cobertura de 360° con tres micrófonos.
- Error de hasta 7,8° en las cuatro direcciones de referencia medidas (0°, 90°, 180° y 270°), antes de la corrección por interpolación que describe el manual de ingeniería.
- Consumo medido: 838 mW.

## Problemas resueltos

- **Los micrófonos entregaban datos desalineados.** El INMP441 necesita 32 pulsos de reloj por canal y el I2S estaba configurado con 16. Se resolvió con tramas de 32 bits.
- **El tercer micrófono no podía compartir reloj con los otros dos.** El I2S2 y su extensión usan el mismo canal de DMA para recibir. Se pasó al I2S3 y se compensó el desfasaje fijo con una constante de calibración.
- **La temperatura no cambiaba el resultado.** La velocidad del sonido se cancelaba en el cálculo del ángulo. Ahora se usa para limitar los retardos al máximo físicamente posible.

## Contenido

| Carpeta | Contenido |
| --- | --- |
| [`src/`](src) | Código principal del firmware |
| [`docs/`](docs) | Manuales de [ingeniería](docs/manual-ingenieria.pdf), [usuario](docs/manual-usuario.pdf) y [reparaciones](docs/manual-reparaciones.pdf) |
| [`img/`](img) | Fotos, esquemático y PCB |

## Autor

Facundo Emanuel Ramos, Ingeniero Electrónico | [LinkedIn](https://www.linkedin.com/in/facundo-ramos4)

Proyecto de Electrónica Digital III, Universidad Nacional de San Martín, 2026.
