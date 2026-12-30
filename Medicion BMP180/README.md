# Lectura de un BMP180 con STM32, a nivel de registros

Medición de presión, temperatura y altura con un sensor BMP180 y un STM32F103, con los datos en una consola serie. Los drivers de I2C y UART están escritos en C directamente sobre los registros, sin HAL ni librerías del fabricante.

<!-- VIDEO: borrar esta línea y arrastrar acá el .mp4 de menos de 10 MB -->

<p>
  <img src="img/montaje.png" alt="Montaje con la Blue Pill, el BMP180, los dos pulsadores y el módulo UART a USB" width="430">
  <img src="img/consola.png" alt="Consola con presión, temperatura y altura" width="330">
</p>

## Tecnologías

- **Hardware:** Blue Pill (STM32F103C8T6, Cortex-M3), sensor BMP180, módulo UART a USB CP2102, dos pulsadores
- **Firmware:** C a nivel de registros
- **Interfaces:** I2C, UART, GPIO, SysTick

## Qué hace

- Configura el reloj del sistema a 72 MHz con el cristal externo y el PLL.
- Lee el BMP180 por I2C a 100 kHz, en su modo de mayor resolución.
- Compensa la presión y la temperatura con los 11 coeficientes de calibración guardados en el sensor.
- Calcula la altura a partir de la presión, en tiempo real o como promedio de 50 muestras.
- Actualiza la consola una vez por segundo, por UART a 9600 baudios.

| Pulsador | Función |
| --- | --- |
| S0 (PA0) | Cambia entre altura en tiempo real y altura promedio |
| S1 (PA1) | Cambia la unidad de presión entre Pa y hPa |

## Conexiones

| Dispositivo | Señal | Pin de la Blue Pill |
| --- | --- | --- |
| BMP180 | SCL | PB10 |
| BMP180 | SDA | PB11 |
| CP2102 | RXI | PB6 (TX) |
| CP2102 | TXO | PB7 (RX) |
| Pulsador S0 | A 3,3 V | PA0 |
| Pulsador S1 | A 3,3 V | PA1 |

Todos los módulos se alimentan con 3,3 V y comparten GND.

<img src="img/conexiones.png" alt="Diagrama de conexiones" width="700">

## Cómo está organizado el código

| Funciones | Qué resuelven |
| --- | --- |
| `PCLK_Config`, `SysTick_Init` | Reloj del sistema y base de tiempo de 1 ms |
| `I2C2_*` | Condiciones de START y STOP, direccionamiento, escritura y lectura de uno o más bytes |
| `BMP180_*` | Calibración, lecturas sin compensar, compensación y altura |
| `USART1_*` | Configuración y envío de caracteres y cadenas |
| `Int_To_String`, `Float_To_String` | Conversión de números a texto, sin `printf` |

El lazo principal usa intervalos basados en `millis()` para medir y mostrar los datos. Cada conversión del sensor sí espera con una demora breve.

## Cómo probarlo

1. Armar el circuito según el diagrama.
2. Compilar `src/main.c` y grabarlo en la Blue Pill con un ST-Link.
3. Abrir una consola serie a 9600 baudios, 8 bits de datos, sin paridad y 1 bit de stop.
4. Presionar S0 y S1 para cambiar el modo de altura y la unidad de presión.

```text
Presión: 101217 Pa

Temperatura: 25.6 °C

Altura en tiempo real: 8.9 m
```

La altura se calcula con una presión de referencia de 101325 Pa a nivel del mar. Para más exactitud, ajustar `P0` en el código con el valor del día.

## Contenido

| Carpeta | Contenido |
| --- | --- |
| [`src/`](src) | Código del firmware |
| [`docs/`](docs) | [Informe](docs/informe.pdf) del proyecto |
| [`img/`](img) | Fotos, conexiones y capturas de la consola |

## Autor

Facundo Emanuel Ramos, Ingeniero Electrónico | [LinkedIn](https://www.linkedin.com/in/facundo-ramos4)

Trabajo final de Electrónica Digital II, Universidad Nacional de San Martín, 2026.
