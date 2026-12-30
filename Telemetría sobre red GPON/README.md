# Sistema de telemetría sobre red GPON

Dos nodos ESP32 con placas propias miden variables ambientales y envían los datos por fibra óptica a un servidor, que los guarda, los muestra en tableros y avisa por correo cuando hay una alarma.

Proyecto Final Integrador de Ingeniería Electrónica, Universidad Nacional de San Martín. **Nota: 10.**

<!-- VIDEO: borrar esta línea y arrastrar acá el .mp4 de menos de 10 MB -->

<p>
  <img src="img/nodo-invernadero.jpg" alt="Placa del nodo del invernadero, con ESP32, display OLED y sensores" width="420">
  <img src="img/nodo-exterior.jpg" alt="Placa del nodo de la estación exterior" width="420">
</p>

## Tecnologías

- **Hardware:** ESP32, PCB diseñadas en Altium Designer, display OLED SSD1306, sensores DHT11, LM35, LDR, MQ-2, FC-28, FC-37 y MPU6050
- **Firmware:** C++ con el SDK de Arduino para ESP32 y FreeRTOS
- **Red:** GPON (OLT ZTE C300, dos ONU), VLAN, routers MikroTik, Wi-Fi
- **Servidor:** Docker Compose, Mosquitto (MQTT), Node-RED, InfluxDB, Grafana

## Arquitectura

```mermaid
flowchart LR
    A[Nodo A: invernadero] -->|Wi-Fi| MA[MikroTik A]
    B[Nodo B: estación exterior] -->|Wi-Fi| MB[MikroTik B]
    MA --> OA[ONU 1]
    MB --> OB[ONU 2]
    OA -->|fibra| OLT[OLT ZTE C300]
    OB -->|fibra| OLT
    OLT -->|VLAN 200| MS[MikroTik servidor]
    subgraph SRV["Servidor con Docker Compose"]
        MQ[Mosquitto] --> NR[Node-RED] --> IN[InfluxDB] --> GR[Grafana]
    end
    MS --> MQ
    GR -->|alerta| MAIL[Correo]
```

El escenario planteado es un invernadero y una estación meteorológica alejados del servidor central. Se construyó y probó a escala de laboratorio.

## Los nodos

| Nodo | Qué mide | Alarmas |
| --- | --- | --- |
| A: invernadero | Temperatura y humedad del aire, temperatura y humedad del suelo, luz, gas o humo | Temperatura alta o baja, humedad baja, suelo seco, gas o humo, riesgo de helada |
| B: estación exterior | Temperatura y humedad del aire, temperatura del suelo, lluvia, luz, viento por vibración | Lluvia, viento fuerte, tormenta, riesgo de helada |

- Cada nodo corre cinco tareas de FreeRTOS repartidas entre los dos núcleos. Una cola concentra los mensajes, y una sola tarea los publica por MQTT.
- El display y los LED muestran mediciones, alarmas y estado de la conexión en el lugar, aunque se caiga la red.
- Si se corta la conexión, el nodo se reconecta solo y vuelve a enviar el estado de sus alarmas.

<p>
  <img src="img/pcb-3d-invernadero.jpg" alt="Vista 3D de la placa del invernadero" width="400">
  <img src="img/pcb-3d-exterior.jpg" alt="Vista 3D de la placa de la estación exterior" width="400">
</p>

<img src="img/montaje.jpg" alt="Los dos nodos montados con sus sensores en el laboratorio" width="600">

## Tableros y alertas

Grafana tiene un tablero por sitio y otro que los compara, además de diez reglas de alerta con aviso por correo.

<p>
  <img src="img/grafana-sitio-b.jpg" alt="Tablero de Grafana con el estado actual de la estación exterior" width="420">
  <img src="img/grafana-historico.jpg" alt="Tablero de Grafana con el histórico de las variables" width="420">
</p>

## Resultados

| Prueba | Resultado |
| --- | --- |
| Red óptica | Sin caídas ni pérdida de paquetes |
| Del sensor a la base de datos | Unos 3 segundos |
| Aviso por correo | Unos 2 minutos y 20 segundos, según los tiempos configurados en Grafana |
| 48 horas sin intervención | 99,8 % de los datos conservados, con 98 reinicios de los nodos |
| 48 horas con la corrección | Ningún reinicio |

## Problemas resueltos

- **Los nodos se reiniciaban solos.** El watchdog de interrupciones los reinició 98 veces en 48 horas. Las pruebas apuntaron a la lectura del DHT11, cuya biblioteca deshabilita las interrupciones. Al pasar esa tarea al otro núcleo del ESP32, la prueba se repitió sin reinicios.
- **Se cortaba la conexión con el broker.** Los tres routers estaban muy cerca y se interferían. Se resolvió con canales Wi-Fi separados: 1, 6 y 11.
- **Aparecían alarmas viejas como nuevas.** El broker reenviaba mensajes retenidos. Los eventos ahora se publican sin retención y también se filtran en Node-RED.

## Limitaciones y próximos pasos

- El enlace óptico se probó con unos 6 m de fibra por ONU. Falta medir con tendidos largos.
- El broker no usa autenticación ni cifrado, porque se pensó para una red de laboratorio aislada. El siguiente paso es MQTT sobre TLS con usuarios.
- Los sensores son económicos y no se calibraron contra un instrumento patrón.

## Contenido

| Carpeta | Contenido |
| --- | --- |
| [`Firmware Nodos/`](Firmware%20Nodos) | Código de los nodos A y B |
| [`Plataforma de procesamiento/`](Plataforma%20de%20procesamiento) | Docker Compose, Mosquitto y procesamiento en Node-RED |
| [`Red GPON/`](Red%20GPON) | Configuración de la OLT |
| [`Red Mikrotik/`](Red%20Mikrotik) | Configuración de los tres routers |
| [`docs/`](docs) | [Informe completo](docs/PFI-Facundo-Ramos.pdf) y [Presentación en Power Point](docs/Defensa%20PFI%20–%20Telemetría%20GPON.pdf) |

Las credenciales y los parámetros ajenos al proyecto se omitieron de los archivos.

## Autor

Facundo Emanuel Ramos, Ingeniero Electrónico | [LinkedIn](https://www.linkedin.com/in/facundo-ramos4)

Tutora: Dra. María Claudia Abeledo. Cotutor: Dr. Javier Guevara. Laboratorio CIDI, Escuela de Ciencia y Tecnología, UNSAM, 2026.

© 2026 Facundo Emanuel Ramos. Código publicado como portfolio. Para usarlo, contactame. Las librerías de terceros mantienen sus propias licencias.
