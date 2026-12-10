# Exoglove

Exoglove es un proyecto de prótesis/guante exoesquelético orientado a la rehabilitación y el control de movimiento de la muñeca y la mano. Este repositorio reúne el software, la lógica de control, los archivos de hardware/ensamblaje y los recursos de visión usados para desarrollar y validar el sistema.

## Alcance del proyecto

El proyecto Exoglove integra:
- control de actuadores mediante ODrive y comunicación BLE,
- firmware para microcontroladores Arduino Nano,
- procesamiento de visión para estimación de postura y movimiento de la mano,
- herramientas de validación, registro de datos y generación de gráficas,
- archivos CAD y recursos auxiliares para el desarrollo mecánico y eléctrico.

Además de su desarrollo técnico, Exoglove ha tenido un alcance significativo en el ámbito académico y en la transferencia de conocimiento hacia la comunidad científica en robótica y bioingeniería. Como parte de estas acciones de divulgación, el equipo presentó el artículo **_Desarrollo de un exoesqueleto para asistencia y rehabilitación de mano_** en el **Simposio del Comité Español de Automática (CEA)**, dentro de la sección de Bioingeniería del Vol. 2, Núm. 2 (2026). Esta publicación forma parte de las actas oficiales del simposio, un foro de referencia nacional para la presentación de avances en automatización, robótica y tecnologías aplicadas a la salud.

- Artículo relacionado con el software de Exoglove:  
  http://138.100.76.10/index.php/SimposiosCEA/article/view/187  
- Página del Comité Español de Automática (CEA):  
  https://www.ceautomatica.es/

## Estructura del repositorio

- [arduino_nano/](arduino_nano/): firmware para la comunicación entre nodos maestro/esclavo y los microcontroladores.
- [cad_files/](cad_files/): archivos de diseño mecánico y piezas asociadas al prototipo.
- [control/](control/): módulos de control del sistema, incluyendo:
  - lógica de control del esclavo sin interfaz gráfica ([exoglove_core.py](control/exoglove_core.py)),
  - interfaz gráfica Tkinter para el control del esclavo ([slave_ctrl_interface.py](control/slave_ctrl_interface.py)),
  - control de posición y velocidad,
  - control de relés y comunicación con ODrive,
  - registro EMG Noraxon e ingesta cloud ([NoraxonRegister.md](control/NoraxonRegister.md)),
  - scripts de validación y análisis de datos, y tests automáticos ([control/tests/](control/tests/)).
- [frontend/](frontend/): interfaz web de supervisión, para usar la Raspberry Pi sin monitor desde el navegador del portátil a través de SSH.
- [vision/](vision/): pipeline de visión para detección de mano, calibración de cámara, estimación de ángulos y análisis de rangos de movimiento.
- [requirements.txt](requirements.txt): dependencias principales de Python para ejecutar el software del proyecto.

## Componentes principales

### 1. Control
La carpeta [control/](control/) contiene la lógica de supervisión y operación del sistema. Incluye:
- control de motores mediante ODrive,
- interfaz gráfica para monitorizar estados y ajustar setpoints,
- manejo de señales de relé y seguridad,
- scripts para pruebas, medición de desempeño y análisis de datos.

Conexionado del relé en la Raspberry Pi 5 ([control/relay_ctrl.py](control/relay_ctrl.py), numeración BCM de `gpiozero`):

| Señal | GPIO (BCM) | Pin físico | Notas |
|---|---|---|---|
| Relé (alimentación del ODrive) | GPIO4 | 7 | Activo a nivel bajo; se enciende al arrancar la app, se apaga si se pierde el ODrive y en el apagado seguro, y se vuelve a encender al rearmar |
| Botón de encendido/apagado | GPIO17 | 11 | Contra GND, con pull-up interno. No usar GPIO3 (pin 5): es SCL del bus I2C, activo por defecto |

### 2. Interfaz de supervisión

La lógica de supervisión está separada de la interfaz gráfica:

| Fichero | Qué contiene |
|---|---|
| [control/exoglove_core.py](control/exoglove_core.py) | `ExogloveController`: configuración y calibración del ODrive, intercambio de motores, detección de desconexión y rearme del ODrive, servidor BLE, watchdog, registro EMG, ingesta cloud y apagado seguro. No depende de ninguna interfaz gráfica. |
| [control/slave_ctrl_interface.py](control/slave_ctrl_interface.py) | Ventana Tkinter. Necesita pantalla: la de la Pi o reenvío X11 (`ssh -Y`). |
| [frontend/app.py](frontend/app.py) | Interfaz web (Flask) con las mismas funciones. Pensada para la Pi sin monitor. |

Las dos interfaces ofrecen:
- un indicador de estado por rol (amarillo: inicializando/calibrando, verde: OK, rojo: error o ODrive desconectado) con el motor que lo ejecuta,
- el setpoint de cada rol: velocidad de la muñeca (0–20 rev/s) y posición de la mano (0–5 rev),
- el botón de intercambio de motores,
- el botón de rearme del ODrive tras una desconexión,
- botones de comandos manuales que simulan el mando físico (ver abajo),
- el inicio y fin de la grabación EMG Noraxon y la ingesta cloud de las sesiones guardadas,
- el apagado seguro al cerrar: los dos motores en IDLE, la sesión EMG guardada y el relé (alimentación) apagado.

La interfaz web añade un registro con los últimos mensajes de estado y el último comando BLE recibido.

#### Ejecución rápida de la interfaz vía SSH desde Ubuntu
```bash
ssh -N -L 8000:127.0.0.1:8000 juan@rpi5-exoglove.local
# introducir contraseña del usuario y abrir en el navegador el enlace
```
[Enlace al localhost](http://localhost:8000)

#### Intercambio de motores (M0 ⇄ M1)

Por defecto el rol **muñeca** (supinación/pronación, control en velocidad, bloque `axis0` de [odrive_config.json](control/odrive_config.json)) se ejecuta en el motor M0 (`axis0` del ODrive) y el rol **mano** (flexión/extensión, control en posición, bloque `axis1`) en M1.

El botón *Swap motors (M0 ⇄ M1)* intercambia los motores: cada rol conserva su configuración de control, su setpoint y sus comandos BLE, y solo cambia el motor físico que lo ejecuta.

Cada bloque de [odrive_config.json](control/odrive_config.json) mezcla dos tipos de parámetros, y el intercambio los trata de forma distinta:

| Parámetros | Bloques del JSON | Con el intercambio |
|---|---|---|
| Calibración del motor físico | `motor.config` (pares de polos, corriente y tensión de calibración…) y `encoder.config` (`cpr`, `calib_scan_distance`…) | **No se mueven**: `axisN` recibe siempre los del bloque `axisN`, porque describen el motor conectado a esa salida |
| Control del rol | `controller.config` (`kp`, `kv`, `ki`, `vel_limit`, `control_mode`, `input_mode`, `vel_ramp_rate`) | **Siguen al rol**: tras el intercambio, M1 recibe los del bloque `axis0` (muñeca) y M0 los del bloque `axis1` (mano) |
 Sirve para probar cada módulo (antebrazo/muñeca o mano) por separado cuando solo hay un motor disponible o cableado.

Al pulsarlo:
1. los dos motores se ponen a velocidad 0 y en IDLE, y dejan de aceptar comandos BLE;
2. se cambia la asignación y se borran los errores del ODrive;
3. se repite la **secuencia de calibración completa** de los dos roles (unos 32 s por motor).

El botón está desactivado mientras hay una calibración en curso, incluida la del arranque. Si un motor no está conectado, su rol queda en ERROR y el otro funciona con normalidad. La asignación no se guarda: cada arranque vuelve a muñeca→M0 y mano→M1.

#### Desconexión y rearme del ODrive

Si el ODrive desaparece durante el funcionamiento, porque se ha quitado el USB o se ha cortado su alimentación (por ejemplo con el botón del relé al detectar vibración en un motor), la app:
1. lo detecta en menos de un segundo: lee `vbus_voltage` cada 0,5 s y también reconoce el error `Device <serie> disconnected` en cualquier acceso (comandos BLE, watchdog, calibración);
2. separa los dos roles de sus motores, los marca como `DISCONNECTED` (rojo) e interrumpe la calibración que estuviera en curso, incluida la de un intercambio;
3. **apaga el relé** por seguridad: sin USB el ODrive mantendría el último comando;
4. muestra *ODrive: disconnected (power cut) - re-arm needed* y activa el botón *Re-arm ODrive*. El servidor BLE y el watchdog siguen funcionando.

El rearme **es siempre manual**: la app nunca vuelve a alimentar la placa por sí sola, porque el corte puede haberse hecho por seguridad. Antes de pulsar el botón hay que resolver la causa del corte y dejar el guante en una posición segura. Al pulsarlo, y tras confirmarlo:
1. los motores pasan a IDLE, si la placa sigue conectada;
2. el relé se apaga 3 s y se vuelve a encender;
3. la app espera al ODrive en el USB durante 30 s como máximo;
4. se repite la configuración y la **calibración completa** de los dos roles, manteniendo la asignación de motores actual (también si estaban intercambiados);
5. el ciclo normal continúa: los comandos BLE del mando vuelven a mover los motores y el intercambio vuelve a estar disponible.

Si el ODrive no aparece, se indica en el estado y el rearme se puede repetir. El botón también sirve si el ODrive no se encontró al arrancar: la búsqueda inicial ya no espera indefinidamente, sino 30 s. Sin relé disponible, el rearme solo busca la placa y hay que alimentarla a mano. El rearme y el intercambio no se pueden pedir mientras hay una calibración en curso.

#### Comandos manuales (simulación del mando BLE)

Para ajustar o mover un motor sin el mando físico (pruebas de control, nuevas calibraciones), cada rol tiene los mismos botones que el panel del Arduino, con su etiqueta del OLED y su código BLE:

| Rol | Botones | Código |
|---|---|---|
| Muñeca | `PRN` · `SUP` | `0010` · `0001` |
| Mano | `OPN` · `CLS` | `0100` · `1000` |

Funcionan igual que el mando:
- se **mantienen pulsados** para mover el motor y al soltarlos se envía `0000`, que lo para; también se pueden accionar con el teclado (espacio o Enter);
- la velocidad es el setpoint del slider del rol, y el comando va al motor que ejecuta el rol (sigue al intercambio M0 ⇄ M1);
- la interfaz repite el comando cada 200 ms mientras se mantiene pulsado; si deja de llegar (navegador cerrado, túnel SSH caído), el watchdog para el motor en 0,75 s;
- el botón *STOP (0000)* para los dos motores;
- los botones de un rol solo están activos cuando su motor está calibrado; nunca durante una calibración, un intercambio o con el ODrive desconectado.

Si el mando también está conectado y con ENABLE activo:
- mientras se mantiene un botón de la interfaz, se ignoran los `0000` que el mando envía cada 250 ms sin ningún botón pulsado;
- un botón pulsado en el mando físico **tiene siempre prioridad**: los comandos de la interfaz se rechazan hasta 0,75 s después del último comando del mando.

La etiqueta de la web indica si el último comando llegó por BLE o desde la interfaz.

El watchdog ahora olvida el último comando al parar los motores. Así, si el mismo comando vuelve a llegar después, el motor se mueve otra vez; antes se quedaba parado hasta recibir un comando distinto.

#### Uso desde el portátil por SSH (Pi sin monitor)

**Opción recomendada: interfaz web con túnel SSH.** No hace falta instalar nada en el portátil.
Guía completa paso a paso, con un comando único y solución de problemas: [frontend/GUIA_SSH.md](frontend/GUIA_SSH.md).

1. En la Pi, con el usuario de la sesión SSH (necesita acceso al ODrive por USB, al Bluetooth y a los GPIO, igual que la ventana Tkinter):
   ```bash
   ssh <usuario>@rpi5-exoglove.local
   cd EXOGLOVE
   source exoglove_env/bin/activate
   python frontend/app.py [--noraxon-ip 192.168.1.50] [--noraxon-port 9220] [--port 8000]
   ```
   Al arrancar, la app muestra el comando exacto del túnel para ese usuario y esa Pi.
2. En el portátil, en otra terminal, abrir el túnel y dejarlo abierto:
   ```bash
   ssh -L 8000:localhost:8000 <usuario>@rpi5-exoglove.local
   ```
3. Abrir `http://localhost:8000` en el navegador del portátil.

Por defecto el servidor solo escucha en `127.0.0.1`, así que solo es accesible a través del túnel. La API no tiene autenticación y mueve los motores: `--host 0.0.0.0` (acceso desde cualquier equipo de la red en `http://rpi5-exoglove.local:8000`) solo debe usarse en una red de confianza.

`Ctrl+C` en la Pi (o un `SIGTERM` de systemd) ejecuta el mismo apagado seguro que cerrar la ventana Tkinter. `GET /health` devuelve el estado del servidor y puede usarse como `HEALTH_URL` en un despliegue.

API JSON (los `POST` exigen `Content-Type: application/json`; responden `{"ok": ..., "state": ...}` y `409` si la acción no es posible en ese momento):

| Método y ruta | Acción |
|---|---|
| `GET /api/state` | Estado completo (roles, motores, calibración, EMG, ingesta, registro) |
| `POST /api/setpoint` | `{"role": "wrist" \| "hand", "value": número}` (se limita al rango del rol) |
| `POST /api/swap` | Intercambiar motores y recalibrar |
| `POST /api/rearm` | Rearmar el ODrive: ciclo de alimentación con el relé, reconexión y calibración completa |
| `POST /api/command` | `{"command": "0001" \| "0010" \| "0100" \| "1000" \| "0000"}`: simula un comando del mando BLE (hay que repetirlo cada 200 ms mientras dure y enviar `0000` al terminar; `409` si el rol no tiene motor calibrado o el mando está enviando un comando) |
| `POST /api/emg/start` · `POST /api/emg/stop` | Iniciar / finalizar la grabación EMG |
| `POST /api/ingest` | Subir a la nube las sesiones EMG guardadas |

**Alternativa: ventana Tkinter por reenvío X11.** Desde Ubuntu no hace falta nada más en el portátil; en la Pi hay que instalar `xauth` (`sudo apt install -y xauth`):
```bash
ssh -Y <usuario>@rpi5-exoglove.local
echo $DISPLAY          # debe mostrar algo como localhost:10.0
cd EXOGLOVE/control && python slave_ctrl_interface.py
```
Es más lento que la interfaz web, sobre todo con conexiones inestables.

### 3. Firmware embedded
En [arduino_nano/](arduino_nano/) se almacenan los programas para los microcontroladores que participan en la comunicación del sistema, tanto en el lado maestro como en el esclavo.

El mando maestro ([master_com.ino](arduino_nano/master_com.ino)) tiene cinco botones en fila. Todos van contra GND con pull-up interno. De izquierda a derecha:

| Botón | Pin | Acción | Columna OLED |
|---|---|---|---|
| ENABLE | D2 | Habilita/deshabilita el envío de comandos | STOP |
| Pronación | D5 | Muñeca | PRN |
| Supinación | D6 | Muñeca | SUP |
| Abrir | D4 | Mano | OPN |
| Cerrar | D3 | Mano | CLS |

Los dos botones junto a ENABLE mueven la muñeca y los dos de la derecha mueven la mano. La pantalla OLED muestra las columnas en ese mismo orden. El comando BLE no cambia: siempre son 4 bits en el orden CLOSE, OPEN, PRON, SUP (por ejemplo, `1000` = cerrar). Por eso el esclavo y la Raspberry Pi no necesitan cambios.

### 4. Visión computacional
La carpeta [vision/](vision/) implementa soluciones basadas en OpenCV y MediaPipe para:
- detectar manos y puntos de referencia,
- calcular ángulos articulares,
- generar imágenes procesadas y datos de prueba para evaluación del sistema.

### 5. Diseño mecánico
En [cad_files/](cad_files/) se encuentran recursos CAD relacionados con la estructura física del dispositivo.

## Requisitos

El proyecto utiliza Python y varias librerías como:
- OpenCV
- NumPy
- ODrive
- Bluezero
- Matplotlib
- gpiozero
- Flask (interfaz web)

Se recomienda crear un entorno virtual e instalar las dependencias desde [requirements.txt](requirements.txt).

## Ejecución rápida

1. Crear un entorno virtual:
   ```bash
   python3 -m venv --system-site-packages exoglove
   source exoglove/bin/activate
      ```
2. Instalar dependencias:
   ```bash
   pip install -r requirements.txt
   ```
3. Ejecutar los módulos según la tarea:
   - interfaz de supervisión web: `python frontend/app.py` (ver [Uso desde el portátil por SSH](#uso-desde-el-portátil-por-ssh-pi-sin-monitor))
   - interfaz de supervisión Tkinter: `cd control && python slave_ctrl_interface.py`
   - control del sistema: scripts en [control/](control/)
   - visión: scripts en [vision/](vision/)
   - firmware: cargar los archivos en [arduino_nano/](arduino_nano/)

## Tests e integración continua

Los tests automáticos no necesitan el hardware: sustituyen el ODrive, el BLE y los GPIO por dobles de prueba ([control/tests/hardware_fakes.py](control/tests/hardware_fakes.py)).

| Suite | Qué verifica |
|---|---|
| [control/tests/test_noraxon_*.py](control/tests/) | Registro EMG Noraxon contra un servidor MR4 simulado |
| [control/tests/test_motor_swap.py](control/tests/test_motor_swap.py) | Intercambio de motores: la configuración de control y los comandos BLE siguen al rol, la calibración de cada motor se queda en su salida, recalibración completa, caso de un solo motor, peticiones concurrentes y apagado |
| [control/tests/test_odrive_rearm.py](control/tests/test_odrive_rearm.py) | Desconexión del ODrive (USB o alimentación): detección, corte del relé, interrupción de la calibración, BLE y watchdog sin fallos; rearme con ciclo del relé, reconexión, recalibración con la asignación actual, reintento y apagado durante el rearme |
| [control/tests/test_manual_commands.py](control/tests/test_manual_commands.py) | Comandos manuales: mueven igual que el mando BLE, siguen al rol tras el intercambio, validación de códigos, convivencia con el mando (sus `0000` no paran un comando mantenido y sus comandos reales tienen prioridad) y watchdog |
| [control/tests/test_exoglove_core.py](control/tests/test_exoglove_core.py) | Resto del controlador: setpoints, estado para las interfaces, watchdog, EMG, ingesta y relé |
| [control/tests/test_relay_ctrl.py](control/tests/test_relay_ctrl.py) | Búsqueda del gpiochip de los 40 pines por su etiqueta (p. ej. `gpiochip15` en la Pi 5), `EXOGLOVE_GPIOCHIP`, uso de ese chip también con el gpiozero de Raspberry Pi OS (que ignora el chip indicado), carga de lgpio desde un directorio de trabajo sin escritura (servicio) y errores claros en vez de caer a RPi.GPIO |
| [control/tests/test_tk_interface.py](control/tests/test_tk_interface.py) | Ventana Tkinter sobre el controlador (necesita pantalla; sin ella se omite en local) |
| [frontend/tests/test_web_app.py](frontend/tests/test_web_app.py) | Interfaz web: página, API (incluidos el rearme y los comandos manuales), validación de datos y comando del túnel SSH |

Ejecución local (Python 3.10, como el entorno `exoglove`):
```bash
python -m venv .venv
.venv/bin/pip install -r control/tests/requirements.txt
.venv/bin/python -m pytest control/tests frontend/tests
```
Si ROS está cargado en la terminal, añadir `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` delante de `pytest`.

El workflow [test-noraxon-recorder.yml](.github/workflows/test-noraxon-recorder.yml) ejecuta todas estas suites en cada pull request a `main` que modifique `control/` (lógica, interfaces, configuración o tests) o `frontend/`. Los tests de Tkinter se ejecutan con `xvfb-run` (pantalla virtual).

## Notas

Este repositorio funciona como una base de desarrollo para el prototipo Exoglove, abarcando tanto el software de control como los componentes de percepción y validación del sistema
