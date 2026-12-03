# NoraxonRegister

`NoraxonRegister` ([noraxon_register.py](noraxon_register.py)) graba la señal EMG del sistema Noraxon MR4 durante una sesión de Exoglove y la guarda en un archivo NDJSON local. 

| Paso | C# (gateway) | Python |
| --- | --- | --- |
| Lectura del stream HTTP | `NoraxonGateway.FetchAsync` | `NoraxonRegister._fetch` |
| Selección de canales EMG y descarte de solapes | `NoraxonScalarBatchExtractor` | `NoraxonRegister._process_channels` |
| Reloj de muestras (índice → µs) | `NoraxonSampleClock.ToMicroseconds` | `sample_index_to_us` |
| Registro `emg_raw_batch` v3 | `NoraxonSessionRecorder.WriteEmgBatchAsync` | `NoraxonRegister._build_emg_record` |

La clase solo graba. La subida a Supabase está aparte, en [supabase_trigger.py](supabase_trigger.py) (ver [Subida a la nube](#subida-a-la-nube)).

## Sensores

La configuración por defecto sigue el *Protocolo de validación con usuarios - Exoglove* (sección 6.1). Se registran dos canales en el antebrazo derecho:

| `sensorIndex` | `physicalSensorId` | `location` | Músculo | Función en la tarea |
| --- | --- | --- | --- | --- |
| 0 | 1 | `EDC` | Extensor digitorum | Extensión de los dedos (apertura) |
| 1 | 2 | `FDS` | Flexor digitorum superficialis | Flexión de los dedos (cierre y mantenimiento) |

- El lado por defecto es `RT` (brazo derecho), porque el prototipo es para la mano derecha.
- Los sensores del MR4 se deben asignar en ese orden: el sensor 1 del Noraxon en EDC y el sensor 2 en FDS.
- Si cambia la asignación, se pasa otro mapa al constructor, por ejemplo `emg_sensors={0: "FDS", 1: "EDC"}`.

## Stream de Noraxon

MR4 publica las muestras en `GET http://<ip>:<puerto>/samples`. Por defecto la dirección es `127.0.0.1:9220`, la misma que usa el gateway. La respuesta tiene esta forma:

```json
{"channels": [{"index": 0, "sampleindex": 12000, "samples": [12.5, 13.1, ...]}, ...]}
```

- Cada sensor ocupa 10 canales consecutivos (`CHANNELS_PER_SENSOR`):
  - El canal relativo 0 es el EMG; los canales 1 a 9 son los ejes IMU, que se ignoran.
  - El sensor se obtiene con `sensorIndex, canal = divmod(index, 10)`.
- `sampleindex` es el índice de la primera muestra del fragmento según el reloj de MR4.
- Frecuencia: 2000 Hz. Unidades: µV (`"uV"`). Si cambia la medición activa en MR4, hay que actualizar `EMG_FREQUENCY_HZ`.

## Uso

### Desde la interfaz

[slave_ctrl_interface.py](slave_ctrl_interface.py) acepta la dirección del PC donde corre MR4 como argumentos opcionales. Así se puede grabar desde la Raspberry Pi aunque Noraxon esté en otro equipo:

```bash
python3 slave_ctrl_interface.py  # by default uses  127.0.0.1:9220
python3 slave_ctrl_interface.py --noraxon-ip 192.168.1.50         # puerto 9220
python3 slave_ctrl_interface.py --noraxon-ip 192.168.1.50 --noraxon-port 9221
```

Botones de la interfaz:

| Botón | Acción |
| --- | --- |
| **Start EMG recording** | Llama a `start()`: crea la sesión y arranca el hilo de grabación. |
| **Finish EMG recording** | Llama a `stop()` en un hilo aparte (`NoraxonStop`) y guarda el NDJSON. "Start" se vuelve a habilitar cuando termina. |
| **Ingesta cloud** | Sube a Supabase los NDJSON terminados (ver [Subida a la nube](#subida-a-la-nube)). |

Si se cierra la ventana durante una grabación, `on_closing` llama a `stop()` y guarda lo registrado hasta ese momento.

### Desde código

```python
from noraxon_register import NoraxonRegister

register = NoraxonRegister("192.168.1.50", 9220)  # status_callback=print por defecto
register.start("P1_C3")          # no bloquea; devuelve el sessionId
...
path = register.stop()           # Path del .ndjson, o None si no llegaron datos
```

### Parámetros del constructor

| Parámetro | Por defecto | Descripción |
| --- | --- | --- |
| `ip` | `"127.0.0.1"` | IP del PC con Noraxon MR4. |
| `port` | `9220` | Puerto del stream HTTP de MR4. |
| `status_callback` | `print` | Función que recibe los mensajes de estado. La interfaz pasa `update_gui_status`, que los encola para el hilo de Tkinter. |
| `output_dir` | `control/ndjson/` | Carpeta de salida. |
| `emg_sensors` | `{0: "EDC", 1: "FDS"}` | Mapa `sensorIndex → location`. |
| `side` | `"RT"` | Lado del cuerpo (`"RT"` o `"LT"`). |

## Hilos

La grabación corre en un hilo propio (`NoraxonRegister`, daemon), separado de los demás hilos de la interfaz:

| Hilo | Qué hace |
| --- | --- |
| `MainThread` | Bucle de Tkinter y `process_gui_queue` |
| `background_worker` | Configuración de la ODrive y servidor BLE (`rx_handler`) |
| `watchdog_task` | Detiene los motores si no llegan mensajes BLE |
| **`NoraxonRegister`** | Peticiones HTTP a MR4, parseo y escritura del NDJSON |
| `NoraxonStop` | Espera a que termine el hilo de grabación y cierra el archivo |
| `CloudIngest` | Subida a Supabase |

- **`start()`** solo crea el archivo y lanza el hilo; vuelve enseguida.
- **`stop()`** activa un `Event` y espera al hilo con `join()`.
  - La espera puede durar hasta `HTTP_TIMEOUT` (2 s) si hay una petición en curso; por eso la interfaz lo llama desde `NoraxonStop`.
  - Un `Lock` interno impide que dos llamadas simultáneas (por ejemplo, el botón y el cierre de la ventana) cierren el archivo dos veces. Solo la primera devuelve la ruta; las demás devuelven `None`.
- **Mensajes de estado:** el hilo de grabación nunca toca widgets de Tkinter. Solo llama a `status_callback`, que en la interfaz escribe en una `queue.Queue`.
- **Bucle de lectura:**
  - Hace una petición cada `POLL_INTERVAL` (20 ms).
  - Si Noraxon no responde, avisa una sola vez y reintenta cada `ERROR_RETRY_INTERVAL` (0,5 s). Cuando vuelve a responder, también lo indica.
  - Vuelca el archivo a disco cada `FLUSH_INTERVAL` (1 s).

## Ciclo de vida del archivo

```
start()  →  ndjson/<sessionId>.ndjson.part    (se escribe mientras se graba)
stop()   →  ndjson/<sessionId>.ndjson         (renombrado al terminar)
         →  (se borra si no llegó ningún dato)
ingesta  →  ndjson/uploaded/<sessionId>.ndjson
```

- `sessionId` tiene el formato `yyyy-MM-dd_HH-mm-ss-fff_<nombre>`, con la hora de inicio en UTC, igual que en el gateway. Ejemplo: `2026-12-03_10-34-55-406_exoglove`.
- La extensión `.part` indica que la sesión sigue abierta. La ingesta solo recoge archivos `*.ndjson`, así que nunca sube una sesión a medias.
- El archivo se escribe a medida que llegan los datos, de modo que la memoria no crece aunque la grabación dure mucho a 2 kHz.
- La carpeta `control/ndjson/` está en `.gitignore`: contiene datos de salud de participantes y no debe subirse al repositorio.

## Formato NDJSON (`emg_raw_batch` v3)

Cada línea es un objeto JSON independiente. Contiene como máximo 4000 muestras (`MAX_EMG_SAMPLES_PER_RECORD`) de un solo sensor. Los campos van en el mismo orden que en `NoraxonSessionRecorder`:

| Campo | Tipo | Descripción |
| --- | --- | --- |
| `schemaVersion` | int | Siempre `3`. |
| `recordType` | string | Siempre `"emg_raw_batch"`. |
| `sessionId` | string | Identificador de la sesión. |
| `sensorIndex` | int | Índice del sensor en MR4 (base 0). |
| `physicalSensorId` | int | `sensorIndex + 1`. |
| `side` | string | `"RT"` o `"LT"`. |
| `location` | string | `"EDC"` o `"FDS"`. |
| `firstSourceSampleIndex` | int | Índice MR4 de la primera muestra. |
| `lastSourceSampleIndex` | int | Índice MR4 de la última muestra. |
| `firstSampleTimeUs` | int | Tiempo de la primera muestra en µs: `índice × 10⁶ / frecuencia`, redondeado alejándose de cero. |
| `lastSampleTimeUs` | int | Tiempo de la última muestra en µs (mismo cálculo). |
| `receiptTimestampUnixUs` | int | Hora Unix (µs) en que la Raspberry Pi recibió el fragmento. Sirve para alinear la EMG con las consignas del exoesqueleto. |
| `sampleFrequencyHz` | float | `2000.0`. |
| `sampleCount` | int | Número de muestras del registro. |
| `units` | string | `"uV"`. |
| `calibration` | null | Siempre `null`: esta clase no calcula la MVC. |
| `samples` | float[] | Muestras EMG en bruto. |

Ejemplo (muestras recortadas):

```json
{"schemaVersion":3,"recordType":"emg_raw_batch","sessionId":"2026-12-03_10-34-55-406_P1_C3","sensorIndex":0,"physicalSensorId":1,"side":"RT","location":"EDC","firstSourceSampleIndex":0,"lastSourceSampleIndex":39,"firstSampleTimeUs":0,"lastSampleTimeUs":19500,"receiptTimestampUnixUs":1796294095411690,"sampleFrequencyHz":2000.0,"sampleCount":40,"units":"uV","calibration":null,"samples":[12.5,13.1,...]}
```

**Muestras repetidas.** MR4 puede devolver fragmentos que se solapan con otros ya recibidos. Para cada sensor se guarda el último índice escrito y se descartan las muestras con índice menor o igual. Así, dentro de una sesión, los índices de cada sensor son consecutivos y sin duplicados.

## Errores

| Situación | Comportamiento |
| --- | --- |
| Noraxon no responde, devuelve un error HTTP o un JSON inválido | Avisa por `status_callback` y reintenta hasta que se pulse "Finish". |
| Falla la escritura en disco (`OSError`) | El hilo se detiene y lo avisa. `stop()` cierra y conserva lo que ya se escribió. |
| `start()` con una grabación en curso | Lanza `RuntimeError`; la interfaz lo muestra en la barra de estado. |
| Sesión sin datos EMG | Se borra el `.part` y `stop()` devuelve `None`. |

## Subida a la nube

[supabase_trigger.py](supabase_trigger.py) contiene `SupabaseIngest`, que se encarga de subir los NDJSON ya terminados. Su relación con `NoraxonRegister` es solo a través de la carpeta `ndjson/`:

- Lee `SUPABASE_URL`, `SUPABASE_ANON_KEY` y `SUPABASE_EMG_TABLE` (por defecto `emg_raw_batch`) de variables de entorno.
- Envía las filas en lotes de 50 por PostgREST, con los nombres de campo pasados a snake_case.
- Solo acepta la clave anon o la publishable. Inserta sin sobrescribir ni leer filas (`ON CONFLICT DO NOTHING`), así que el rol `anon` solo necesita permiso de `INSERT`.
- Al terminar cada archivo lo mueve a `ndjson/uploaded/`.

El SQL necesario en la base de datos (restricción única, permisos y política RLS) está en el docstring de la clase.

## Limitaciones

- `calibration` va siempre a `null`: las ventanas MVC no se calculan aquí.
- Solo se usa HTTP sin cifrar, como en el gateway. Conviene que la Raspberry Pi y el PC de MR4 estén en una red de laboratorio de confianza.
- Si cambia la frecuencia de muestreo en MR4, hay que actualizar `EMG_FREQUENCY_HZ`, porque de ella dependen los tiempos en µs.
- `receiptTimestampUnixUs` es la hora de llegada a la Raspberry Pi, no la de adquisición. Para sincronizar con precisión, usar `firstSampleTimeUs` junto con una marca o trigger común (sección 10 del protocolo).

## Tests

La carpeta [tests/](tests/) contiene 98 tests de pytest que no necesitan el Noraxon real: `conftest.py` levanta un servidor HTTP local que imita el stream de MR4.

Las dependencias de los tests están en [tests/requirements.txt](tests/requirements.txt) (`requests` y `pytest`), separadas del `requirements.txt` del proyecto, para no tener que instalar los paquetes de ODrive, BLE y GPIO para ejecutarlos.

```bash
conda activate exoglove
pip install -r control/tests/requirements.txt
python -m pytest control/tests        # desde la raíz del repositorio
```

Si ROS está cargado en la terminal, su `PYTHONPATH` hace que pytest cargue un plugin de ROS que falla al importarse. En ese caso, ejecutar con `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest control/tests`.

| Archivo | Qué comprueba |
| --- | --- |
| `test_noraxon_processing.py` | Sin red ni hilos: reloj de muestras y redondeo, nombres de archivo, constructor, filtrado de canales, descarte de solapes, división en registros de 4000 muestras, plantilla `emg_raw_batch` v3 y validación de respuestas mal formadas. |
| `test_noraxon_recording.py` | Contra el Noraxon simulado: sesión completa, volcado a disco durante la grabación, hilo propio, `start()` sin bloqueo, `stop()` acotado aunque Noraxon no responda, llamadas simultáneas a `start()`/`stop()`, caídas y recuperación de la conexión, respuestas corruptas, disco lleno y no sobrescribir sesiones existentes. |

### Integración continua

El workflow [test noraxon recorder](../.github/workflows/test-noraxon-recorder.yml) ejecuta los tests en GitHub Actions. Se lanza solo con los pull requests hacia `main` que modifiquen `control/noraxon_register.py`, `control/tests/` o el propio workflow. Se vuelve a ejecutar con cada nuevo commit en la rama del pull request.

| Job | Qué hace |
| --- | --- |
| `build` | Crea un entorno virtual con Python 3.10 a partir de `control/tests/requirements.txt`, comprueba que las dependencias son compatibles (`pip check`), compila e importa `noraxon_register.py` y sube el entorno como artifact. |
| `test` | Se ejecuta solo si `build` termina bien. Restaura ese mismo entorno, ejecuta pytest y publica el informe `noraxon-test-report` (JUnit XML), que se conserva 14 días. |
