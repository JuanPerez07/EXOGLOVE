# Guía: interfaz web de supervisión por SSH

Cómo arrancar la interfaz web del Exoglove en la Raspberry Pi (sin monitor) y verla en el navegador del portátil (Ubuntu) a través de la conexión SSH.

```
 Portátil (Ubuntu)                         Raspberry Pi 5
 ┌──────────────────────┐   túnel SSH     ┌───────────────────────────────┐
 │ navegador            │ ─────────────▶  │ frontend/app.py (127.0.0.1:8000)│
 │ http://localhost:8000│  puerto 8000    │   └─ ODrive (USB), BLE, relé    │
 └──────────────────────┘                 └───────────────────────────────┘
```

La interfaz solo escucha dentro de la Pi (`127.0.0.1`). El túnel SSH lleva el puerto 8000 de la Pi al portátil, así que nadie más de la red puede mover los motores.

En los comandos, sustituye `<usuario>` por el usuario con el que entras por SSH en la Pi. La app se ejecuta con ese usuario.

---

## 1. Preparación (solo la primera vez, en la Pi)

1. Entrar en la Pi:
   ```bash
   ssh <usuario>@rpi5-exoglove.local
   ```
2. Instalar las librerías del sistema:
   ```bash
   sudo apt-get install -y python3-tk libglib2.0-dev libdbus-1-dev python3-lgpio
   ```
3. Clonar el repositorio (o actualizarlo con `git pull`) y crear el entorno virtual:
   ```bash
   cd ~
   git clone <url-del-repositorio> EXOGLOVE
   cd EXOGLOVE
   python3 -m venv --system-site-packages exoglove
   source exoglove/bin/activate
   pip install -r requirements.txt
   ```
   `--system-site-packages` es obligatorio: los módulos `lgpio`, `dbus`, `gi` y `tkinter` se instalan con `apt` (paso 2) y un entorno sin esa opción no los ve. Sin `lgpio`, `gpiozero` no puede usar los GPIO de la Pi 5 y aparece `WARNING: RELAY not avalaible`.
4. Comprobar que el usuario puede usar el hardware: el ODrive por USB, el Bluetooth y los GPIO del relé. Si alguno falla al arrancar (ver [Problemas frecuentes](#6-problemas-frecuentes)), añadir el usuario a los grupos correspondientes y volver a entrar por SSH:
   ```bash
   sudo usermod -aG gpio,bluetooth,dialout <usuario>
   ```

> **Si la Pi usa el despliegue automático** (`exoglove.service`), la interfaz web ya está en marcha desde que se enciende la Pi: no hace falta arrancarla, solo abrir el túnel desde el portátil y entrar en **http://localhost:8000**:
> ```bash
> ssh -N -L 8000:localhost:8000 <usuario>@rpi5-exoglove.local
> ```
> En ese caso **no** lances `frontend/app.py` a mano (secciones 2 y 3): el servicio ya ocupa el ODrive, el Bluetooth y los GPIO del relé. Gestión del servicio en la Pi:
> ```bash
> systemctl status exoglove.service          # estado
> journalctl -u exoglove -f                  # mensajes de la app
> sudo systemctl restart exoglove.service    # reiniciar (apagado seguro + nueva calibración)
> sudo systemctl stop exoglove.service       # parar, p. ej. para usar la ventana Tkinter
> ```
> Las opciones de arranque (sección 4) se ponen en `/opt/exoglove/shared/.env` (`EXOGLOVE_ARGS=--noraxon-ip 192.168.1.50`) y se aplican al reiniciar el servicio. El código está en `/opt/exoglove/current` con su entorno en `/opt/exoglove/current/.venv`.

---

## 2. Uso diario: opción rápida (un solo comando)

Solo si la app **no** corre como servicio (ver la nota de la sección 1). Desde una terminal del **portátil**, este comando abre el túnel y arranca la interfaz a la vez:

```bash
ssh -t -L 8000:localhost:8000 <usuario>@rpi5-exoglove.local \
  'cd ~/EXOGLOVE && source exoglove/bin/activate && python frontend/app.py'
```

Deja la terminal abierta y entra en **http://localhost:8000** con el navegador del portátil.

Para terminar, pulsa `Ctrl+C` en esa terminal. Se ejecuta el apagado seguro (motores en IDLE, sesión EMG guardada, relé apagado) y se cierra el túnel.

Para pasar opciones a la app (ver [sección 4](#4-opciones-de-arranque)), añádelas al final del comando entre las comillas, por ejemplo `python frontend/app.py --noraxon-ip 192.168.1.50`.

---

## 3. Uso diario: paso a paso (dos terminales)

Útil si quieres ver los mensajes de la app en una terminal y tener el túnel en otra.

**Terminal 1: arrancar la interfaz en la Pi**
```bash
ssh <usuario>@rpi5-exoglove.local
cd ~/EXOGLOVE
source exoglove/bin/activate
python frontend/app.py
```
Al arrancar muestra el comando exacto del túnel para tu usuario y tu Pi:
```
Exoglove web interface on http://localhost:8000 (this machine only).
From your laptop: ssh -L 8000:localhost:8000 <usuario>@rpi5-exoglove.local
and open http://localhost:8000
```

**Terminal 2: abrir el túnel desde el portátil**
```bash
ssh -N -L 8000:localhost:8000 <usuario>@rpi5-exoglove.local
```
(`-N` solo abre el túnel, sin abrir una consola. La terminal se queda "parada": es lo normal.)

**Navegador del portátil:** http://localhost:8000

**Para terminar:** `Ctrl+C` en la terminal 1 (apagado seguro) y `Ctrl+C` en la terminal 2 (cierra el túnel).

### Atajo opcional: túnel automático en `~/.ssh/config`

En el portátil, añade a `~/.ssh/config`:
```
Host exoglove
    HostName rpi5-exoglove.local
    User <usuario>
    LocalForward 8000 localhost:8000
```
A partir de entonces, con `ssh exoglove` entras en la Pi y abres el túnel a la vez.

---

## 4. Opciones de arranque

```bash
python frontend/app.py [--noraxon-ip IP] [--noraxon-port PUERTO] [--port PUERTO] [--host DIRECCIÓN]
```

| Opción | Por defecto | Para qué |
|---|---|---|
| `--noraxon-ip` | la de `noraxon_register.py` | IP del PC con Noraxon MR4 (grabación EMG) |
| `--noraxon-port` | la de `noraxon_register.py` | Puerto del stream de Noraxon |
| `--port` | `8000` | Puerto de la interfaz en la Pi. Si lo cambias, cambia también el del túnel (`-L 9000:localhost:9000`) |
| `--host` | `127.0.0.1` | `0.0.0.0` la abre a toda la red en `http://rpi5-exoglove.local:8000`, sin túnel. **La interfaz no tiene contraseña y mueve los motores**: úsalo solo en una red de confianza |

---

## 5. Qué se ve en la interfaz

La página sigue el estilo de un panel HMI/SCADA: fondo gris neutro, color solo para estados y alarmas, y zonas fijas. En pantallas anchas hay tres columnas; por debajo de 1100 px el log pasa abajo, y en móvil todo queda en una columna.

- **Barra de título**: identificación del puesto, indicador **Pi link OK / Pi link lost** (si el navegador llega a la Pi; con *lost* los botones se desactivan hasta que vuelva la conexión) y reloj local.
- **STATUS** (banda superior): último mensaje de estado.
- **System** (columna izquierda): pilotos de conexión con el ODrive (rojo intermitente si se ha perdido), secuencia (calibrando / rearmando), último comando recibido y su origen (BLE o interfaz) y asignación rol → motor. Debajo, los botones:
  - **Re-arm ODrive**: tras quitar el USB o cortar la alimentación del ODrive, apaga el relé 3 s, lo vuelve a encender, espera a la placa y repite la calibración completa con la asignación actual. Pide confirmación y está desactivado mientras se calibra.
  - **Swap motors (M0 ⇄ M1)**: intercambia qué motor ejecuta cada rol. Para los dos motores y repite la calibración completa (unos 32 s por motor). Está desactivado mientras se calibra. La calibración de cada motor (`motor`/`encoder` del JSON) se queda en su salida; solo se mueve el control (`controller`).
- **Acquisition** (columna izquierda): grupo **Noraxon EMG register** con su piloto de grabación y los botones iniciar/finalizar, y grupo **Cloud** con *Ingesta cloud* de las sesiones guardadas.
- **Motors** (centro): un faceplate por rol (Wrist / Hand) con el motor que lo ejecuta (M0 o M1), su piloto (amarillo: inicializando/calibrando, verde: OK, rojo intermitente: error o `DISCONNECTED`), la lectura del setpoint con barra y el slider:
  - muñeca: velocidad, 0–20 rev/s;
  - mano: posición, 0–5 rev.
- **Comandos manuales**: en cada faceplate, los botones del mando físico (`PRN`/`SUP` para la muñeca y `OPN`/`CLS` para la mano). **Mantenlos pulsados** para mover el motor con el setpoint del slider y suéltalos para pararlo. *STOP (0000)*, en la cabecera de *Motors*, para los dos. Solo están activos con el motor del rol calibrado. Si el mando físico envía un comando, el mando tiene prioridad.
- **Event log** (columna derecha): últimos 50 mensajes de estado con su hora, el más reciente arriba. Los errores y desconexiones se marcan en rojo y las calibraciones/rearmes en curso en ámbar.

Al arrancar, la app busca el ODrive y calibra los dos motores (unos 64 s). Durante ese tiempo los indicadores están en amarillo y el botón de intercambio desactivado.

---

## 6. Problemas frecuentes

| Síntoma | Causa probable y solución |
|---|---|
| El navegador no carga `localhost:8000` | El túnel no está abierto o la app no está en marcha. Revisa las dos terminales (o `systemctl status exoglove.service` si corre como servicio). Comprueba en la Pi: `curl http://localhost:8000/health` |
| `bind [127.0.0.1]:8000: Address already in use` (en el portátil) | Ya hay algo usando el puerto 8000 en el portátil (otro túnel abierto). Ciérralo o usa otro puerto local: `ssh -L 8080:localhost:8000 …` y abre `http://localhost:8080` |
| `Address already in use` al arrancar la app (en la Pi) | Ya hay una instancia en marcha (normalmente `exoglove.service`). Usa esa (solo abre el túnel) o párala con `sudo systemctl stop exoglove.service`. No arranques otra en `--port 8001`: las dos pelearían por el ODrive y el relé |
| `channel 2: open failed: connect failed` en la terminal del túnel | El túnel funciona pero la app no está escuchando en la Pi: arráncala (o revisa si se cerró por un error) |
| `ssh: Could not resolve hostname rpi5-exoglove.local` | El portátil no resuelve el nombre mDNS. Usa la IP de la Pi (`hostname -I` en la Pi) o instala `avahi-daemon` en el portátil |
| Estado `Error ODrive: …` | El ODrive no está conectado por USB, no tiene alimentación (relé) o el usuario no tiene permisos USB. Revisa el cable y los grupos del paso 1.4 y pulsa **Re-arm ODrive** (o reinicia la app) |
| `WARNING: RELAY not avalaible` | La línea anterior del event log (`Relay error: …`) da la causa. `GPIO busy`: otra instancia ya usa los pines (normalmente `exoglove.service`; no lances `app.py` a mano a la vez, ver también `Address already in use`). `no gpiochip for the 40-pin header (found: …)`: no se encontró el chip de los pines por su etiqueta (`pinctrl-rp1` en la Pi 5, ver `gpiodetect`); si aparece `<Permission denied>`, añade el usuario al grupo `gpio` y vuelve a entrar; si la etiqueta es otra, fija el chip con `EXOGLOVE_GPIOCHIP=<n>` (en el servicio, en `/opt/exoglove/shared/.env`). `lgpio not available`: instala `python3-lgpio` con apt y crea el entorno con `--system-site-packages` (paso 1.3). `cannot open /dev/gpiochipN with lgpio`: revisa permisos y que ese chip sea el de `gpiodetect`. `cannot load lgpio (LG_WD=…)` con `.lgd-nfy`: lgpio no pudo crear su fichero de notificaciones; la app usa `/tmp/exoglove-lgpio-<uid>`, así que revisa que `/tmp` admita escritura o fija otra carpeta con `LG_WD=<carpeta>`. La alimentación del ODrive puede estar apagada |
| El relé no se activa o el botón no responde con el servicio como **única** instancia | Revisa el cableado: relé en **GPIO4** (pin físico 7) y botón en **GPIO17** (pin físico 11) contra GND. El botón estaba antes en GPIO3, que es SCL del bus I2C (activo por defecto) y bloqueaba el control del relé; si el montaje sigue usando el pin 5, muévelo al pin 11. Comprueba el estado de los pines con `pinctrl get 4,17` |
| `Error BLE: …` o `No Bluetooth adapter found` | Bluetooth apagado o sin permisos: `sudo systemctl status bluetooth` y grupo `bluetooth` |
| `ODrive disconnected (…): power cut for safety` y los dos roles en `DISCONNECTED` | Se perdió el ODrive (USB quitado o alimentación cortada). La app ya ha apagado el relé. Resuelve la causa (p. ej. vibración de un motor), deja el guante en posición segura y pulsa **Re-arm ODrive** |
| `Error re-arming ODrive: ODrive not found after 30 s` | La placa no volvió a aparecer en el USB: revisa el cable USB, la fuente y el relé, y repite el rearme |
| Un rol queda en rojo tras calibrar | Su motor no está cableado o la calibración falló. Si solo tienes un motor, usa **Swap motors** para que ese motor ejecute el otro rol |
| Un botón manual no mueve el motor | El rol no está calibrado (indicador no verde), o el mando físico está enviando un comando (tiene prioridad). Si el motor se para solo mientras mantienes el botón, la conexión con la Pi es lenta o se corta y salta el watchdog (0,75 s) |
| Al cerrar la terminal de golpe los motores siguen activos | Sin `-t` (opción rápida) o si se corta la conexión, la app puede no recibir `Ctrl+C`. Vuelve a entrar y para el proceso: `pkill -INT -f frontend/app.py` (hace el apagado seguro) |

---

## 7. Alternativa: ventana Tkinter por reenvío X11

Si prefieres la ventana de escritorio de siempre, Ubuntu ya trae servidor X. En la Pi hay que instalar `xauth` una vez (`sudo apt install -y xauth`):

```bash
ssh -Y <usuario>@rpi5-exoglove.local
echo $DISPLAY          # debe mostrar algo como localhost:10.0
cd ~/EXOGLOVE/control
source ../exoglove/bin/activate
python slave_ctrl_interface.py
```

Ofrece las mismas funciones que la web, pero va más lenta y depende más de la calidad de la conexión. **No arranques las dos interfaces a la vez**: las dos intentarían usar el mismo ODrive y el mismo relé. Si la Pi tiene `exoglove.service`, páralo antes (`sudo systemctl stop exoglove.service`) y vuelve a arrancarlo al terminar.
