# Despliegue continuo a Raspberry Pi 5 con GitHub Actions

PR fusionado en `main` → tests en la nube → despliegue en la Pi. Funciona en cualquier red WiFi
con salida a Internet: la Pi no necesita IP pública ni puertos abiertos.

```
.github/
  workflows/
    deploy-rpi.yml             # A (recomendada): runner self-hosted en la Pi
    deploy-rpi-tailscale.yml   # B: build en la nube + SSH por Tailscale (varias Pis)
  dependabot.yml               # mantiene al día las versiones de las actions
deploy/
  deploy.sh                    # despliegue atómico + health check + rollback
  setup-pi.sh                  # preparación de la Pi (una vez)
  exoglove.service             # plantilla systemd: arranca la interfaz web frontend/app.py
  build.sh                     # build en la Pi: venv con requirements.txt + sesiones EMG persistentes
```

## Qué se ejecuta en la Pi

El servicio `exoglove.service` lanza la interfaz web `frontend/app.py` **sin pantalla**
(con `WorkingDirectory=/opt/exoglove/current/control`, porque lee `odrive_config.json` con ruta relativa).
Escucha en `http://localhost:8000` de la Pi y se usa desde el portátil con un túnel SSH
(ver [frontend/GUIA_SSH.md](../frontend/GUIA_SSH.md)):

```bash
ssh -N -L 8000:localhost:8000 <usuario>@rpi5-exoglove.local   # y abrir http://localhost:8000
```

Se ejecuta como el usuario indicado en `setup-pi.sh` (necesita GPIO para el relé, Bluetooth y USB para el
ODrive). El despliegue comprueba `GET /health` (`HEALTH_URL` en `deploy-rpi.yml`) y hace rollback si no responde.

> El servicio ocupa el ODrive, el Bluetooth y los GPIO: mientras está activo no se puede lanzar a la vez
> otra instancia (`frontend/app.py` a mano o la ventana Tkinter). Para usar la ventana Tkinter:
> `sudo systemctl stop exoglove.service` y, al terminar, `sudo systemctl start exoglove.service`.

- **Dependencias**: `build.sh` crea un venv en `/opt/exoglove/shared/venvs/<hash de requirements.txt>`
  (con `--system-site-packages` para usar `python3-tk`, `python3-dbus`, `python3-gi` y `python3-lgpio` de apt).
  Solo se reinstala cuando cambia `requirements.txt`; cada release enlaza el suyo en `.venv`.
- **Sesiones EMG**: `control/ndjson` es un enlace a `/opt/exoglove/shared/ndjson`, así no se pierden
  las grabaciones al desplegar una versión nueva.
- **Configuración** en `/opt/exoglove/shared/.env` (fuera del repo):
  ```bash
  SUPABASE_URL=https://xxxx.supabase.co
  SUPABASE_ANON_KEY=...
  EXOGLOVE_ARGS=--noraxon-ip 192.168.1.50 --noraxon-port 9220
  ```
- **Reinicio seguro**: al desplegar, systemd manda SIGTERM y la app ejecuta el apagado seguro (motores a IDLE, sesión EMG guardada, relé apagado).
- Logs: `journalctl -u exoglove -f`

### Pis instaladas con la versión anterior (interfaz Tkinter)

`deploy.sh` no reescribe la unidad systemd, así que en una Pi preparada antes de este cambio hay que
reinstalarla una vez (desde la carpeta del repo, sustituyendo `<usuario>`):

```bash
sed -e "s/@APP_USER@/<usuario>/g" deploy/exoglove.service | sudo tee /etc/systemd/system/exoglove.service
sudo systemctl daemon-reload
sudo systemctl reenable exoglove.service   # pasa de graphical.target a multi-user.target
sudo systemctl restart exoglove.service
curl http://localhost:8000/health
```

Usa **solo una** de las dos variantes (borra el otro workflow), o tendrás dos despliegues por merge.

## Variante A: runner en la Pi (recomendada para 1–3 dispositivos)

1. En GitHub: *Settings → Actions → Runners → New self-hosted runner* → Linux / ARM64 → copia el token.
2. En la Pi (Raspberry Pi OS **64 bits**), con el repo clonado o copiando la carpeta `deploy/`:
   ```bash
   sudo bash deploy/setup-pi.sh TU_USUARIO/TU_REPO TOKEN exoglove [usuario_escritorio]
   ```
   Esto instala los paquetes del sistema, crea el usuario `gha-runner`, `/opt/exoglove`, una regla sudo que
   **solo** permite `systemctl restart exoglove.service`, da al usuario del escritorio (por defecto quien
   ejecuta `sudo`) acceso a GPIO/Bluetooth/USB del ODrive, instala `exoglove.service`, registra el runner
   con la etiqueta `rpi5` y lo instala como servicio.
3. Reinicia la Pi una vez (para que se apliquen los grupos del usuario del escritorio).
4. Protege `main`: *Settings → Branches → Require a pull request before merging*.
5. *Settings → Environments → production*: limita "Deployment branches" a `main`
   (y opcionalmente añade "Required reviewers" para aprobar cada despliegue).

## Variante B: Tailscale (para escalar a una flota)

1. En cada Pi: `curl -fsSL https://tailscale.com/install.sh | sh` y
   `sudo tailscale up --ssh --advertise-tags=tag:rpi`. Ejecuta también `setup-pi.sh` (puedes saltarte el
   registro del runner) para tener el usuario `gha-runner`, `/opt/exoglove` y la regla sudo.
2. En la consola de Tailscale: crea los tags y una credencial de identidad federada (OIDC) para GitHub
   con scope `auth_keys` y tag `tag:ci`. Guarda su Client ID y Audience como secrets
   `TS_OIDC_CLIENT_ID` y `TS_AUDIENCE`.
3. Política del tailnet (ACL), mínimo necesario:
   ```jsonc
   "tagOwners": { "tag:ci": ["autogroup:admin"], "tag:rpi": ["autogroup:admin"] },
   "grants": [ { "src": ["tag:ci"], "dst": ["tag:rpi"], "ip": ["22"] } ],
   "ssh": [ { "action": "accept", "src": ["tag:ci"], "dst": ["tag:rpi"], "users": ["gha-runner"] } ]
   ```
4. Añade los nombres de las Pis a `matrix.host`.

## Seguridad (importante con runners self-hosted)

- El runner ejecuta el código del repo en tu Pi. Si el repo es **público**, no uses
  `runs-on: self-hosted` en workflows que se disparen con `pull_request` (un fork podría ejecutar código en tu Pi).
  Este workflow solo corre en `push` a `main`, que es seguro si `main` está protegida.
- El runner corre como `gha-runner`, sin sudo general.
- Secretos de la app en `/opt/exoglove/shared/.env` (fuera del repo); cada release lo ve en `./shared/.env`.

## Rollback manual

```bash
ls /opt/exoglove/releases
ln -sfn /opt/exoglove/releases/<sha_anterior> /opt/exoglove/current && sudo systemctl restart exoglove
```
