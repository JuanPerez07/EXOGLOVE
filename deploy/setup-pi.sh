#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# Preparación (una sola vez) de la Raspberry Pi 5 como runner self-hosted
#
#   sudo bash setup-pi.sh <owner/repo> <REGISTRATION_TOKEN> [nombre_app] [usuario_escritorio]
#
# usuario_escritorio: usuario que ejecuta la app (servicio web exoglove.service; necesita GPIO, Bluetooth y USB)
# (por defecto, el usuario que lanza sudo).
#
# El token sale de: GitHub > repo > Settings > Actions > Runners >
# New self-hosted runner (caduca en 1 hora; solo sirve para registrar).
# ---------------------------------------------------------------------------
set -Eeuo pipefail

REPO="${1:?Uso: sudo bash setup-pi.sh <owner/repo> <TOKEN> [app] [usuario_escritorio]}"
TOKEN="${2:?Falta el token de registro}"
APP_NAME="${3:-exoglove}"
APP_USER="${4:-${SUDO_USER:-pi}}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUNNER_USER="gha-runner"
RUNNER_DIR="/home/${RUNNER_USER}/actions-runner"
APP_ROOT="/opt/${APP_NAME}"

[[ $EUID -eq 0 ]] || { echo "Ejecuta con sudo"; exit 1; }
[[ "$(uname -m)" == "aarch64" ]] || echo "Aviso: no es aarch64 (¿Raspberry Pi OS de 32 bits?)"
id "$APP_USER" &>/dev/null || { echo "No existe el usuario de escritorio '$APP_USER'"; exit 1; }

echo "==> Paquetes"
apt-get update -y
apt-get install -y curl jq rsync tar git \
  python3-venv python3-pip python3-tk python3-dbus python3-gi python3-lgpio \
  libglib2.0-dev libdbus-1-dev

echo "==> Usuario sin privilegios para el runner"
id "$RUNNER_USER" &>/dev/null || useradd --create-home --shell /bin/bash "$RUNNER_USER"

echo "==> Carpeta de la app"
mkdir -p "$APP_ROOT/releases" "$APP_ROOT/shared"
chown -R "$RUNNER_USER:$RUNNER_USER" "$APP_ROOT"
# Las sesiones EMG las escribe la app (usuario del escritorio), no el runner
mkdir -p "$APP_ROOT/shared/ndjson"
chown -R "$APP_USER:$APP_USER" "$APP_ROOT/shared/ndjson"

echo "==> Permisos de hardware para $APP_USER (GPIO del relé, Bluetooth, USB del ODrive)"
for g in gpio bluetooth plugdev; do
  if getent group "$g" &>/dev/null; then usermod -aG "$g" "$APP_USER"; fi
done
cat > /etc/udev/rules.d/91-odrive.rules <<'RULES'
SUBSYSTEM=="usb", ATTR{idVendor}=="1209", ATTR{idProduct}=="0d[0-9][0-9]", MODE="0666"
RULES
udevadm control --reload-rules && udevadm trigger

echo "==> sudo limitado: solo reiniciar el servicio de la app"
cat > "/etc/sudoers.d/${RUNNER_USER}-${APP_NAME}" <<EOF
${RUNNER_USER} ALL=(root) NOPASSWD: /usr/bin/systemctl restart ${APP_NAME}.service
EOF
chmod 440 "/etc/sudoers.d/${RUNNER_USER}-${APP_NAME}"
visudo -cf "/etc/sudoers.d/${RUNNER_USER}-${APP_NAME}"

echo "==> Descargando la última versión del runner (linux-arm64)"
TAG="$(curl -fsSL https://api.github.com/repos/actions/runner/releases/latest | jq -r .tag_name)"
VER="${TAG#v}"
mkdir -p "$RUNNER_DIR"
curl -fsSL -o /tmp/runner.tgz \
  "https://github.com/actions/runner/releases/download/${TAG}/actions-runner-linux-arm64-${VER}.tar.gz"
tar -xzf /tmp/runner.tgz -C "$RUNNER_DIR"
rm -f /tmp/runner.tgz
chown -R "$RUNNER_USER:$RUNNER_USER" "$RUNNER_DIR"
"$RUNNER_DIR/bin/installdependencies.sh"

echo "==> Registrando runner (etiqueta rpi5)"
sudo -u "$RUNNER_USER" bash -c "cd '$RUNNER_DIR' && ./config.sh \
  --url 'https://github.com/${REPO}' \
  --token '${TOKEN}' \
  --name '$(hostname)' \
  --labels rpi5 \
  --work _work \
  --unattended --replace"

echo "==> Instalando como servicio systemd (arranca solo al encender la Pi)"
cd "$RUNNER_DIR"
./svc.sh install "$RUNNER_USER"
./svc.sh start

echo "==> Unidad systemd de la app (se ejecuta como $APP_USER)"
sed -e "s#/opt/exoglove/#/opt/${APP_NAME}/#g" -e "s/@APP_USER@/${APP_USER}/g" \
  "$SCRIPT_DIR/exoglove.service" > "/etc/systemd/system/${APP_NAME}.service"
systemctl daemon-reload
systemctl enable "${APP_NAME}.service"

echo
echo "Listo. Comprueba en GitHub > Settings > Actions > Runners que '$(hostname)' aparece como Idle."
