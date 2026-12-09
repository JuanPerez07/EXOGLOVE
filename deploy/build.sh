#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# Build en la Pi, ejecutado por deploy.sh dentro de la carpeta de la release nueva.
#  - Entorno virtual compartido por hash de requirements.txt: solo se reinstala
#    cuando cambian las dependencias, y cada release apunta al suyo (el rollback
#    vuelve también a las dependencias anteriores).
#  - control/ndjson apunta a shared/ndjson para no perder las sesiones EMG
#    grabadas entre despliegues.
# ---------------------------------------------------------------------------
set -Eeuo pipefail

SHARED="$(readlink -f shared)"          # ruta real (/opt/exoglove/shared), no la de la release
PY="$(command -v python3)"
REQ_HASH="$( { cat requirements.txt; "$PY" --version; } | sha256sum | cut -c1-16)"
VENV="$SHARED/venvs/$REQ_HASH"

if [[ ! -f "$VENV/.complete" ]]; then
  echo "[build] Creando entorno virtual $VENV"
  rm -rf "$VENV"
  mkdir -p "$SHARED/venvs"
  # --system-site-packages: usa python3-tk, python3-dbus, python3-gi y python3-lgpio de apt
  "$PY" -m venv --system-site-packages "$VENV"
  "$VENV/bin/python" -m pip install --upgrade pip
  "$VENV/bin/python" -m pip install -r requirements.txt
  touch "$VENV/.complete"
else
  echo "[build] Reutilizando entorno virtual $VENV"
fi
ln -sfn "$VENV" .venv

# Sesiones EMG persistentes (NoraxonRegister guarda en control/ndjson)
mkdir -p "$SHARED/ndjson" 2>/dev/null || true
rm -rf control/ndjson
ln -sfn ../shared/ndjson control/ndjson
