#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# Despliegue atómico en la Raspberry Pi
#   /opt/<app>/releases/<sha>/   una carpeta por versión
#   /opt/<app>/current  ->       symlink a la versión activa (cambio atómico)
#   /opt/<app>/shared/           datos persistentes (.env, BD, logs...)
# Si el servicio no arranca o el health check falla, vuelve a la versión anterior.
#
# Uso: deploy.sh <directorio_fuente>
# Variables: APP_NAME, APP_ROOT, SERVICE, RELEASE_ID, KEEP_RELEASES,
#            HEALTH_URL, HEALTH_TIMEOUT, STABILIZE_SECONDS
# ---------------------------------------------------------------------------
set -Eeuo pipefail

APP_NAME="${APP_NAME:-exoglove}"
APP_ROOT="${APP_ROOT:-/opt/${APP_NAME}}"
SERVICE="${SERVICE:-${APP_NAME}.service}"
RELEASE_ID="${RELEASE_ID:-$(date +%Y%m%d%H%M%S)}"
KEEP_RELEASES="${KEEP_RELEASES:-5}"
HEALTH_URL="${HEALTH_URL:-}"
HEALTH_TIMEOUT="${HEALTH_TIMEOUT:-30}"
STABILIZE_SECONDS="${STABILIZE_SECONDS:-5}"
SOURCE_DIR="${1:-$PWD}"

RELEASES="$APP_ROOT/releases"
CURRENT="$APP_ROOT/current"

log() { printf '[deploy] %s\n' "$*"; }

switch_to() {   # cambio atómico del symlink (rename(2) es atómico)
  ln -sfn "$1" "$CURRENT.tmp"
  mv -Tf "$CURRENT.tmp" "$CURRENT"
}

restart_service() {
  if [[ -n "${SKIP_SYSTEMD:-}" ]]; then return 0; fi   # solo para pruebas locales
  sudo -n systemctl restart "$SERVICE"
}

check_health() {
  if [[ -n "$HEALTH_URL" ]]; then
    for ((i = 0; i < HEALTH_TIMEOUT; i++)); do
      curl -fsS -o /dev/null --max-time 2 "$HEALTH_URL" && return 0
      sleep 1
    done
    return 1
  fi
  if [[ -n "${SKIP_SYSTEMD:-}" ]]; then return 0; fi
  sleep "$STABILIZE_SECONDS"          # deja tiempo a que un crash al arrancar se manifieste
  systemctl is-active --quiet "$SERVICE"
}

mkdir -p "$RELEASES" "$APP_ROOT/shared"
PREVIOUS=""
if [[ -L "$CURRENT" ]]; then PREVIOUS="$(readlink -f "$CURRENT")"; fi

NEW="$RELEASES/$RELEASE_ID"
# Re-despliegue del mismo commit: no tocar la carpeta que está en uso
if [[ -e "$NEW" ]]; then NEW="$RELEASES/${RELEASE_ID}-$(date +%s)"; fi

log "Release nueva: $NEW (anterior: ${PREVIOUS:-ninguna})"
rsync -a --exclude '.git' --exclude '.github' "$SOURCE_DIR"/ "$NEW"/
ln -sfn "$APP_ROOT/shared" "$NEW/shared"

# Hook opcional de build en la Pi (venv + pip, dotnet publish, npm ci, cmake...)
if [[ -f "$NEW/deploy/build.sh" ]]; then
  log "Ejecutando deploy/build.sh"
  (cd "$NEW" && bash deploy/build.sh)
fi

switch_to "$NEW"
log "Reiniciando $SERVICE"
if restart_service && check_health; then
  log "OK: $SERVICE sano con $(basename "$NEW")"
else
  log "ERROR: el servicio no está sano. Rollback."
  if [[ -n "$PREVIOUS" && -d "$PREVIOUS" ]]; then
    switch_to "$PREVIOUS"
    restart_service || true
    log "Restaurada $(basename "$PREVIOUS")"
  fi
  mv "$NEW" "$NEW.failed" 2>/dev/null || true
  exit 1
fi

# Limpieza: conservar las KEEP_RELEASES más recientes (nunca la activa)
ACTIVE="$(readlink -f "$CURRENT")"
mapfile -t OLD < <(find "$RELEASES" -mindepth 1 -maxdepth 1 -type d -printf '%T@ %p\n' \
  | sort -rn | tail -n +"$((KEEP_RELEASES + 1))" | cut -d' ' -f2-)
for d in "${OLD[@]}"; do
  [[ "$(readlink -f "$d")" == "$ACTIVE" ]] || rm -rf "$d"
done
