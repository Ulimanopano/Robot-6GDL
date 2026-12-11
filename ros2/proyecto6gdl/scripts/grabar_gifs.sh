#!/usr/bin/env bash
# Graba los GIF del README en una pantalla virtual (Xvfb), sin necesitar monitor.
# Requiere: xvfb, ffmpeg y el paquete compilado y "source"-eado.
#
#   scripts/grabar_gifs.sh  rviz_joints | moveit_demo  [carpeta_de_salida]
#
# Los videos temporales se escriben en /tmp y se borran; solo queda el GIF.
set -euo pipefail
MODO="${1:?uso: $0 rviz_joints|moveit_demo [carpeta_de_salida]}"
OUT="${2:-$PWD}"
DISP=":99"
TMP="$(mktemp -d)"
PKG_DIR="$(ros2 pkg prefix proyecto6gdl)"
RVIZ="$(ros2 pkg prefix proyecto6gdl)/share/proyecto6gdl/rviz/recording.rviz"
SCRIPTS="$(ros2 pkg prefix proyecto6gdl)/lib/proyecto6gdl"
cleanup() { kill ${LP:-} ${XP:-} 2>/dev/null || true; wait 2>/dev/null || true; rm -rf "$TMP"; }
trap cleanup EXIT

Xvfb "$DISP" -screen 0 1280x720x24 >/dev/null 2>&1 & XP=$!
sleep 2
export DISPLAY="$DISP" LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=xcb

case "$MODO" in
  rviz_joints)
    ros2 launch proyecto6gdl display.launch.py use_gui:=false use_jsp:=false rviz_config:="$RVIZ" >/dev/null 2>&1 & LP=$!
    sleep 12; ACCION=("$SCRIPTS/gif_joint_sweep.py" 2.0) ;;
  moveit_demo)
    ros2 launch proyecto6gdl demo.launch.py rviz_config:="$RVIZ" >/dev/null 2>&1 & LP=$!
    sleep 20; ACCION=("$SCRIPTS/gif_moveit_demo.py") ;;
  *) echo "modo desconocido: $MODO"; exit 1 ;;
esac

# Arranca el script de movimiento y, cuando ya hay mensajes (el brazo ya aparece), empieza a grabar
python3 "${ACCION[@]}" & AP=$!
sleep 1
ffmpeg -loglevel error -y -f x11grab -draw_mouse 0 -framerate 15 -video_size 1280x720 -i "$DISP" -c:v libx264 -preset ultrafast -qp 0 "$TMP/raw.mkv" & FP=$!
wait $AP
sleep 1; kill -INT $FP; wait $FP 2>/dev/null || true

# Recorta menus/barras de RViz, escala a 800 px y convierte con paleta propia
FILTRO="crop=900:622:190:65,fps=15,scale=800:-1:flags=lanczos"
ffmpeg -loglevel error -y -i "$TMP/raw.mkv" -vf "$FILTRO,palettegen=stats_mode=diff" "$TMP/pal.png"
ffmpeg -loglevel error -y -i "$TMP/raw.mkv" -i "$TMP/pal.png" -lavfi "$FILTRO [x]; [x][1:v] paletteuse=dither=bayer:bayer_scale=5" "$OUT/$MODO.gif"
ls -la "$OUT/$MODO.gif"
