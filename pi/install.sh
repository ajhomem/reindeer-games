#!/bin/bash
# One-time setup on the Raspberry Pi. Run from this folder:  bash install.sh
# - installs python3-serial
# - runs controller.py as a service that starts at boot and restarts if it stops
# - opens the dashboard full screen on the touchscreen when the desktop starts
# - stops the screen from blanking
set -e
DIR="$(cd "$(dirname "$0")" && pwd)"
USER_NAME="$(id -un)"

echo "== Installing python3-serial and Chromium"
sudo apt-get update -qq
sudo apt-get install -y python3-serial curl chromium || sudo apt-get install -y python3-serial curl chromium-browser

echo "== Giving $USER_NAME access to USB serial ports"
sudo usermod -aG dialout "$USER_NAME"

echo "== Installing the controller service"
sudo tee /etc/systemd/system/reindeer-controller.service >/dev/null <<UNIT
[Unit]
Description=Reindeer light controller (ESP32 bridge + touch dashboard)
After=network.target

[Service]
User=$USER_NAME
WorkingDirectory=$DIR
ExecStart=/usr/bin/python3 $DIR/controller.py
Restart=always
RestartSec=3

[Install]
WantedBy=multi-user.target
UNIT
sudo systemctl daemon-reload
sudo systemctl enable --now reindeer-controller.service

echo "== Opening the dashboard full screen at login"
chmod +x "$DIR/kiosk.sh"
mkdir -p "$HOME/.config/autostart"
cat > "$HOME/.config/autostart/reindeer-kiosk.desktop" <<DESK
[Desktop Entry]
Type=Application
Name=Reindeer Lights
Exec=$DIR/kiosk.sh
X-GNOME-Autostart-enabled=true
DESK

echo "== Keeping the screen on"
if command -v raspi-config >/dev/null; then sudo raspi-config nonint do_blanking 1 || true; fi

echo
echo "Done. Reboot to start everything:  sudo reboot"
echo "Dashboard: http://localhost:8080 on the Pi, or http://$(hostname).local:8080 from a phone."
