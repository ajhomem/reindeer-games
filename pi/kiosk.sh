#!/bin/bash
# Opens the dashboard full screen. Started at login by install.sh.
URL="http://localhost:8080/?kiosk=1"
for i in $(seq 1 60); do curl -s -o /dev/null "$URL" && break; sleep 1; done
BROWSER=$(command -v chromium-browser || command -v chromium)
exec "$BROWSER" --kiosk --noerrdialogs --disable-infobars --no-first-run \
  --password-store=basic --disable-pinch --overscroll-history-navigation=0 \
  --disable-features=Translate --check-for-update-interval=31536000 "$URL"
