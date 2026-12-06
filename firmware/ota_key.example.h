// Copy this file to ota_key.h in BOTH firmware/reindeer_node and firmware/reindeer_bridge,
// replace the text below with your own secret, and put exactly the same text (one line,
// no quotes) in ota_key.txt next to controller.py on the Pi.
// ota_key.h and ota_key.txt are in .gitignore: never commit them.
// Without a key, anyone in radio range running this firmware could push an update.
#define RD_OTA_KEY "change-me-to-a-long-random-secret"
