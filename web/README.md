# Device web UI

Vite source for the on-device LittleFS pages. Production output is copied into `RX_FSK/data/`.

## Develop against a board

```bash
cd web
npm install
VITE_DEVICE=http://192.168.4.1 npm run dev
```

Open the printed local URL. API/JSON and control endpoints are proxied to the device.
The map (`livemap.html` / `src/livemap.js`) and the standalone pages
(`login.html` / `upd.html` / `files.html` / `edit.html`) are served from the repo so edits show
without `uploadfs`. Flash the filesystem before testing those same files on-device.

## Build into LittleFS

```bash
cd web
npm run build
```

Writes all HTML pages, `app.js`, `app.css` and `livemap.js`, minified, into `RX_FSK/data/`.
Do not edit them there, the next build overwrites them. Then flash the filesystem (`pio run -t uploadfs`).

`app.css` contains `src/style.css` and `src/livemap.css` and is used by all pages. Pages reference
`app.*` and `livemap.js` as `<name>.<hash>.js|css`; the firmware maps that to the stable file name
and lets browsers cache it for a year. Leaflet is loaded from a CDN.

When a web file is removed for good, add its name to `REMOVED_FILES` in
`scripts/makefsupdate.py`: OTA then deletes it on the device.
