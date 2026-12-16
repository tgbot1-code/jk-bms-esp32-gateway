# КОНТЕКСТ ПРОШИВКИ (JK-BMS-ESP32-GATEWAY)

## 1. АРХИТЕКТУРА И СТЕК
- **Платформа:** ESP32 (`esp32dev`), Arduino Framework (PlatformIO).
- **Ключевые библиотеки:** `NimBLE-Arduino` (легкий BLE-стек), `WiFiManager` (Captive Portal `JK-BMS-Setup`), `ArduinoJson`.
- **CI/CD и дистрибуция:** GitHub Actions автоматически собирает единый бинарник `firmware.bin` (через `esptool.py merge_bin`) и публикует веб-установщик `ESP Web Tools` на GitHub Pages (ветка `gh-pages`).

## 2. ЛОГИКА РАБОТЫ
1. При старте плата сканирует эфир 5 секунд, находит все JK BMS (сервис `0xFFE0` / префикс `C8:47:8C`) и запоминает устройство с лучшим RSSI.
2. Если Wi-Fi не настроен, поднимает точку доступа `JK-BMS-Setup` с выпадающим списком найденных BMS, полем кода привязки (`JK-XXXX-XX`) и URL сервера.
3. Каждые 2.5 сек опрашивает BMS (`0x96`), автоматически определяет смещение протокола (`JK02_32S` vs `JK02_24S`) и раз в 5 сек отправляет JSON на `<API_URL>/api/v1/telemetry`.
4. Удержание `GPIO 0 (BOOT)` > 5 секунд сбрасывает NVS и Wi-Fi настройки.
