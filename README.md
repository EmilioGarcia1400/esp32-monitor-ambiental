# esp32-monitor-ambiental
Lee temperatura y presión con un BMP280 (I2C) cada 3 s y guarda cada muestra en una MicroSD (SPI) en formato CSV.
## Hardware
ESP32, sensor BMP280 (dirección 0x76), módulo MicroSD.

## Características
- Descarta lecturas imposibles y saltos bruscos
- Reintenta el sensor tras 3 fallos seguidos
- Reintenta la SD tras errores de escritura
- Abre y cierra el archivo en cada muestra para no perder datos

## Resultado de la prueba larga
- Duración: [3] h
- Filas registradas: [3600]
- Reinicios: [180]
- Rango de temperatura: [13]–[15] °C
- Diferencia máxima contra un termómetro: [1] °C

## Problemas que resolví
- El pin CS de la SD no coincidía con el cableado (error 0x108)
- El sensor resultó ser BMP280 (ID 0x58), sin humedad

## Cómo compilar
ESP-IDF v5.5.6: `idf.py build flash monitor`
