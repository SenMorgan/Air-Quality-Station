# Hardware

## Wiring (Wemos D1 mini)
| Signal                       | GPIO | Pin |
|------------------------------|------|-----|
| BME680 SDA                   | 12   | D6  |
| BME680 SCL                   | 14   | D5  |
| IKEA VINDRIKTNING TX (REST)  | 13   | D7  |
| Not connected, reserved (*)  | 16   | D0  |
| Digital input 1 (optional)   | 5    | D1  |
| Digital input 2 (optional)   | 4    | D2  |

(*) D0 is driven as the unused TX pin of the software serial port for the IKEA VINDRIKTNING, do not connect anything to it.

## BME680 sensor
The BME680 is a low-power gas, pressure, humidity and temperature sensor. The sensor is based on a metal oxide (MOX) gas sensor and an integrated heater. The heater is used to heat up the MOX gas sensor and to desorb VOCs from the sensor surface.

## BSEC library
>*From BSEC Software Library:*<br><br>
Bosch Sensortec Environmental Cluster (BSEC) Software<br><br>
The BSEC fusion library has been conceptualized to provide a higher-level signal processing and fusion for the BME680. The library receives compensated sensor values from the sensor API. It processes the BME680 signals to provide the requested sensor outputs.<br>
Key features:<br>
>- Precise calculation of ambient air temperature outside the device<br>
>- Precise calculation of ambient relative humidity outside the device
>- Precise calculation of pressure outside the device
>- Precise calculation of air quality (IAQ) level outside the device
