#!/usr/bin/env python3
"""
Diagnostico rapido del nRF905 en la Raspberry Pi.
No transmite nada. Solo prueba el SPI y lee los pines DR, AM y CD.

Uso:  python3 diagnostico_spi.py
"""
import os
import sys
import time

# Mismos pines que nrf905_enlace.py (BCM). Cambialos si tu cableado es otro.
PIN_TRX_CE, PIN_TX_EN, PIN_PWR_UP = 25, 24, 23
PIN_DR, PIN_AM, PIN_CD = 17, 27, 22

CONFIG = [0x5F, 0x03, 0x44, 0x20, 0x20, 0xE7, 0xE7, 0xE7, 0xE7, 0xD8]
DEFAULT = [0x6C, 0x00, 0x44, 0x20, 0x20, 0xE7, 0xE7, 0xE7, 0xE7, 0xE7]


def hexs(lst):
    return " ".join("{:02X}".format(b) for b in lst)


print("=== 1. Puerto SPI ===")
if not os.path.exists("/dev/spidev0.0"):
    sys.exit("NO existe /dev/spidev0.0 -> habilita SPI: sudo raspi-config nonint do_spi 0 y reinicia")
print("OK: /dev/spidev0.0 existe")

import spidev
import RPi.GPIO as GPIO

GPIO.setwarnings(False)
GPIO.setmode(GPIO.BCM)
GPIO.setup([PIN_TRX_CE, PIN_TX_EN], GPIO.OUT, initial=GPIO.LOW)   # standby, sin RF
GPIO.setup(PIN_PWR_UP, GPIO.OUT, initial=GPIO.HIGH)
GPIO.setup([PIN_DR, PIN_AM, PIN_CD], GPIO.IN)
time.sleep(0.01)

spi = spidev.SpiDev()
spi.open(0, 0)
spi.max_speed_hz = 250000          # lento a proposito, para tolerar cables largos
spi.mode = 0

print("\n=== 2. Lectura del registro (5 veces, sin escribir nada) ===")
lecturas = []
for i in range(5):
    r = spi.xfer2([0x10] + [0] * 10)
    lecturas.append(r[1:])
    print("  lectura {}: STATUS={:02X} | {}".format(i + 1, r[0], hexs(r[1:])))
    time.sleep(0.05)

print("\n=== 3. Escribir la configuracion y leerla de regreso ===")
spi.xfer2([0x00] + CONFIG)
time.sleep(0.01)
leido = spi.xfer2([0x10] + [0] * 10)[1:]
print("  escrito: " + hexs(CONFIG))
print("  leido:   " + hexs(leido))

print("\n=== 4. Pines de salida del nRF905 (10 muestras, deben ser 0 en standby) ===")
for i in range(10):
    print("  DR={} AM={} CD={}".format(GPIO.input(PIN_DR), GPIO.input(PIN_AM), GPIO.input(PIN_CD)))
    time.sleep(0.05)

print("\n=== DIAGNOSTICO ===")
todas_iguales = all(l == lecturas[0] for l in lecturas)
if leido == CONFIG:
    print("SPI OK: el chip responde y guarda la configuracion.")
    print("Si el programa principal sigue fallando, revisa que no haya otro programa")
    print("usando el nRF905 al mismo tiempo (paso 'procesos' de la guia).")
elif all(b == 0x00 for b in leido):
    print("Todo 00: MISO no recibe nada. Revisa el cable MISO (J2-9 -> pin 21),")
    print("el 3.3 V en J2-1 y el GND. Tambien puede ser que el chip no tenga alimentacion.")
elif all(b == 0xFF for b in leido):
    print("Todo FF: MISO esta en alto todo el tiempo. Revisa CSN (J2-14 -> pin 24)")
    print("y que el chip tenga 3.3 V. Si CSN no baja, el chip nunca contesta.")
elif leido == DEFAULT or lecturas[0] == DEFAULT:
    print("Lee los valores de fabrica pero NO guarda lo escrito: la lectura funciona,")
    print("la escritura no. Revisa MOSI (J2-12 -> pin 19). Tambien pasa si el chip")
    print("se reinicia (alimentacion inestable o falso contacto en 3.3 V / GND).")
elif not todas_iguales:
    print("Las lecturas cambian cada vez: falso contacto o ruido.")
    print("Revisa SCK (J2-11 -> pin 23) y todos los jumpers; usa cables cortos.")
else:
    print("Respuesta inesperada. Copia toda esta salida y enviala para revisarla.")

if any(GPIO.input(p) for p in (PIN_DR, PIN_AM)):
    print("\nAVISO: DR o AM estan en 1 en standby. Si el SPI tambien falla, el programa")
    print("principal cree que llegan paquetes y lee basura. Revisa esos cables.")

spi.close()
GPIO.output(PIN_PWR_UP, 0)
GPIO.cleanup()
