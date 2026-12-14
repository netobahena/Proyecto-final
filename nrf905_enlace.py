#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
============================================================================
nRF905 - Proyecto final Sistemas de Comunicacion Analogica (UAA)
Banda: 915 MHz | Raspberry Pi 3 B | Python 3 (spidev + RPi.GPIO)
============================================================================
Que hace:
  - Configura el nRF905 por SPI escribiendo directamente su registro de
    configuracion (datasheet, tablas 13, 15 y 16) y lo lee de regreso.
  - Enlace bidireccional ShockBurst con numero de secuencia:
      t      envia un mensaje conocido; el otro nodo verifica el contenido
             y responde con un ACK (cambio de sentido automatico).
      b100   envia una rafaga de 100 paquetes numerados; el receptor
             calcula PLR = (NTX - NRX) / NTX * 100 %.
  - Registra cada paquete recibido en pantalla y en un archivo CSV.
  - Modo de portadora continua para observar el espectro con un SDR.

Compatible con el programa nrf905_simple.py del companero:
  - misma configuracion de radio (915 MHz, cristal 16 MHz, CRC 16, 32 bytes)
  - misma direccion E7E7E7E7 para transmitir y recibir
  - todos los paquetes viajan como TEXTO legible, asi su programa los
    muestra tal cual y este programa entiende sus mensajes "hola N".

Uso:
  1. Habilita SPI:  sudo raspi-config  -> Interface Options -> SPI -> Yes
  2. Ejecuta:       python3 nrf905_enlace.py
  3. Cambia NODE_ID a 1 en un nodo y a 2 en el otro.

No transmitas sin antena o carga de 50 ohm conectada en el SMA.
============================================================================
"""

import sys
import time
import threading
import datetime
import re

import spidev
import RPi.GPIO as GPIO

# ---------------------- CONFIGURA AQUI ----------------------
NODE_ID = 1            # 1 en un nodo, 2 en el otro

# Pines en numeracion BCM (entre parentesis, el pin fisico del header)
# OJO: el programa del companero usa PWR_UP=25, TRX_CE=24, TX_EN=23.
# Estos valores deben coincidir con COMO ESTA CABLEADA TU Raspberry,
# no con la de el. Si tu cableado sigue el suyo, intercambia los numeros.
# SPI0: MOSI = GPIO10 (19), MISO = GPIO9 (21), SCLK = GPIO11 (23), CE0 = GPIO8 (24) -> CSN
PIN_TRX_CE = 25        # pin 22
PIN_TX_EN  = 24        # pin 18
PIN_PWR_UP = 23        # pin 16
PIN_DR     = 17        # pin 11
PIN_AM     = 27        # pin 13
PIN_CD     = 22        # pin 15
# ------------------------------------------------------------

# Instrucciones SPI (datasheet, tabla 13)
W_CONFIG     = 0x00
R_CONFIG     = 0x10
W_TX_PAYLOAD = 0x20
W_TX_ADDRESS = 0x22
R_RX_PAYLOAD = 0x24

# f = (422.4 + CH_NO/10) * (1 + HFREQ_PLL) MHz
# CH_NO = 351, HFREQ_PLL = 1 -> (422.4 + 35.1) * 2 = 915.0 MHz
CH_NO     = 351
HFREQ_PLL = 1

# Byte 9 (tabla 16): CRC_MODE=1 (16 bits) | CRC_EN=1 | XOF=011 (cristal 16 MHz)
#                    | UP_CLK_EN=0 | UP_CLK_FREQ=00  ->  1101 1000 = 0xD8
# OJO: el valor por defecto (0xE7) supone un cristal de 20 MHz.
CFG_BYTE9 = 0xD8

PAYLOAD_LEN = 32
TEXT_LEN    = 26

# Direccion comun E7E7E7E7 (la del companero, y el valor de fabrica del nRF905).
# Los dos nodos escuchan y transmiten en la misma direccion.
MI_ADDR   = [0xE7, 0xE7, 0xE7, 0xE7]
OTRO_ADDR = [0xE7, 0xE7, 0xE7, 0xE7]

MSG_CONOCIDO = "Hola desde nRF905"
TEXTO_MAX = PAYLOAD_LEN              # el comando w puede usar los 32 bytes

# Formato de texto de los paquetes de este programa
PATRON = re.compile(r"^([MAB]),(\d+),(\d+)(?:/(\d+))?(?:,(.*))?$")
PATRON_HOLA = re.compile(r"^hola (\d+)$")
DBM = [-10, -2, 6, 10]
XOF_MHZ = [4, 8, 12, 16, 20]


class NRF905:
    """Manejo de bajo nivel del nRF905."""

    def __init__(self):
        GPIO.setwarnings(False)
        GPIO.setmode(GPIO.BCM)
        for p in (PIN_TRX_CE, PIN_TX_EN, PIN_PWR_UP):
            GPIO.setup(p, GPIO.OUT, initial=GPIO.LOW)
        for p in (PIN_DR, PIN_AM, PIN_CD):
            GPIO.setup(p, GPIO.IN, pull_up_down=GPIO.PUD_DOWN)   # si un cable se suelta, lee 0

        self.spi = spidev.SpiDev()
        self.spi.open(0, 0)              # bus SPI0, CE0 (GPIO8) como CSN
        self.spi.max_speed_hz = 1000000  # 1 MHz (el nRF905 acepta hasta 10 MHz)
        self.spi.mode = 0                # CPOL=0, CPHA=0

        self.lock = threading.RLock()
        self.pa = 0                      # 0:-10 dBm ... 3:+10 dBm
        self.portadora = False

        GPIO.output(PIN_PWR_UP, 1)       # power down -> standby
        time.sleep(0.005)                # maximo 3 ms (tabla 21)

    # ---------------- SPI ----------------
    def cmd(self, instruccion, datos=None, n=0):
        """Envia una instruccion; regresa (STATUS, bytes leidos)."""
        tx = [instruccion] + (list(datos) if datos is not None else [0x00] * n)
        rx = self.spi.xfer2(tx)          # CSN se mantiene en bajo toda la trama
        return rx[0], rx[1:]

    def status(self):
        st, _ = self.cmd(R_CONFIG, n=0)
        return st

    # ---------------- Modos (tabla 11) ----------------
    def standby(self):
        GPIO.output(PIN_TRX_CE, 0)

    def modo_rx(self):
        GPIO.output(PIN_TX_EN, 0)
        GPIO.output(PIN_TRX_CE, 1)

    # ---------------- Configuracion ----------------
    def escribir_config(self):
        cfg = [0] * 10
        cfg[0] = CH_NO & 0xFF                              # CH_NO[7:0]
        cfg[1] = ((0 << 5)                                 # AUTO_RETRAN = 0
                  | (0 << 4)                               # RX_RED_PWR = 0
                  | ((self.pa & 0x03) << 2)                # PA_PWR
                  | (HFREQ_PLL << 1)                       # HFREQ_PLL
                  | ((CH_NO >> 8) & 0x01))                 # CH_NO[8]
        cfg[2] = 0x44                                      # TX_AFW = RX_AFW = 4 bytes
        cfg[3] = PAYLOAD_LEN                               # RX_PW = 32
        cfg[4] = PAYLOAD_LEN                               # TX_PW = 32
        cfg[5:9] = MI_ADDR                                 # RX_ADDRESS
        cfg[9] = CFG_BYTE9
        self.standby()
        self.cmd(W_CONFIG, cfg)

    def leer_config(self):
        self.standby()
        _, cfg = self.cmd(R_CONFIG, n=10)
        return cfg

    # ---------------- Paquetes ----------------
    def enviar(self, payload):
        """Envia un paquete ShockBurst. True si DR subio (TX completa)."""
        self.standby()
        GPIO.output(PIN_TX_EN, 1)
        self.cmd(W_TX_ADDRESS, OTRO_ADDR)
        self.cmd(W_TX_PAYLOAD, payload)

        GPIO.output(PIN_TRX_CE, 1)       # pulso minimo de 10 us (figura 9)
        time.sleep(0.00002)
        GPIO.output(PIN_TRX_CE, 0)       # un solo paquete; luego pasa a standby

        t0 = time.monotonic()
        ok = False
        while time.monotonic() - t0 < 0.05:
            if self.dr_listo():
                ok = True
                break
        self.modo_rx()
        time.sleep(0.0007)               # cambio TX -> RX (tabla 21)
        return ok

    # DR y AM se leen del registro STATUS por SPI (bit 5 = DR, bit 7 = AM).
    # Asi no dependemos de los cables de DR y AM, que pueden quedar al aire.
    def dr_listo(self):
        return bool(self.status() & 0x20)

    def hay_paquete(self):
        # Paquete valido: DR y AM en alto (direccion y CRC correctos)
        st = self.status()
        return bool(st & 0x20) and bool(st & 0x80)

    def leer_payload(self):
        self.standby()                   # se lee en standby (datasheet 10.3)
        _, datos = self.cmd(R_RX_PAYLOAD, n=PAYLOAD_LEN)
        self.modo_rx()
        return bytes(datos)

    def portadora_on(self, payload):
        # Datasheet 8.4: TRX_CE en alto sostenido y AUTO_RETRAN = 0
        self.standby()
        GPIO.output(PIN_TX_EN, 1)
        self.cmd(W_TX_ADDRESS, OTRO_ADDR)
        self.cmd(W_TX_PAYLOAD, payload)
        GPIO.output(PIN_TRX_CE, 1)
        self.portadora = True

    def portadora_off(self):
        self.standby()
        self.modo_rx()
        self.portadora = False

    def cerrar(self):
        self.standby()
        GPIO.output(PIN_PWR_UP, 0)
        self.spi.close()
        GPIO.cleanup()


# ============================================================================
# Formato de los paquetes: TEXTO ASCII rellenado con ceros hasta 32 bytes.
#   Mensaje conocido:  "M,<nodo>,<seq>,Hola desde nRF905"   ej. M,1,00005,Hola desde nRF905
#   ACK:               "A,<nodo>,<seq>"                      ej. A,2,00005
#   Rafaga:            "B,<nodo>,<seq>/<total>"              ej. B,1,00007/00100
#   Texto libre (w):   lo que escribas, igual que "hola N" del companero
# ============================================================================
def a_payload(texto):
    datos = list(texto.encode("ascii", "replace"))[:PAYLOAD_LEN]
    return datos + [0] * (PAYLOAD_LEN - len(datos))


def armar_paquete(tipo, seq, total=0):
    if tipo == "M":
        t = "M,{},{:05d},{}".format(NODE_ID, seq, MSG_CONOCIDO)
    elif tipo == "A":
        t = "A,{},{:05d}".format(NODE_ID, seq)
    else:
        t = "B,{},{:05d}/{:05d}".format(NODE_ID, seq, total)
    return a_payload(t)


def armar_paquete_texto(texto):
    return a_payload(texto)


def desarmar_paquete(buf):
    texto = bytes(buf).rstrip(b"\x00").decode("ascii", "replace")
    m = PATRON.match(texto)
    if not m:
        return {"tipo": "T", "texto": texto}          # texto libre (ej. "hola 5")
    tipo, origen, seq, total, resto = m.groups()
    return {
        "tipo": tipo,
        "origen": int(origen),
        "seq": int(seq),
        "total": int(total) if total else 0,
        "contenido_ok": (resto == MSG_CONOCIDO) if tipo == "M" else True,
        "texto": texto,
    }


class Enlace:
    """Logica del enlace: recepcion en segundo plano, comandos y estadisticas."""

    def __init__(self, radio):
        self.radio = radio
        self.tx_seq = 0
        self.rx_total = 0
        self.rx_mal = 0
        self.rafaga_activa = False
        self.rafaga_total = 0
        self.rafaga_rx = 0
        self.rafaga_ultimo = -1
        self.ultimo_rx = time.monotonic()
        self.detener = threading.Event()

        # Modo monitor (solo escucha): no responde ACK y reporta actividad en el canal
        self.monitor = False
        self.cd_anterior = 0
        self.cd_inicio = 0.0
        self.cd_eventos = 0
        self.monitor_paquetes = 0

        # Seguimiento de la secuencia "hola N" del programa del companero
        self.hola_inicio = None
        self.hola_ultimo = -1
        self.hola_rx = 0

        nombre = "registro_nodo{}_{}.csv".format(
            NODE_ID, datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
        self.log = open(nombre, "w", buffering=1)
        self.log.write("fecha_hora,tipo,origen,seq,total,contenido\n")
        print("Registro de paquetes en:", nombre)

    # ---------------- Recepcion ----------------
    def hilo_rx(self):
        while not self.detener.is_set():
            with self.radio.lock:
                if self.monitor and not self.radio.portadora:
                    self.vigilar_portadora()
                if not self.radio.portadora and self.radio.hay_paquete():
                    self.procesar(self.radio.leer_payload())
                if self.rafaga_activa and time.monotonic() - self.ultimo_rx > 2.0:
                    self.reportar_rafaga()
            time.sleep(0.001)

    def vigilar_portadora(self):
        """CD = 1 cuando hay cualquier senal en el canal, sea o no para este nodo."""
        cd = GPIO.input(PIN_CD)
        ahora = time.monotonic()
        if cd and not self.cd_anterior:
            self.cd_inicio = ahora
        elif not cd and self.cd_anterior:
            self.cd_eventos += 1
            dur = (ahora - self.cd_inicio) * 1000
            marca = datetime.datetime.now().isoformat(timespec="milliseconds")
            print("CD,{},senal en el canal durante {:.1f} ms".format(marca, dur))
            self.log.write("{},CD,,,,senal {:.1f} ms\n".format(marca, dur))
        self.cd_anterior = cd

    def procesar(self, buf):
        if not any(buf):
            return                       # buffer vacio: no era un paquete real
        p = desarmar_paquete(buf)
        self.rx_total += 1
        if self.monitor:
            self.monitor_paquetes += 1
        self.ultimo_rx = time.monotonic()

        if p["tipo"] == "T":
            # Texto libre (comando w o el "hola N" del companero): no se responde
            texto = p["texto"]
            ahora = datetime.datetime.now().isoformat(timespec="milliseconds")
            print("MENSAJE: {}".format(texto))
            self.log.write('{},T,,,,"{}"\n'.format(ahora, texto.replace('"', "'")))
            m = PATRON_HOLA.match(texto)
            if m:
                self.contar_hola(int(m.group(1)))
            return

        if not p["contenido_ok"]:
            self.rx_mal += 1

        ahora = datetime.datetime.now().isoformat(timespec="milliseconds")
        linea = "{},{},{},{},{},{}".format(
            ahora, p["tipo"], p["origen"], p["seq"], p["total"],
            "OK" if p["contenido_ok"] else "ERROR")
        print("RX," + linea)
        self.log.write(linea + "\n")

        if p["tipo"] == "M" and not self.monitor:
            # Cambio de sentido: respondo con ACK y el mismo numero de secuencia
            time.sleep(0.005)
            ok = self.radio.enviar(armar_paquete("A", p["seq"]))
            print("TX ACK seq={} {}".format(p["seq"], "enviado" if ok else "FALLO"))
        elif p["tipo"] == "B":
            if (not self.rafaga_activa or p["total"] != self.rafaga_total
                    or p["seq"] <= self.rafaga_ultimo):
                self.rafaga_activa = True
                self.rafaga_total = p["total"]
                self.rafaga_rx = 0
            self.rafaga_rx += 1
            self.rafaga_ultimo = p["seq"]
            if p["seq"] == p["total"] - 1:
                self.reportar_rafaga()

    def contar_hola(self, n):
        """PLR de la secuencia "hola 1, hola 2, ..." que envia el companero."""
        if self.hola_inicio is None or n <= self.hola_ultimo:
            self.hola_inicio, self.hola_rx = n, 0      # empezo una secuencia nueva
        self.hola_rx += 1
        self.hola_ultimo = n
        esperados = n - self.hola_inicio + 1
        perdidos = esperados - self.hola_rx
        print("  (secuencia 'hola': {} de {} recibidos, perdidos {}, PLR = {:.1f} %)".format(
            self.hola_rx, esperados, perdidos, perdidos * 100.0 / esperados))

    def reportar_rafaga(self):
        ntx, nrx = self.rafaga_total, self.rafaga_rx
        plr = (ntx - nrx) * 100.0 / ntx if ntx else 0.0
        print("------ Resultado de la rafaga ------")
        print("  NTX (enviados)  =", ntx)
        print("  NRX (recibidos) =", nrx)
        print("  PLR = {:.2f} %".format(plr))
        print("------------------------------------")
        self.log.write("# rafaga,NTX={},NRX={},PLR={:.2f}\n".format(ntx, nrx, plr))
        self.rafaga_activa = False

    # ---------------- Comandos ----------------
    def cmd_config(self):
        with self.radio.lock:
            cfg = self.radio.leer_config()
            if not self.radio.portadora:
                self.radio.modo_rx()
        print("Registro de configuracion:", " ".join("{:02X}".format(b) for b in cfg))
        ch = cfg[0] | ((cfg[1] & 0x01) << 8)
        hf = (cfg[1] >> 1) & 1
        pa = (cfg[1] >> 2) & 3
        xof = (cfg[9] >> 3) & 7
        f = (422.4 + ch / 10.0) * (1 + hf)
        print("  CH_NO = {}  HFREQ_PLL = {}  ->  f = {:.1f} MHz".format(ch, hf, f))
        print("  PA_PWR = {} ({} dBm)".format(pa, DBM[pa]))
        print("  Cristal (XOF) = {} MHz".format(XOF_MHZ[xof] if xof <= 4 else "?"))
        print("  Mi direccion RX =", "".join("{:02X}".format(b) for b in cfg[5:9]))
        ok = (cfg[0] == (CH_NO & 0xFF) and cfg[2] == 0x44
              and cfg[9] == CFG_BYTE9 and list(cfg[5:9]) == MI_ADDR)
        print("  SPI OK: lo leido coincide con lo escrito." if ok else
              "  ERROR SPI: lo leido NO coincide. Revisa cableado, SPI habilitado y 3.3 V.")
        return ok

    def cmd_estado(self):
        with self.radio.lock:
            st = self.radio.status()
            dr, am, cd = (GPIO.input(PIN_DR), GPIO.input(PIN_AM), GPIO.input(PIN_CD))
        print("STATUS = 0x{:02X}  (AM={}, DR={})".format(st, (st >> 7) & 1, (st >> 5) & 1))
        print("Pines: DR={} AM={} CD={}".format(dr, am, cd))
        if dr != (st >> 5) & 1 or am != (st >> 7) & 1:
            print("  AVISO: los pines no coinciden con el STATUS del chip.")
            print("  Revisa los cables DR (J2-10 -> pin 11) y AM (J2-7 -> pin 13).")
        print("Modo:", "PORTADORA CONTINUA" if self.radio.portadora else "RX (escuchando)")

    def cmd_transmitir(self):
        with self.radio.lock:            # bloqueo para que el hilo RX no tome el ACK
            seq = self.tx_seq
            self.tx_seq = (self.tx_seq + 1) & 0xFFFF
            ok = self.radio.enviar(armar_paquete("M", seq))
            print("TX mensaje seq={} {}".format(seq, "enviado (DR=1)" if ok else "FALLO (DR no subio)"))
            if not ok:
                return
            t0 = time.monotonic()
            while time.monotonic() - t0 < 0.3:
                if self.radio.hay_paquete():
                    p = desarmar_paquete(self.radio.leer_payload())
                    if p["tipo"] == "A" and p["seq"] == seq:
                        print("ACK recibido seq={} en {:.1f} ms".format(
                            seq, (time.monotonic() - t0) * 1000))
                        return
            print("Sin ACK (el otro nodo no respondio)")

    def cmd_escribir(self, texto):
        if not texto:
            print("Uso: w <texto>, por ejemplo: w Hola equipo")
            return
        if len(texto) > TEXTO_MAX:
            print("Aviso: solo caben {} caracteres; se envia: {}".format(TEXTO_MAX, texto[:TEXTO_MAX]))
        with self.radio.lock:
            ok = self.radio.enviar(armar_paquete_texto(texto))
        print("TX texto {} (sin esperar respuesta)".format(
            "transmitido" if ok else "FALLO (DR no subio)"))

    def cmd_rafaga(self, n):
        if n <= 0:
            print("Uso: bN, por ejemplo b100")
            return
        print("Enviando rafaga de {} paquetes a {} dBm...".format(n, DBM[self.radio.pa]))
        fallos = 0
        for i in range(n):
            with self.radio.lock:
                if not self.radio.enviar(armar_paquete("B", i, n)):
                    fallos += 1
            time.sleep(0.015)
        print("Rafaga terminada. NTX = {}  (fallos locales de TX: {})".format(n, fallos))

    def cmd_potencia(self, p):
        if p not in (0, 1, 2, 3):
            print("Uso: p0, p1, p2 o p3")
            return
        with self.radio.lock:
            self.radio.pa = p
            self.radio.escribir_config()
            if not self.radio.portadora:
                self.radio.modo_rx()
        print("Potencia configurada: {} dBm".format(DBM[p]))

    def cmd_portadora(self):
        with self.radio.lock:
            if not self.radio.portadora:
                self.radio.portadora_on(armar_paquete("B", 0))
                print("PORTADORA CONTINUA ON a {} dBm. Escribe k para apagarla.".format(
                    DBM[self.radio.pa]))
            else:
                self.radio.portadora_off()
                print("Portadora OFF. De regreso en RX.")

    def cmd_monitor(self):
        with self.radio.lock:
            self.monitor = not self.monitor
            if self.monitor:
                self.cd_anterior = GPIO.input(PIN_CD)
                self.cd_eventos = 0
                self.monitor_paquetes = 0
                print("MODO MONITOR ON: solo escucha en 915.0 MHz, no transmite ni responde ACK.")
                print("  CD,...  = cualquier senal detectada en el canal (Carrier Detect)")
                print("  RX,...  = paquete valido dirigido a este nodo")
                print("Escribe m para salir.")
            else:
                print("MODO MONITOR OFF.")
                print("  Senales detectadas (CD): {}".format(self.cd_eventos))
                print("  Paquetes validos recibidos: {}".format(self.monitor_paquetes))

    def cmd_estadisticas(self):
        print("Paquetes recibidos:", self.rx_total)
        print("Con contenido erroneo:", self.rx_mal)
        if self.hola_inicio is not None:
            esperados = self.hola_ultimo - self.hola_inicio + 1
            print("Secuencia 'hola': {} de {} recibidos (PLR = {:.1f} %)".format(
                self.hola_rx, esperados, (esperados - self.hola_rx) * 100.0 / esperados))
        self.rx_total = 0
        self.rx_mal = 0
        self.hola_inicio = None
        self.hola_ultimo = -1
        self.hola_rx = 0
        print("Contadores reiniciados.")


def ayuda():
    print("Comandos:")
    print("  c    leer registro de configuracion (prueba de SPI)")
    print("  s    estado (STATUS y pines DR, AM, CD)")
    print("  t    transmitir mensaje conocido y esperar ACK")
    print("  w X  transmitir el texto X (max. 32 caracteres) sin esperar respuesta")
    print("  bN   rafaga de N paquetes numerados (ej. b100)")
    print("  pN   potencia: p0=-10 dBm, p1=-2, p2=+6, p3=+10")
    print("  k    portadora continua ON/OFF (para ver espectro con SDR)")
    print("  e    estadisticas de recepcion (y reinicia contadores)")
    print("  m    modo monitor ON/OFF (solo escucha, detecta senales en el canal)")
    print("  h    esta ayuda")
    print("  q    salir")


def main():
    radio = NRF905()
    enlace = Enlace(radio)

    print("=== nRF905 915 MHz - Nodo {} (Raspberry Pi) ===".format(NODE_ID))
    with radio.lock:
        radio.escribir_config()
    if not enlace.cmd_config():          # prueba de SPI; deja el modulo en RX
        # Sin SPI valido, lo que se "recibe" es basura: no se inicia la recepcion
        print("No se inicia la recepcion porque el SPI no responde bien.")
        print("Corre python3 diagnostico_spi.py para encontrar la falla.")
        enlace.log.close()
        radio.cerrar()
        return
    ayuda()

    hilo = threading.Thread(target=enlace.hilo_rx, daemon=True)
    hilo.start()
    print("Escuchando...")

    try:
        while True:
            s = input().strip()
            if not s:
                continue
            c, arg = s[0].lower(), s[1:].strip()
            n = int(arg) if arg.isdigit() else -1

            if radio.portadora and c not in ("k", "s", "h", "q"):
                print("Apaga primero la portadora con k")
                continue
            if enlace.monitor and c in ("t", "b", "k", "w"):
                print("En modo monitor no se transmite. Sal con m.")
                continue
            if c == "c":
                enlace.cmd_config()
            elif c == "s":
                enlace.cmd_estado()
            elif c == "t":
                enlace.cmd_transmitir()
            elif c == "w":
                enlace.cmd_escribir(s[1:].strip())
            elif c == "b":
                enlace.cmd_rafaga(n)
            elif c == "p":
                enlace.cmd_potencia(n)
            elif c == "k":
                enlace.cmd_portadora()
            elif c == "e":
                enlace.cmd_estadisticas()
            elif c == "m":
                enlace.cmd_monitor()
            elif c == "h":
                ayuda()
            elif c == "q":
                break
            else:
                print("Comando no valido. Escribe h para ayuda.")
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        enlace.detener.set()
        hilo.join(timeout=1)
        enlace.log.close()
        radio.cerrar()
        print("\nnRF905 apagado. Adios.")


if __name__ == "__main__":
    main()
