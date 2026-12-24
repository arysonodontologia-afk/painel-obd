#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
OBD Honda Fit - nucleo de comunicacao ELM327 (sem interface grafica)

Funcoes: conexao, painel ao vivo com todos os sensores (+ gravacao CSV), leitura/limpeza de codigos
de falha (DTC), informacoes do veiculo (VIN, protocolo, bateria, MIL, PIDs).

Requisitos:  pip install pyserial
Executar:    python obd_honda_fit.py
"""
import collections
import csv
import datetime
import html as htmllib
import queue
import re
import threading
import time
import urllib.parse
import urllib.request
import webbrowser

import serial
from serial.tools import list_ports


# ----------------------------------------------------------------------------
# Camada ELM327
# ----------------------------------------------------------------------------
class ELMError(Exception):
    pass


def hex_lines(lines):
    """Filtra linhas de resposta que sao hexadecimais validas (trata CAN multiframe)."""
    out = []
    for l in lines:
        l = l.replace(" ", "").upper()
        m = re.match(r"^[0-9A-F]:(.*)$", l)
        if m:
            l = m.group(1)
        if not l or not re.fullmatch(r"[0-9A-F]+", l) or len(l) % 2:
            continue
        out.append(l)
    return out


class ELM327:
    def __init__(self):
        self.ser = None
        self.lock = threading.RLock()
        self.supported = set()
        self.version = ""
        self.protocol = ""

    # -- baixo nivel --------------------------------------------------------
    def open(self, port, baud):
        self.close()
        self.ser = serial.Serial(port, baud, timeout=0.3, write_timeout=2)
        self.ser.reset_input_buffer()

    def close(self):
        with self.lock:
            if self.ser and self.ser.is_open:
                try:
                    self.ser.close()
                except Exception:
                    pass
            self.ser = None

    @property
    def connected(self):
        return bool(self.ser and self.ser.is_open)

    def raw(self, cmd, timeout=5.0):
        if not self.connected:
            raise ELMError("Nao conectado")
        with self.lock:
            try:
                self.ser.reset_input_buffer()
                self.ser.write((cmd + "\r").encode())
                buf = b""
                end = time.time() + timeout
                got_prompt = False
                while time.time() < end:
                    chunk = self.ser.read(256)
                    if chunk:
                        buf += chunk
                        if b">" in buf:
                            got_prompt = True
                            break
            except (serial.SerialException, OSError) as e:
                raise ELMError(f"Erro na porta serial: {e}")
        if not got_prompt:
            raise ELMError(f"Sem resposta do adaptador para '{cmd}'")
        txt = buf.decode(errors="ignore").replace(">", "")
        lines = [l.strip() for l in re.split(r"[\r\n]+", txt) if l.strip()]
        if lines and lines[0].upper().replace(" ", "") == cmd.upper().replace(" ", ""):
            lines = lines[1:]  # remove eco
        return lines

    # -- inicializacao ------------------------------------------------------
    def init(self):
        r = self.raw("ATZ", 4)
        self.version = " ".join(r)
        for c in ("ATE0", "ATL0", "ATS0", "ATH0", "ATAT1", "ATSP0"):
            self.raw(c, 3)
        r = self.raw("0100", 20)  # dispara a busca automatica de protocolo
        joined = " ".join(r).upper()
        if any(k in joined for k in ("UNABLE", "CAN ERROR", "BUS ERROR", "ERROR")):
            raise ELMError(
                "Adaptador respondeu, mas nao conseguiu falar com a ECU. "
                "Ligue a ignicao (ou o motor) e tente novamente.")
        self.protocol = " ".join(self.raw("ATDP", 3))
        self.load_supported()

    def load_supported(self):
        self.supported = set()
        base = 0x00
        while base <= 0x40:
            d = self.query(f"01{base:02X}", 5)
            if not d or len(d) < 4:
                break
            mask = int.from_bytes(d[:4], "big")
            for i in range(32):
                if mask & (1 << (31 - i)):
                    self.supported.add(base + i + 1)
            if (base + 0x20) not in self.supported:
                break
            base += 0x20

    # -- consultas ----------------------------------------------------------
    def query(self, cmd, timeout=3.0):
        """Retorna os bytes de dados da primeira resposta valida (sem o cabecalho)."""
        lines = hex_lines(self.raw(cmd, timeout))
        expect = f"{int(cmd[:2], 16) + 0x40:02X}" + cmd[2:]
        for h in lines:
            if h.startswith(expect):
                return bytes.fromhex(h[len(expect):])
        return None

    def voltage(self):
        r = " ".join(self.raw("ATRV", 3))
        m = re.search(r"([0-9]+\.?[0-9]*)\s*V", r.upper())
        return float(m.group(1)) if m else None

    def read_dtcs(self, mode):
        """mode: '03' (confirmados) ou '07' (pendentes)."""
        resp = f"{int(mode, 16) + 0x40:02X}"
        codes = []
        for h in hex_lines(self.raw(mode, 10)):
            if not h.startswith(resp):
                continue
            d = bytes.fromhex(h[2:])
            if len(d) % 2:  # CAN traz um byte com a quantidade de codigos
                d = d[1:]
            for i in range(0, len(d) - 1, 2):
                a, b = d[i], d[i + 1]
                if a == 0 and b == 0:
                    continue
                letter = "PCBU"[a >> 6]
                code = f"{letter}{(a >> 4) & 3}{a & 0xF:X}{b:02X}"
                if code not in codes:
                    codes.append(code)
        return codes

    def clear_dtcs(self):
        r = " ".join(self.raw("04", 8)).replace(" ", "")
        return r.startswith("44")

    def vin(self):
        lines = hex_lines(self.raw("0902", 8))
        data = b""
        for h in lines:
            if h.startswith("4902"):
                h = h[6:]
            data += bytes.fromhex(h)
        txt = "".join(chr(b) for b in data if 32 < b < 127)
        return txt[-17:] if txt else None

    def mil_status(self):
        d = self.query("0101", 4)
        if not d:
            return None
        return bool(d[0] & 0x80), d[0] & 0x7F


# ----------------------------------------------------------------------------
# PIDs do modo 01 (formula padrao SAE J1979)
# pid: (nome, unidade, n_bytes, funcao)
# ----------------------------------------------------------------------------
FUEL_SYS = {0: "Desligado", 1: "Malha aberta (frio)", 2: "Malha fechada (O2)", 4: "Malha aberta (carga)",
            8: "Malha aberta (falha)", 16: "Malha fechada (falha)"}
AIR_SEC = {1: "Antes do catalisador", 2: "Após o catalisador", 4: "Atmosfera / desligado"}
OBD_STD = {1: "OBD-II (CARB)", 2: "OBD (EPA)", 3: "OBD e OBD-II", 4: "OBD-I", 5: "Sem OBD",
           6: "EOBD (Europa)", 7: "EOBD e OBD-II", 11: "JOBD (Japão)"}
FUEL_TYPE = {1: "Gasolina", 2: "Metanol", 3: "Etanol", 4: "Diesel", 5: "GLP", 6: "GNV", 7: "Propano",
             8: "Elétrico", 9: "Bi-comb. gasolina", 10: "Bi-comb. metanol", 11: "Bi-comb. etanol",
             12: "Bi-comb. GLP", 13: "Bi-comb. GNV", 14: "Bi-comb. propano", 15: "Bi-comb. elétrico"}


PIDS = {
    0x03: ("Status do sistema de combustível", "", 2, lambda d: FUEL_SYS.get(d[0], str(d[0]))),
    0x04: ("Carga do motor", "%", 1, lambda d: d[0] * 100 / 255),
    0x05: ("Temp. líquido de arrefecimento", "°C", 1, lambda d: d[0] - 40),
    0x06: ("Ajuste combustível curto B1", "%", 1, lambda d: (d[0] - 128) * 100 / 128),
    0x07: ("Ajuste combustível longo B1", "%", 1, lambda d: (d[0] - 128) * 100 / 128),
    0x08: ("Ajuste combustível curto B2", "%", 1, lambda d: (d[0] - 128) * 100 / 128),
    0x09: ("Ajuste combustível longo B2", "%", 1, lambda d: (d[0] - 128) * 100 / 128),
    0x0A: ("Pressão do combustível", "kPa", 1, lambda d: d[0] * 3),
    0x0B: ("Pressão do coletor (MAP)", "kPa", 1, lambda d: d[0]),
    0x0C: ("RPM", "rpm", 2, lambda d: (256 * d[0] + d[1]) / 4),
    0x0D: ("Velocidade", "km/h", 1, lambda d: d[0]),
    0x0E: ("Avanço de ignição", "°", 1, lambda d: d[0] / 2 - 64),
    0x0F: ("Temp. ar de admissão", "°C", 1, lambda d: d[0] - 40),
    0x10: ("Fluxo de ar (MAF)", "g/s", 2, lambda d: (256 * d[0] + d[1]) / 100),
    0x11: ("Posição da borboleta", "%", 1, lambda d: d[0] * 100 / 255),
    0x12: ("Ar secundário", "", 1, lambda d: AIR_SEC.get(d[0], str(d[0]))),
    0x13: ("Sondas O2 presentes", "", 1, lambda d: f"{d[0]:08b}"),
    0x1C: ("Padrão OBD do veículo", "", 1, lambda d: OBD_STD.get(d[0], str(d[0]))),
    0x1F: ("Tempo desde a partida", "s", 2, lambda d: 256 * d[0] + d[1]),
    0x21: ("Distância com MIL acesa", "km", 2, lambda d: 256 * d[0] + d[1]),
    0x22: ("Pressão da galeria (rel. ao vácuo)", "kPa", 2, lambda d: 0.079 * (256 * d[0] + d[1])),
    0x23: ("Pressão da galeria (direta)", "kPa", 2, lambda d: 10 * (256 * d[0] + d[1])),
    0x2C: ("EGR comandado", "%", 1, lambda d: d[0] * 100 / 255),
    0x2D: ("Erro do EGR", "%", 1, lambda d: d[0] * 100 / 128 - 100),
    0x2E: ("Purga EVAP comandada", "%", 1, lambda d: d[0] * 100 / 255),
    0x2F: ("Nível de combustível", "%", 1, lambda d: d[0] * 100 / 255),
    0x30: ("Aquecimentos desde apagar DTC", "", 1, lambda d: d[0]),
    0x31: ("Distância desde apagar DTC", "km", 2, lambda d: 256 * d[0] + d[1]),
    0x32: ("Pressão de vapor EVAP", "Pa", 2, lambda d: ((256 * d[0] + d[1]) ^ 0x8000) / 4 - 8192),
    0x33: ("Pressão barométrica", "kPa", 1, lambda d: d[0]),
    0x3C: ("Temp. catalisador B1S1", "°C", 2, lambda d: (256 * d[0] + d[1]) / 10 - 40),
    0x3D: ("Temp. catalisador B2S1", "°C", 2, lambda d: (256 * d[0] + d[1]) / 10 - 40),
    0x3E: ("Temp. catalisador B1S2", "°C", 2, lambda d: (256 * d[0] + d[1]) / 10 - 40),
    0x3F: ("Temp. catalisador B2S2", "°C", 2, lambda d: (256 * d[0] + d[1]) / 10 - 40),
    0x42: ("Tensão do módulo (ECU)", "V", 2, lambda d: (256 * d[0] + d[1]) / 1000),
    0x43: ("Carga absoluta", "%", 2, lambda d: (256 * d[0] + d[1]) * 100 / 255),
    0x44: ("Razão ar/comb. comandada (λ)", "λ", 2, lambda d: (256 * d[0] + d[1]) * 2 / 65536),
    0x45: ("Borboleta relativa", "%", 1, lambda d: d[0] * 100 / 255),
    0x46: ("Temp. ambiente", "°C", 1, lambda d: d[0] - 40),
    0x47: ("Borboleta absoluta B", "%", 1, lambda d: d[0] * 100 / 255),
    0x48: ("Borboleta absoluta C", "%", 1, lambda d: d[0] * 100 / 255),
    0x49: ("Pedal do acelerador D", "%", 1, lambda d: d[0] * 100 / 255),
    0x4A: ("Pedal do acelerador E", "%", 1, lambda d: d[0] * 100 / 255),
    0x4B: ("Pedal do acelerador F", "%", 1, lambda d: d[0] * 100 / 255),
    0x4C: ("Atuador da borboleta comandado", "%", 1, lambda d: d[0] * 100 / 255),
    0x4D: ("Tempo com MIL acesa", "min", 2, lambda d: 256 * d[0] + d[1]),
    0x4E: ("Tempo desde apagar DTC", "min", 2, lambda d: 256 * d[0] + d[1]),
    0x51: ("Tipo de combustível", "", 1, lambda d: FUEL_TYPE.get(d[0], f"tipo {d[0]}")),
    0x52: ("Etanol no combustível", "%", 1, lambda d: d[0] * 100 / 255),
    0x53: ("Pressão absoluta de vapor EVAP", "kPa", 2, lambda d: (256 * d[0] + d[1]) / 200),
    0x59: ("Pressão absoluta da galeria", "kPa", 2, lambda d: 10 * (256 * d[0] + d[1])),
    0x5A: ("Pedal relativo", "%", 1, lambda d: d[0] * 100 / 255),
    0x5C: ("Temp. do óleo", "°C", 1, lambda d: d[0] - 40),
    0x5D: ("Ponto de injeção", "°", 2, lambda d: (256 * d[0] + d[1]) / 128 - 210),
    0x5E: ("Consumo do motor (ECU)", "L/h", 2, lambda d: (256 * d[0] + d[1]) / 20),
    0x61: ("Torque solicitado", "%", 1, lambda d: d[0] - 125),
    0x62: ("Torque real", "%", 1, lambda d: d[0] - 125),
    0x63: ("Torque de referência", "Nm", 2, lambda d: 256 * d[0] + d[1]),
}
_SENS = ["B1S1", "B1S2", "B1S3", "B1S4", "B2S1", "B2S2", "B2S3", "B2S4"]
for _i, _s in enumerate(_SENS):
    PIDS[0x14 + _i] = (f"Sonda O2 {_s} (tensão)", "V", 2, lambda d: d[0] / 200)
    PIDS[0x24 + _i] = (f"Sensor lambda {_s}", "λ", 4, lambda d: (256 * d[0] + d[1]) * 2 / 65536)
    PIDS[0x34 + _i] = (f"Sensor lambda {_s} (alt.)", "λ", 4, lambda d: (256 * d[0] + d[1]) * 2 / 65536)

# PIDs lidos a cada ciclo (rapidos/importantes); os demais giram em rodizio
FAST = {0x0C, 0x0D, 0x04, 0x11, 0x10, 0x0B, 0x0E, 0x06, 0x07, 0x14, 0x24, 0x44, 0x43, 0x45, 0x49, 0x4C}
SKIP_PIDS = {0x00, 0x01, 0x02, 0x20, 0x40, 0x60, 0x80, 0xA0, 0xC0}
CALC = {
    "c_air": ("Fluxo de ar (estimado pelo MAP)", "g/s"),
    "c_lph": ("Consumo estimado", "L/h"),
    "c_kml": ("Rendimento instantâneo (est.)", "km/L"),
}
ENGINE_L = 1.339  # cilindrada aproximada do 1.4 (litros), usada nas estimativas


def decode_pid(p, d):
    info = PIDS.get(p)
    try:
        if info:
            return info[3](d) if len(d) >= info[2] else None
        return d.hex().upper()
    except Exception:
        return None

DTC_DB = {
    "P0011": ("Comando de válvulas (VTC) avançado em excesso - banco 1",
              ["Óleo do motor baixo, sujo ou de viscosidade errada", "Solenoide/válvula do VTC com defeito ou entupida",
               "Sensor do comando (CMP) ou virabrequim (CKP) com defeito", "Corrente de comando alongada"]),
    "P0016": ("Correlação virabrequim x comando de válvulas - banco 1",
              ["Corrente/correia de comando alongada ou dente saltado", "Sensor CKP ou CMP com defeito",
               "Atuador VTC travado ou com óleo sujo"]),
    "P0101": ("Sensor de fluxo de ar (MAF) - faixa/desempenho",
              ["Filtro de ar sujo", "Sensor MAF sujo ou defeituoso", "Vazamento de ar após o sensor MAF"]),
    "P0102": ("Sensor MAF - sinal baixo", ["Sensor MAF defeituoso", "Chicote/conector com mau contato", "Entrada de ar falsa"]),
    "P0103": ("Sensor MAF - sinal alto", ["Sensor MAF defeituoso", "Curto no chicote", "Contaminação do elemento do sensor"]),
    "P0106": ("Sensor MAP (pressão do coletor) - faixa/desempenho",
              ["Mangueira de vácuo do MAP solta ou trincada", "Sensor MAP defeituoso", "Vazamento de vácuo no coletor"]),
    "P0107": ("Sensor MAP - sinal baixo", ["Sensor MAP defeituoso", "Circuito aberto/curto no chicote", "Conector solto"]),
    "P0108": ("Sensor MAP - sinal alto", ["Sensor MAP defeituoso", "Curto para positivo no chicote", "Mangueira de vácuo entupida"]),
    "P0112": ("Sensor de temp. do ar de admissão - sinal baixo", ["Sensor IAT defeituoso", "Curto no chicote", "Conector com umidade"]),
    "P0113": ("Sensor de temp. do ar de admissão - sinal alto", ["Sensor IAT defeituoso", "Circuito aberto", "Conector solto"]),
    "P0116": ("Sensor de temp. do líquido de arrefecimento - faixa", ["Termostato com defeito", "Sensor ECT defeituoso", "Nível de líquido baixo"]),
    "P0117": ("Sensor de temp. do líquido de arrefecimento - sinal baixo", ["Sensor ECT defeituoso", "Curto no chicote", "Conector com mau contato"]),
    "P0118": ("Sensor de temp. do líquido de arrefecimento - sinal alto", ["Sensor ECT defeituoso", "Circuito aberto", "Conector solto"]),
    "P0121": ("Sensor de posição da borboleta (TPS) - faixa/desempenho", ["TPS ou corpo de borboleta sujo/defeituoso", "Chicote com mau contato"]),
    "P0122": ("Sensor de posição da borboleta - sinal baixo", ["TPS defeituoso", "Circuito aberto ou curto no chicote"]),
    "P0123": ("Sensor de posição da borboleta - sinal alto", ["TPS defeituoso", "Curto para positivo", "Conector solto"]),
    "P0125": ("Temperatura insuficiente para controle em malha fechada", ["Termostato preso aberto", "Sensor ECT defeituoso", "Nível de líquido baixo"]),
    "P0128": ("Temperatura do líquido abaixo do termostato", ["Termostato preso aberto (causa mais comum)", "Sensor ECT defeituoso"]),
    "P0130": ("Sonda lambda B1S1 - mau funcionamento do circuito", ["Sonda lambda/sensor A/F defeituoso", "Chicote danificado", "Vazamento no escapamento"]),
    "P0133": ("Sonda lambda B1S1 - resposta lenta", ["Sonda envelhecida ou contaminada", "Vazamento no escapamento", "Combustível de má qualidade"]),
    "P0135": ("Sonda lambda B1S1 - aquecedor", ["Aquecedor da sonda queimado", "Fusível ou chicote do aquecedor", "Conector da sonda"]),
    "P0141": ("Sonda lambda B1S2 (pós-catalisador) - aquecedor", ["Aquecedor da sonda queimado", "Fusível/chicote", "Conector da sonda"]),
    "P0171": ("Mistura pobre (banco 1)",
              ["Entrada de ar falsa (mangueiras de vácuo, junta do coletor)", "Sensor MAF sujo", "Pressão de combustível baixa (bomba/filtro)",
               "Bicos injetores sujos", "Sonda lambda/sensor A/F com defeito"]),
    "P0172": ("Mistura rica (banco 1)",
              ["Bico injetor vazando ou sujo", "Filtro de ar entupido", "Pressão de combustível alta", "Sensor MAF ou sonda lambda com defeito"]),
    "P0201": ("Circuito do injetor - cilindro 1", ["Injetor defeituoso", "Chicote/conector do injetor", "ECU (raro)"]),
    "P0202": ("Circuito do injetor - cilindro 2", ["Injetor defeituoso", "Chicote/conector do injetor", "ECU (raro)"]),
    "P0203": ("Circuito do injetor - cilindro 3", ["Injetor defeituoso", "Chicote/conector do injetor", "ECU (raro)"]),
    "P0204": ("Circuito do injetor - cilindro 4", ["Injetor defeituoso", "Chicote/conector do injetor", "ECU (raro)"]),
    "P0300": ("Falha de ignição aleatória/múltipla",
              ["Velas desgastadas", "Bobinas de ignição", "Mistura pobre ou vazamento de vácuo", "Combustível adulterado/água no tanque", "Baixa compressão"]),
    "P0301": ("Falha de ignição - cilindro 1", ["Vela ou bobina do cilindro 1", "Injetor do cilindro 1", "Baixa compressão"]),
    "P0302": ("Falha de ignição - cilindro 2", ["Vela ou bobina do cilindro 2", "Injetor do cilindro 2", "Baixa compressão"]),
    "P0303": ("Falha de ignição - cilindro 3", ["Vela ou bobina do cilindro 3", "Injetor do cilindro 3", "Baixa compressão"]),
    "P0304": ("Falha de ignição - cilindro 4", ["Vela ou bobina do cilindro 4", "Injetor do cilindro 4", "Baixa compressão"]),
    "P0325": ("Sensor de detonação (knock) - circuito", ["Sensor de detonação defeituoso", "Chicote ou conector", "Torque do parafuso do sensor"]),
    "P0335": ("Sensor de posição do virabrequim (CKP) - circuito", ["Sensor CKP defeituoso", "Chicote/conector", "Roda fônica danificada"]),
    "P0336": ("Sensor CKP - faixa/desempenho", ["Sensor CKP sujo ou folgado", "Roda fônica danificada", "Chicote"]),
    "P0340": ("Sensor de posição do comando (CMP) - circuito", ["Sensor CMP defeituoso", "Chicote/conector", "Sincronismo do comando"]),
    "P0341": ("Sensor CMP - faixa/desempenho", ["Corrente de comando alongada", "Sensor CMP defeituoso", "Atuador VTC"]),
    "P0420": ("Eficiência do catalisador abaixo do limite (banco 1)",
              ["Catalisador desgastado", "Sonda lambda pós-catalisador defeituosa", "Vazamento no escapamento", "Falhas de ignição prolongadas"]),
    "P0441": ("EVAP - fluxo de purga incorreto", ["Válvula de purga com defeito", "Mangueiras do EVAP", "Canister saturado"]),
    "P0442": ("EVAP - vazamento pequeno", ["Tampa do tanque mal fechada ou com vedação ruim", "Mangueiras do EVAP trincadas", "Válvula de purga/ventilação"]),
    "P0446": ("EVAP - circuito de ventilação", ["Válvula de ventilação (vent) com defeito", "Mangueira entupida", "Canister"]),
    "P0455": ("EVAP - vazamento grande", ["Tampa do tanque solta/ausente", "Mangueira desconectada", "Canister ou tanque com vazamento"]),
    "P0456": ("EVAP - vazamento muito pequeno", ["Tampa do tanque com vedação ruim", "Pequena trinca em mangueira do EVAP"]),
    "P0500": ("Sensor de velocidade do veículo (VSS)", ["Sensor VSS defeituoso", "Chicote/conector", "Painel de instrumentos"]),
    "P0505": ("Controle da marcha lenta", ["Corpo de borboleta sujo", "Entrada de ar falsa", "Válvula IAC ou atuador defeituoso"]),
    "P0506": ("Marcha lenta abaixo do esperado", ["Corpo de borboleta sujo", "Entrada de ar obstruída", "Vazamento de vácuo"]),
    "P0507": ("Marcha lenta acima do esperado", ["Vazamento de ar (vácuo)", "Corpo de borboleta sujo", "Mangueira do freio hidrovácuo/PCV"]),
    "P0562": ("Tensão do sistema baixa", ["Bateria fraca", "Alternador com defeito", "Terminais/aterramentos oxidados"]),
    "P0563": ("Tensão do sistema alta", ["Regulador de tensão/alternador com defeito", "Bateria com problema"]),
    "P0601": ("Erro de memória da ECU (checksum)", ["ECU defeituosa", "Falha de software/atualização"]),
    "P0605": ("Erro de memória ROM da ECU", ["ECU defeituosa", "Tensão de alimentação instável"]),
    "P0700": ("Falha no sistema de controle da transmissão", ["Código armazenado pelo módulo do câmbio - leia o módulo da transmissão", "Problema no câmbio/CVT"]),
    "P2101": ("Controle do atuador da borboleta - circuito do motor", ["Corpo de borboleta eletrônico defeituoso ou sujo", "Chicote/conector", "ECU"]),
    "P2135": ("Correlação dos sensores de borboleta (TPS A/B)", ["Corpo de borboleta defeituoso", "Chicote/conector"]),
    "P1166": ("(Honda) Aquecedor do sensor A/F - circuito", ["Sensor A/F com aquecedor queimado", "Fusível/chicote do aquecedor"]),
    "P1167": ("(Honda) Aquecedor do sensor A/F - sistema", ["Sensor A/F defeituoso", "Chicote/conector"]),
    "P1259": ("(Honda) Sistema VTEC - mau funcionamento", ["Óleo do motor baixo ou sujo", "Solenoide/pressostato do VTEC", "Chicote do solenoide"]),
    "P1361": ("(Honda) Sensor TDC - intermitente", ["Sensor TDC/CMP defeituoso", "Chicote/conector"]),
    "P1362": ("(Honda) Sensor TDC - sem sinal", ["Sensor TDC/CMP defeituoso", "Chicote/conector"]),
    "P1456": ("(Honda) EVAP - vazamento (sistema do tanque)", ["Tampa do tanque", "Mangueiras do EVAP", "Válvula de purga/ventilação"]),
    "P1457": ("(Honda) EVAP - vazamento (sistema do canister)", ["Canister com vazamento", "Mangueiras do EVAP", "Válvula de ventilação"]),
    "P1491": ("(Honda) Elevação insuficiente da válvula EGR", ["Válvula EGR suja/travada", "Passagens de EGR entupidas"]),
    "P1519": ("(Honda) Válvula de controle de marcha lenta (IAC) - circuito", ["Corpo de borboleta sujo", "Atuador/chicote"]),
    "P1607": ("(Honda) Falha interna da ECU (circuito A)", ["ECU defeituosa", "Alimentação/aterramento da ECU"]),
}


def lookup_offline(code):
    """Retorna (descricao, [causas]) da base local, ou uma descricao generica."""
    if code in DTC_DB:
        return DTC_DB[code]
    sist = {"P": "Motor/transmissão", "C": "Chassi (ABS/freios/suspensão)", "B": "Carroceria", "U": "Comunicação de rede"}[code[0]]
    if code[0] == "P" and code[1] in "03":
        tipo = "Código genérico SAE"
    elif code[1] in "13":
        tipo = "Código específico do fabricante (Honda)"
    else:
        tipo = "Código genérico SAE"
    return (f"{tipo} - sistema: {sist} (sem descrição na base local)", [])


def parse_ddg(page, limit=5):
    clean = lambda x: re.sub(r"\s+", " ", htmllib.unescape(re.sub(r"<[^>]+>", "", x))).strip()
    anchors = []
    for m in re.finditer(r'(<a\b[^>]*class="[^"]*result__a[^"]*"[^>]*>)(.*?)</a>', page, re.S):
        h = re.search(r'href="([^"]+)"', m.group(1))
        if h:
            anchors.append((m.start(), m.end(), h.group(1), clean(m.group(2))))
    snips = [(m.start(), clean(m.group(1))) for m in
             re.finditer(r'class="[^"]*result__snippet[^"]*"[^>]*>(.*?)</(?:a|td|div)>', page, re.S)]
    items = []
    for i, (st, en, href, title) in enumerate(anchors):
        nxt = anchors[i + 1][0] if i + 1 < len(anchors) else len(page)
        snippet = next((t for pos, t in snips if en <= pos < nxt), "")
        href = htmllib.unescape(href)
        if "uddg=" in href:
            q = urllib.parse.urlparse(("https:" if href.startswith("//") else "") + href).query
            href = urllib.parse.parse_qs(q).get("uddg", [href])[0]
        if "duckduckgo.com/y.js" in href:  # anuncio
            continue
        items.append((title, snippet, href))
        if len(items) >= limit:
            break
    return items


def search_online(code, car):
    """Pesquisa o codigo na internet (DuckDuckGo, sem chave de API)."""
    q = f"{code} {car} causas código de falha"
    url = "https://html.duckduckgo.com/html/?q=" + urllib.parse.quote(q)
    req = urllib.request.Request(url, headers={
        "User-Agent": "Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 Chrome/120 Safari/537.36",
        "Accept-Language": "pt-BR,pt;q=0.9"})
    with urllib.request.urlopen(req, timeout=15) as r:
        page = r.read().decode("utf-8", "ignore")
    return parse_ddg(page)


# ----------------------------------------------------------------------------
# Interface
# ----------------------------------------------------------------------------
