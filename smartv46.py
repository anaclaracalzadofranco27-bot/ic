#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# SmartV46: X logico negativo, X nativo GRBL positivo. Home nativo preservado.
"""
SMART MATRIX STUDIO V45 - Home XY pelas chaves e plotagem em grade cartesiana.
Origem G54 (0,0). Area Z X[-211.6,-124.0], Y[44.7,177.7], passo de 3 mm.
Envelope XY conservador da origem ate a area Z. Nenhuma mudanca automatica na EEPROM real.
Home preserva busca/recuos do V43 e nao percorre perimetro. Z fisico exige
modo explicitamente armado; confirmacao da grade pode ocorrer no primeiro ponto
do ciclo, antes de qualquer pulso Z. GRBL reporta
posicao estimada por passos, nao mede posicao mecanica real.
"""

import argparse
import base64
import copy
import csv
import http.server
import io
import json
import math
import os
import re
import socket
import socketserver
import subprocess
import sys
import threading
import time
import webbrowser
from collections import deque
from dataclasses import dataclass, replace
from datetime import datetime

import numpy as np
try:
    import psutil
except ImportError:
    psutil = None
from PIL import Image

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

try:
    from gpiozero import OutputDevice
    GPIO_DISPONIVEL = True
except ImportError:
    GPIO_DISPONIVEL = False

# =============================================================================
# CONFIGURAÇÕES E CONSTANTES GLOBAIS (SINCRONIZADAS COM A FOTO / SMARTV13)
# =============================================================================
PORTA_GRBL = os.environ.get("SMART_MATRIX_PORTA_GRBL", "/dev/ttyACM0")
BAUD = 115200
FEED_RATE = 900.0
JOG_FEED_RATE = 900.0

# Unica configuracao nominal de Home XY da bancada (nativo GRBL).
HOME_AUTO_CURSO_MAX_MM = 300.0
HOME_AUTO_FEED = 300.0  # perfil Home V46.5 validado pelo operador
HOME_AUTO_TRECHO_MM = 3.0
HOME_AUTO_RECUO_X_MM = 2.0
HOME_AUTO_RECUO_Y_MM = 6.0
HOME_DIRECOES_GRBL = (-1, -1)
NOME_MODELO = "deeplabv3plus_int8.onnx"
LIMIAR_IA_PADRAO = 0.42

TAMANHO_MATRIZ = (100, 100)
PASSO_NOMINAL_MALHA_MM = 3.0
# 100 pontos geram 99 intervalos; extremos fisicos separados por 297 mm.
EXTENSAO_UTIL_MALHA_MM = (TAMANHO_MATRIZ[1] - 1) * PASSO_NOMINAL_MALHA_MM
# Faixa nominal 0..299 do mecanismo NAO significa 300 pontos e nao
# autoriza extrapolar o centro dos pinos para alem dos cantos medidos.
CURSO_NOMINAL_DESLOCAMENTO_MM = 299.0
LIMITE_X_MM = CURSO_NOMINAL_DESLOCAMENTO_MM
LIMITE_Y_MM = CURSO_NOMINAL_DESLOCAMENTO_MM

# Grade cartesiana G54: X logico negativo, Y positivo.

def xy_logico_grbl(x, y):
    """Unica transformacao de trabalho; vale nos dois sentidos. Nao aplica ao MPos/Home."""
    return (-float(x) if float(x) != 0.0 else 0.0, float(y))

MODELO_CALIBRACAO = "grade_cartesiana_3mm_X_negativo_Y_positivo"

def ponto_home_xy():
    return (0.0, 0.0)

# =============================================================================
# AREA DE PLOTAGEM (janela): limita a plotagem a uma regiao da malha que tem
# pinos. O passo fisico de 3 mm nunca muda.
#   - "encaixar": a imagem inteira e reduzida (mantendo proporcao) para caber
#     nos pinos da area.
#   - "recortar": somente os pontos da imagem que ja caem na area sao plotados.
# Para G-code importado a area funciona como trava: Z fora dela e recusado.
# =============================================================================
USAR_JANELA_PLOTAGEM = True
MODO_JANELA_PLOTAGEM = "encaixar"
PLOT_X_MIN = -211.6   # GRBL X = +124.0 + 87.6
PLOT_X_MAX = -124.0   # GRBL X = +124.0 (distancia ate o inicio do eixo X)
PLOT_Y_MIN = 44.7
PLOT_Y_MAX = 177.7    # 44.7 + 133.0
# Envelope conservador de transito entre origem e area Z; nao e curso mecanico medido.
XY_X_MIN, XY_X_MAX = -211.6, 0.0
XY_Y_MIN, XY_Y_MAX = 0.0, 177.7
AREA_Z_MAXIMA = (-211.6, -124.0, 44.7, 177.7)
# Referencia PROVISORIA para previa; nunca libera Z real sem confirmacao.
PINO_REF_X, PINO_REF_Y = -211.6, 44.7
PINO_REF_CONFIRMADO = False
# Margem apenas no planejamento automatico, nunca expande a area real Z.
TOL_POSICAO_XY_MM = 0.20
TOL_CENTRO_PINO_MM = 0.35
MARGEM_PLOTAGEM_MM = TOL_POSICAO_XY_MM + 0.05
TEMPO_CONFIRMACAO_PINO_S = 120.0

TIMEOUT_OK_GRBL = 5.0
TIMEOUT_IDLE_GRBL = 10.0
FATOR_TIMEOUT_MOV = 1.5
MARGEM_TIMEOUT_MOV_S = 5.0

# Tempos de pulso em segundos (padrão 10 ms = 0.01 s, configuráveis pelo usuário em ms)
PAUSA_ANTES_Z_S = 0.01
TEMPO_ON_Z_S = 0.01
TEMPO_OFF_Z_S = 0.01
# Espera DEPOIS que o Z termina e ANTES de o XY sair para o proximo ponto.
# Da tempo do pino/cabecote subir e se soltar, evitando enroscar entre pinos.
# 0 desativa. Valor em segundos (ex.: 2.0 ou 3.0).
ESPERA_APOS_Z_S = 2.0

# Quantidade padrão de pulsos (configurável via terminal e interface, conforme foto)
NUM_PULSOS_Z = 7
PULSOS_POR_NIVEL = [1, 2, 3, 4, 5, 6, 7, 8]
USAR_PULSOS_FIXOS = False

CONFIRMAR_IDLE = True
INTERVALO_POLL_IDLE_S = 0.02

TIMEOUT_LEITURA_SERIAL_S = 0.05
STATUS_INTERVALO_MIN_S = 0.20  # no maximo cinco consultas ? por segundo
TIMEOUT_STATUS_PARADO_S = 3.0  # diagnostico, nunca monitoramento em movimento
TIMEOUT_STATUS_HOME_IDLE_S = 10.0  # somente Home com ultimo Idle e sem jog pendente
TENTATIVAS_STATUS_PARADO = 5
TIMEOUT_STATUS_HOME_MOV_S = 0.5  # chaves XY monitoradas por software
JANELA_STATUS_ATRASADO_S = 0.25
TIMEOUT_BOOT_GRBL_S = 3.0

VOLTAR_ORIGEM = True
IGNORAR_FIM_DE_CURSO = False

RELE_ATIVO_ALTO = False
NIVEIS_MAX = 8
MODO_PROFUNDIDADE = "distancia"
SIMULADO = False
# Armada somente via acao explicita da interface; o padrao da CNC real e teste XY sem Z.
MODO_Z_FISICO_HABILITADO = False

# Sequência EXATA dos pinos GPIO do cabeçote conforme a foto enviada:
PINOS_GPIO_Z = [5, 6, 16, 27, 23, 17, 24, 25]
reles_z = []

sistema_ativo = threading.Event()
sistema_ativo.set()
abortar_job_evento = threading.Event()

_sessao_onnx = None
_input_name_onnx = None
_input_hw_onnx = (513, 513)
_processo_atual = psutil.Process(os.getpid()) if psutil else None

RE_PINOS_GRBL = re.compile(r"Pn:([A-Za-z]+)")
RE_FS_GRBL = re.compile(r"FS:\s*(\d+\.?\d*),(\d+\.?\d*)")
RE_OV_GRBL = re.compile(r"Ov:\s*(\d+),(\d+),(\d+)")

ALARMES_GRBL = {
    "1": "fim de curso (hard limit) acionado",
    "2": "alvo fora do curso da maquina (soft limit)",
    "3": "reset com a maquina andando (posicao pode ter se perdido)",
    "4": "falha de probe (estado inicial)",
    "5": "falha de probe (nao encostou)",
    "6": "homing falhou: reset durante o homing",
    "7": "homing falhou: porta de seguranca aberta",
    "8": "homing falhou: nao conseguiu soltar o fim de curso",
    "9": "homing falhou: nao achou o fim de curso",
}

ERROS_GRBL = {
    "1": "G-code esperado tem letra invalida",
    "2": "Formato numerico invalido",
    "3": "Comando de sistema '$' nao reconhecido",
    "4": "Valor negativo nao permitido",
    "5": "Ciclo de Homing ($H) nao esta habilitado no GRBL ($22=0)",
    "6": "Pulso de passo minimo deve ser > 3us",
    "7": "Falha ao ler EEPROM — usando padroes",
    "8": "Comando '$' so pode ser usado quando GRBL esta IDLE",
    "9": "G-code bloqueado durante alarme ou jog",
    "10": "Soft limits ($20) exigem Homing ($22=1) habilitado",
    "11": "Maximo de caracteres por linha excedido",
    "12": "Taxa de passo maxima excedida",
    "13": "Porta de seguranca aberta",
    "14": "Comprimento da linha de inicializacao excedido",
    "15": "Alvo do Jog excede o curso da maquina",
    "16": "Comando de Jog invalido (sem '=' ou G-code proibido)",
    "20": "Comando G-code nao suportado",
    "21": "Mais de um comando do mesmo grupo modal na linha",
    "22": "Feed rate ainda nao definido",
}

DICA_FIM_DE_CURSO = (
    "Dica: com a fonte dos motores desligada, empurre o carro pra longe do fim de curso, "
    "ate o canto da origem (0,0), e reinicie a placa do GRBL pra ela zerar ali. Se o Pn: "
    "continuar aparecendo com o carro longe da chave, confira a fiacao e o $5 "
    "(inversao dos fins de curso)."
)

ESTADO_ESTUDIO = {
    "matriz": [],
    "pontos": [],
    "linhas_gcode": [],
    "resumo": {
        "modo_operacao": "Aguardando imagem",
        "pontos_ativos": 0,
        "total_grade": 10000,
        "reducao_pinos_pct": 0.0,
        "linhas_gcode_total": 0,
        "tempo_inferencia_ms": 0.0,
        "tempo_geracao_gcode_ms": 0.0,
        "tempo_total_estimado_s": 0.0,
        "distancia_total_mm": 0.0,
        "arquivo_gcode": "trajetoria_smart_matrix.gcode",
    },
    "progresso_idx": 0,
    "z_atual": 0,
    "logs": deque(maxlen=100),
    "terminal": deque(maxlen=250),
}


def indice_para_mm_fisico(x_idx, y_idx):
    x, y = float(x_idx), float(y_idx)
    if not (math.isfinite(x) and math.isfinite(y) and 0 <= x <= 99 and 0 <= y <= 99):
        raise ValueError("Indice fora da matriz 100x100.")
    x0, y0 = origem_grade_cartesiana()
    return x0 + PASSO_NOMINAL_MALHA_MM*x, y0 - PASSO_NOMINAL_MALHA_MM*y


def origem_grade_cartesiana():
    # Ancoragem em um pino medido, com passo fixo e sem escala/interpolacao.
    p = PASSO_NOMINAL_MALHA_MM
    return (PINO_REF_X + math.ceil((-297.0-PINO_REF_X)/p)*p,
            PINO_REF_Y + math.floor((297.0-PINO_REF_Y)/p)*p)


def mm_fisico_para_indice(x_mm, y_mm):
    """Indice continuo da grade logica, sem arredondar, limitar ou espelhar XY."""
    x0, y0 = origem_grade_cartesiana()
    x, y = float(x_mm), float(y_mm)
    if not all(math.isfinite(v) for v in (x,y)):
        raise ValueError("XY nao finito")
    return ((x-x0)/PASSO_NOMINAL_MALHA_MM, (y0-y)/PASSO_NOMINAL_MALHA_MM)


def indice_continuo_na_grade(x_mm, y_mm):
    """None fora dos centros extremos; nao inventa um pino na borda."""
    col, lin = mm_fisico_para_indice(x_mm, y_mm)
    if 0 <= col <= TAMANHO_MATRIZ[1]-1 and 0 <= lin <= TAMANHO_MATRIZ[0]-1:
        return col, lin
    return None


def ponto_na_janela_plotagem(x_mm, y_mm, tolerancia_mm=1e-6):
    return (math.isfinite(x_mm) and math.isfinite(y_mm) and
            PLOT_X_MIN-tolerancia_mm <= x_mm <= PLOT_X_MAX+tolerancia_mm and
            PLOT_Y_MIN-tolerancia_mm <= y_mm <= PLOT_Y_MAX+tolerancia_mm)


def obter_indices_janela_plotagem():
    """Centros com margem interna para a incerteza de chegada XY.

    Retangulo cartesiano: testar cada eixo separadamente, sem 10.000 conversoes.
    A janela e o limite fisico; a margem nao desloca nem reescala os pinos.
    """
    x0, y0 = origem_grade_cartesiana()
    p = PASSO_NOMINAL_MALHA_MM
    m = MARGEM_PLOTAGEM_MM
    cols = [c for c in range(TAMANHO_MATRIZ[1])
            if PLOT_X_MIN + m - 1e-9 <= x0+p*c <= PLOT_X_MAX-m+1e-9]
    rows = [r for r in range(TAMANHO_MATRIZ[0])
            if PLOT_Y_MIN + m - 1e-9 <= y0-p*r <= PLOT_Y_MAX-m+1e-9]
    if not cols or not rows:
        return None
    return cols[0], cols[-1], rows[0], rows[-1], len(cols)*len(rows)

def aplicar_janela_na_matriz(matriz_bruta):
    arr = np.asarray(matriz_bruta, dtype=np.uint8)
    lim = obter_indices_janela_plotagem()
    saida = np.zeros(TAMANHO_MATRIZ, dtype=np.uint8)
    if lim is None:
        return saida
    c0,c1,r0,r1,_ = lim
    w,h = c1-c0+1,r1-r0+1
    if MODO_JANELA_PLOTAGEM == "recortar":
        saida[r0:r1+1,c0:c1+1] = arr[r0:r1+1,c0:c1+1]
        return saida
    # Imagem bruta tem canvas quadrado. Preservar proporcao e centralizar.
    escala = min(w/arr.shape[1], h/arr.shape[0])
    nw,nh = max(1,round(arr.shape[1]*escala)),max(1,round(arr.shape[0]*escala))
    redim = np.asarray(Image.fromarray(arr).resize((nw,nh),Image.Resampling.NEAREST),dtype=np.uint8)
    c,r = c0+(w-nw)//2,r0+(h-nh)//2
    saida[r:r+nh,c:c+nw] = redim
    return saida


def desvio_centro_malha_mm(x_mm, y_mm):
    """Distancia ao centro fisico mais proximo para validar pressionamentos Z."""
    # A mesma transformacao continua da grade, com a margem anterior
    # de 0,001 da extensao (0,297 mm). Somente mede erro; nao ajusta XY.
    col, lin = mm_fisico_para_indice(x_mm, y_mm)
    if not (-0.099 <= col <= 99.099 and -0.099 <= lin <= 99.099):
        return float("inf")
    idx_x = min(TAMANHO_MATRIZ[1]-1, max(0, round(col)))
    idx_y = min(TAMANHO_MATRIZ[0]-1, max(0, round(lin)))
    px, py = indice_para_mm_fisico(idx_x, idx_y)
    return math.hypot(x_mm-px, y_mm-py)


def obter_estado_coordenadas():
    x_meio, y_meio = indice_para_mm_fisico(49.5, 49.5)
    ind_j = obter_indices_janela_plotagem()
    return {
        "grade_top_left": list(indice_para_mm_fisico(0,0)),
        "grade_bottom_right": list(indice_para_mm_fisico(99,99)),
        "pino_ref": [PINO_REF_X,PINO_REF_Y],
        "envelope_xy": [XY_X_MIN, XY_X_MAX, XY_Y_MIN, XY_Y_MAX],
        "pino_ref_confirmado": PINO_REF_CONFIRMADO,
        "margem_plotagem_mm": MARGEM_PLOTAGEM_MM,
        "tolerancia_xy_mm": TOL_POSICAO_XY_MM,
        "ponto_home_xy": [round(float(v), 3) for v in ponto_home_xy()],
        "x_meio_fisico": round(float(x_meio), 3),
        "y_meio_fisico": round(float(y_meio), 3),
        "limite_x_mm": LIMITE_X_MM,
        "limite_y_mm": LIMITE_Y_MM,
        "passo_nominal_mm": PASSO_NOMINAL_MALHA_MM,
        "extensao_util_mm": EXTENSAO_UTIL_MALHA_MM,
        "curso_nominal_mm": CURSO_NOMINAL_DESLOCAMENTO_MM,
        "modelo": MODELO_CALIBRACAO,
        "usar_janela_plotagem": USAR_JANELA_PLOTAGEM,
        "modo_janela_plotagem": MODO_JANELA_PLOTAGEM,
        "plot_x_min": PLOT_X_MIN,
        "plot_x_max": PLOT_X_MAX,
        "plot_y_min": PLOT_Y_MIN,
        "plot_y_max": PLOT_Y_MAX,
        "janela_indices": list(ind_j) if ind_j else None,
        "avisos": avisos_referencia_grade(),
    }


# =============================================================================
# LOGS, CONSOLE UGS, SNAPSHOT E TELEMETRIA DA RASPBERRY PI 5
# =============================================================================
def registrar_terminal(direcao, mensagem, tipo="info"):
    """Registra linhas enviadas (>>>) e recebidas (<) no Console/Terminal estilo UGS."""
    hora = datetime.now().strftime("%H:%M:%S.%f")[:-3]
    ESTADO_ESTUDIO["terminal"].appendleft({
        "hora": hora,
        "dir": direcao,
        "msg": str(mensagem),
        "tipo": tipo,
    })


def registrar_log(mensagem, tipo="info", nome_arquivo="log_operacao.txt"):
    hora = datetime.now().strftime("%H:%M:%S")
    timestamp_full = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    linha = f"[{timestamp_full}] {mensagem}\n"
    try:
        with open(nome_arquivo, "a", encoding="utf-8") as f:
            f.write(linha)
    except Exception:
        pass
    print(linha.strip())
    if nome_arquivo == "log_operacao.txt":
        ESTADO_ESTUDIO["logs"].appendleft({"hora": hora, "msg": mensagem, "tipo": tipo})


def ler_ultimas_linhas(nome_arquivo, n_linhas, bloco=8192):
    with open(nome_arquivo, "rb") as f:
        f.seek(0, os.SEEK_END)
        pos = f.tell()
        dados = b""
        while pos > 0 and dados.count(b"\n") <= n_linhas:
            passo = min(bloco, pos)
            pos -= passo
            f.seek(pos)
            dados = f.read(passo) + dados
    return dados.decode("utf-8", errors="replace").splitlines(keepends=True)[-n_linhas:]


def extrair_logs_recentes(n_linhas=50, arquivos=("log_operacao.txt", "log_telemetria_rasp.txt")):
    resultado = {}
    for nome_arquivo in arquivos:
        try:
            resultado[nome_arquivo] = ler_ultimas_linhas(nome_arquivo, n_linhas)
        except FileNotFoundError:
            resultado[nome_arquivo] = []
    return resultado


def exportar_snapshot_de_logs(nome_saida="log_snapshot_atual.txt", n_linhas=50):
    logs = extrair_logs_recentes(n_linhas)
    try:
        with open(nome_saida, "w", encoding="utf-8") as f:
            f.write(f"=== Snapshot de logs em {datetime.now().strftime('%Y-%m-%d %H:%M:%S')} ===\n\n")
            for nome_arquivo, linhas in logs.items():
                f.write(f"--- {nome_arquivo} (ultimas {len(linhas)} linhas) ---\n")
                f.writelines(linhas)
                f.write("\n")
    except Exception as e:
        registrar_log(f"Erro ao exportar snapshot de logs: {e}", "erro")


def monitorar_telemetria():
    while sistema_ativo.is_set():
        try:
            cpu = psutil.cpu_percent(interval=1) if psutil else 0.0
            ram = psutil.virtual_memory().percent if psutil else 0.0
            mem_processo_mb = (_processo_atual.memory_info().rss / (1024 * 1024)) if _processo_atual else 0.0
            try:
                with open("/sys/class/thermal/thermal_zone0/temp", "r") as f:
                    temp_c = float(f.read()) / 1000.0
            except Exception:
                temp_c = 0.0

            msg = (
                f"TELEMETRIA | CPU: {cpu}% | RAM: {ram}% | "
                f"Mem proc: {mem_processo_mb:.1f}MB | Temp: {temp_c:.1f}C"
            )
            registrar_log(msg, tipo="info", nome_arquivo="log_telemetria_rasp.txt")
            time.sleep(5)
        except Exception as e:
            registrar_log(f"Erro na telemetria: {e}", tipo="erro", nome_arquivo="log_telemetria_rasp.txt")


# =============================================================================
# 1. CONTROLE DO EIXO Z (SEQUÊNCIA EXATA DA FOTO + PULSOS/MS CONFIGURÁVEIS)
# =============================================================================
def obter_pulsos_para_nivel(nivel_z):
    """Retorna a quantidade de pulsos configurada pelo usuário para o nível (1 a 8)."""
    idx = max(0, min(NIVEIS_MAX - 1, int(nivel_z) - 1))
    if USAR_PULSOS_FIXOS:
        return max(1, int(NUM_PULSOS_Z))
    if idx < len(PULSOS_POR_NIVEL):
        return max(1, int(PULSOS_POR_NIVEL[idx]))
    return max(1, int(NUM_PULSOS_Z))


def configurar_parametros_pulsos_z(
    on_ms=None,
    off_ms=None,
    pausa_ms=None,
    num_pulsos_fixo=None,
    pulsos_por_nivel=None,
    usar_fixo=None,
    pinos_gpio=None,
):
    global TEMPO_ON_Z_S, TEMPO_OFF_Z_S, PAUSA_ANTES_Z_S, NUM_PULSOS_Z, PULSOS_POR_NIVEL, USAR_PULSOS_FIXOS, PINOS_GPIO_Z

    # Valida primeiro, para impedir configuracoes parciais ou silenciosamente ignoradas.
    for nome, valor, minimo, maximo in (
        ("ON", on_ms, 1, 2000), ("OFF", off_ms, 0, 2000),
        ("Pausa", pausa_ms, 0, 2000),
    ):
        if valor is not None and (not math.isfinite(float(valor)) or not minimo <= float(valor) <= maximo):
            raise ValueError(f"{nome} deve estar em {minimo}..{maximo} ms")
    if num_pulsos_fixo is not None and not 1 <= int(num_pulsos_fixo) <= 500:
        raise ValueError("Pulsos fixos devem estar em 1..500")
    if pulsos_por_nivel is not None:
        partes_teste = ([int(x.strip()) for x in pulsos_por_nivel.split(",") if x.strip()]
                        if isinstance(pulsos_por_nivel, str) else [int(x) for x in pulsos_por_nivel])
        if len(partes_teste) not in (1, NIVEIS_MAX) or any(not 1 <= x <= 500 for x in partes_teste):
            raise ValueError("Informe 1 ou 8 valores de pulsos, cada um entre 1 e 500")
    if on_ms is not None:
        TEMPO_ON_Z_S = float(on_ms) / 1000.0
    if off_ms is not None:
        TEMPO_OFF_Z_S = float(off_ms) / 1000.0
    if pausa_ms is not None:
        PAUSA_ANTES_Z_S = float(pausa_ms) / 1000.0
    if num_pulsos_fixo is not None:
        NUM_PULSOS_Z = int(num_pulsos_fixo)
    if usar_fixo is not None:
        USAR_PULSOS_FIXOS = bool(usar_fixo)

    if pulsos_por_nivel is not None:
        if isinstance(pulsos_por_nivel, str):
            partes = [int(x.strip()) for x in pulsos_por_nivel.split(",") if x.strip()]
        else:
            partes = [int(x) for x in pulsos_por_nivel]
        if len(partes) == 1:
            NUM_PULSOS_Z = max(1, partes[0])
            PULSOS_POR_NIVEL = [NUM_PULSOS_Z] * NIVEIS_MAX
        elif len(partes) >= NIVEIS_MAX:
            PULSOS_POR_NIVEL = [max(1, p) for p in partes[:NIVEIS_MAX]]

    if pinos_gpio is not None:
        if isinstance(pinos_gpio, str):
            novos_pinos = [int(x.strip()) for x in pinos_gpio.split(",") if x.strip()]
        else:
            novos_pinos = [int(x) for x in pinos_gpio]
        if len(novos_pinos) == NIVEIS_MAX and novos_pinos != PINOS_GPIO_Z:
            PINOS_GPIO_Z = novos_pinos
            inicializar_gpio_z()

    resumo_niveis = ", ".join(f"Z{i+1}={obter_pulsos_para_nivel(i+1)}p(GPIO{PINOS_GPIO_Z[i]})" for i in range(NIVEIS_MAX))
    msg = (
        f"Pulsos Z configurados: ON={TEMPO_ON_Z_S*1000:.1f}ms | OFF={TEMPO_OFF_Z_S*1000:.1f}ms | "
        f"Pausa={PAUSA_ANTES_Z_S*1000:.1f}ms | [{resumo_niveis}]"
    )
    registrar_log(msg, "ok")
    registrar_terminal("SYS", msg, "ok")
    return obter_estado_config_z()


def obter_estado_config_z():
    return {
        "pinos_gpio_z": list(PINOS_GPIO_Z),
        "z_on_ms": round(TEMPO_ON_Z_S * 1000.0, 2),
        "z_off_ms": round(TEMPO_OFF_Z_S * 1000.0, 2),
        "pausa_z_ms": round(PAUSA_ANTES_Z_S * 1000.0, 2),
        "num_pulsos_z": NUM_PULSOS_Z,
        "usar_pulsos_fixos": USAR_PULSOS_FIXOS,
        "pulsos_por_nivel": [obter_pulsos_para_nivel(i + 1) for i in range(NIVEIS_MAX)],
        "pulsos_tabela_custom": list(PULSOS_POR_NIVEL),
    }


# Um unico intertravamento protege criacao, troca de modo, testes e todos os pulsos.
trava_gpio_z = threading.RLock()

# A reserva da operacao (job/manual) ja impede outra acao pela interface.
# Este sinal tambem protege a fronteira serial contra comandos de linha
# durante os pulsos, sem bloquear Abortar e bytes de tempo real.
z_em_execucao = threading.Event()

from contextlib import contextmanager

@contextmanager
def reservar_pulsos_z():
    """Publica a fase Z sob a mesma trava usada pelo envio de linhas GRBL."""
    grbl = globals().get("_grbl_global")
    if grbl is None:
        z_em_execucao.set()
    else:
        with grbl.lock:
            z_em_execucao.set()
    try:
        yield
    finally:
        z_em_execucao.clear()


def obter_modo_z_efetivo():
    """Estados exclusivos derivados da conexao efetiva; nunca de lista de objetos GPIO."""
    grbl = globals().get("_grbl_global")
    if grbl is None or getattr(grbl, "ser", None) is None:
        return "desconectado"
    virtual = bool(getattr(grbl, "modo_simulacao", False))
    fisico = bool(getattr(grbl, "conexao_real", False))
    porta_virtual = str(getattr(grbl, "porta_atual", "")).upper() == "SIMULADO"
    if (virtual and fisico) or (SIMULADO and fisico) or (porta_virtual and fisico):
        return "inconsistente"
    if (virtual or porta_virtual) and not fisico:
        return "simulacao"
    if SIMULADO and not virtual:
        return "inconsistente"
    if not fisico:
        return "desconectado"
    return "completo" if MODO_Z_FISICO_HABILITADO else "teste_xy"


def obter_estado_modo_z():
    modo = obter_modo_z_efetivo()
    return {
        "modo": modo,
        "fisico_habilitado": modo == "completo",
        "gpio_inicializado": len(reles_z) == len(PINOS_GPIO_Z) and len(reles_z) > 0,
        "simulado": modo == "simulacao",
        "mensagem": {
            "simulacao": "GRBL e Z virtuais: GPIOs nao podem ser acionados.",
            "teste_xy": "GPIOs Z em repouso; acionamento preparado por operacao.",
            "completo": "Z fisico habilitado: operar somente apos Home XY.",
            "desconectado": "GRBL desconectado; Z fisico bloqueado.",
            "inconsistente": "Modo de simulacao e conexao fisica inconsistentes; Z bloqueado.",
        }[modo],
    }


def _desligar_e_liberar_reles_z():
    """Chamado apenas com trava_gpio_z adquirida."""
    for rele in tuple(reles_z):
        try:
            rele.off()
        except Exception as exc:
            registrar_log(f"Nao foi possivel desligar rele Z: {exc}", "erro")
        try:
            rele.close()
        except Exception as exc:
            registrar_log(f"Nao foi possivel liberar GPIO Z: {exc}", "erro")
    reles_z.clear()


def bloquear_z_fisico(motivo="Modo Teste fisico XY: Z bloqueado"):
    """Desarma e libera objetos fisicos; seguro mesmo se GRBL mudar para simulacao."""
    global MODO_Z_FISICO_HABILITADO
    with trava_gpio_z:
        MODO_Z_FISICO_HABILITADO = False
        _desligar_e_liberar_reles_z()
    registrar_log(f"Z fisico desabilitado: {motivo}", "aviso")
    return True


def inicializar_gpio_z():
    """Nunca configura saidas fisicas para GRBL virtual ou no modo Teste XY."""
    with trava_gpio_z:
        _desligar_e_liberar_reles_z()
        modo = obter_modo_z_efetivo()
        if modo != "completo":
            registrar_log(f"GPIO Z nao inicializado (modo={modo}).", "info")
            return False
        if not GPIO_DISPONIVEL or OutputDevice is None:
            registrar_log("GPIO fisico indisponivel; Z mantido bloqueado.", "erro")
            return False
        try:
            for pino in PINOS_GPIO_Z:
                reles_z.append(OutputDevice(pino, active_high=RELE_ATIVO_ALTO, initial_value=False))
        except Exception as exc:
            _desligar_e_liberar_reles_z()
            registrar_log(f"Falha critica ao inicializar GPIO Z: {exc}", "erro")
            return False
        registrar_log(f"GPIO Z fisico inicializado, {len(reles_z)} reles em repouso.", "ok")
        return True


def habilitar_z_fisico():
    """Arma Z apenas com CNC realmente conectada, Home XY valido e Idle confirmado."""
    global MODO_Z_FISICO_HABILITADO
    with trava_gpio_z:
        grbl = globals().get("_grbl_global")
        if (grbl is None or getattr(grbl, "ser", None) is None
                or not getattr(grbl, "conexao_real", False)
                or getattr(grbl, "modo_simulacao", False)
                or str(getattr(grbl, "porta_atual", "")).upper() == "SIMULADO"
                or SIMULADO):
            return False, "Z fisico proibido sem conexao GRBL fisica nao simulada."
        if not getattr(grbl, "home_xy_referenciado", False):
            return False, "Execute Home XY por chaves antes de habilitar Z fisico."
        if not GPIO_DISPONIVEL or OutputDevice is None:
            return False, "Biblioteca/controlador GPIO indisponivel na Raspberry Pi."
        if abortar_job_evento.is_set():
            return False, "Operacao abortada: Z fisico nao habilitado."
        status, leitura = obter_status_xy_para_z(grbl)
        if not status:
            return False, "Z nao habilitado: GRBL sem resposta completa ao '?'; ausencia de Pn em status valido e normal."
        if not status.startswith("<Idle") or leitura.ultimo_status_raw != status or not grbl.posicao_trabalho_confirmada(leitura):
            return False, f"GRBL precisa confirmar Idle e posicao referenciada para habilitar Z ({status})."
        if any(p in pinos_ativos(status) for p in "XY"):
            return False, "Chaves X/Y acionadas: Z fisico nao habilitado."
        MODO_Z_FISICO_HABILITADO = True
        if not inicializar_gpio_z():
            MODO_Z_FISICO_HABILITADO = False
            _desligar_e_liberar_reles_z()
            return False, "Nao foi possivel inicializar fisicamente os reles Z."
        return True, "Z armado em repouso; ciclo pode iniciar fora da area. Pulsos somente em pinos validados."

def ler_status_com_retentativa(grbl, tentativas=3, timeout=0.7):
    status = ""
    for i in range(tentativas):
        status = grbl.ler_status_grbl(timeout=timeout)
        if status:
            break
        registrar_log(f"Sem resposta ao '?' (tentativa {i + 1}/{tentativas})", "aviso")
        time.sleep(0.05)
    return status
    
def consultar_status_para_z(grbl):
    """Teste manual parado: consulta unica com tolerancia de diagnostico.
    Nao exige o campo Pn: ele e omitido quando nenhuma chave esta ativa.
    Nao inicia movimento nem aceita coordenadas antigas.
    """
    with grbl.lock:
        if grbl.ultimo_status_raw.startswith("<Idle|") and grbl._comando_pendente is None:
            if _tipo_operacao != "job" and _tipo_operacao in (None, "manual"):
                status = grbl._status_parado_nolock()
            else:
                # Se a leitura anterior expirou, atualiza com XY parado,
                # sem iniciar sondagem modal no job.
                status = grbl._ler_status_nolock(
                    timeout=TIMEOUT_STATUS_PARADO_S, diagnostico_parado=True)
        else:
            status = grbl._ler_status_nolock(timeout=0.7, prazo_apos_envio=True)
        return status, grbl.capturar_posicao()


def obter_status_xy_para_z(grbl):
    """Reutiliza a publicacao Idle ja confirmada, se ainda valida.
    So consulta USB quando a leitura nao permite confirmar a posicao.
    A reserva exclusiva impede outro movimento durante a fase Z.
    """
    with grbl.lock:
        leitura = grbl.capturar_posicao()
        if (leitura.estado == "IDLE"
                and not grbl._status_pendente
                and grbl._comando_pendente is None
                and grbl.posicao_trabalho_confirmada(leitura)):
            return leitura.ultimo_status_raw, leitura
    return consultar_status_para_z(grbl)


def validar_conexao_fisica_z(alvo_xy=None, teste_eletrico=False):
    modo = obter_modo_z_efetivo()
    if modo == "simulacao" and alvo_xy is None:
        return True, ""
    if modo == "inconsistente":
        return False, "Modo simulado e GRBL fisico inconsistentes; relés Z bloqueados."
    if modo == "desconectado":
        return False, "Bloqueado: GRBL fisico nao conectado."
    if modo == "teste_xy":
        return False, "GPIOs Z nao preparados para esta operacao."
    grbl = globals()["_grbl_global"]
    if not getattr(grbl, "home_xy_referenciado", False):
        return False, "Home XY nao referenciado: Z bloqueado."
    status, leitura = obter_status_xy_para_z(grbl)
    if not status:
        return False, "Z bloqueado: GRBL sem resposta completa ao '?'; nao e necessario existir campo Pn."
    if not status.startswith("<Idle") or leitura.ultimo_status_raw != status:
        return False, f"Bloqueado: GRBL nao confirmou Idle ({status})."
    if any(p in pinos_ativos(status) for p in "XY"):
        return False, "Fim de curso X/Y acionado; Z bloqueado."
    # A confirmacao da grade pertence ao job de plotagem, nao ao teste
    # manual dos GPIOs. O teste manual conserva as checagens de repouso,
    # referencia XY, area e centro nominal do pino.
    plotagem = (_tipo_operacao == "job") or alvo_xy is not None
    if modo != "simulacao" and plotagem and not PINO_REF_CONFIRMADO:
        return False, "Plotagem: confirme a referencia da grade no primeiro pino."
    if not grbl.posicao_trabalho_confirmada(leitura):
        return False, "Z bloqueado: posicao de trabalho nao confirmada."
    x,y = leitura.wpos[:2]
    if alvo_xy is not None and math.hypot(x-alvo_xy[0], y-alvo_xy[1]) > TOL_POSICAO_XY_MM:
        return False, f"Alvo X{alvo_xy[0]:.3f} Y{alvo_xy[1]:.3f}; GRBL X{x:.3f} Y{y:.3f}. Posicao divergente."
    # Teste eletrico isolado nao movimenta o cabeçote: a alimentacao
    # dos atuadores deve estar fisicamente isolada pelo operador.
    # Nao ha sensor de isolamento; este parametro nao comprova isolamento.
    if plotagem or not teste_eletrico:
        if not ponto_na_janela_plotagem(x,y) or desvio_centro_malha_mm(x,y)>TOL_CENTRO_PINO_MM:
            return False, f"Z bloqueado fora da area/centro do pino: X{x:.3f} Y{y:.3f}."
    if abortar_job_evento.is_set():
        return False, "Z bloqueado: operacao abortada."
    return True, ""


@contextmanager
def preparar_teste_manual_z(alvo_xy=None):
    """O clique de teste e a autorizacao explicita, sem etapa de armar.
    Somente testes manuais podem preparar os GPIOs temporariamente.
    O modo de plotagem nao muda ao terminar; simulacao nunca arma GPIO.
    """
    temporario = False
    try:
        if (alvo_xy is None and _tipo_operacao != "job"
                and obter_modo_z_efetivo() == "teste_xy"):
            ok, motivo = habilitar_z_fisico()
            if not ok:
                yield False, motivo
                return
            temporario = True
        yield True, ""
    finally:
        if temporario:
            bloquear_z_fisico("Teste manual Z encerrado; modo de plotagem XY preservado.")


def aguardar_liberacao_z():
    """Intertravamento de Z: pausa nao permite iniciar o proximo pulso."""
    while _job_pausado and not abortar_job_evento.is_set() and sistema_ativo.is_set():
        time.sleep(0.025)
    return sistema_ativo.is_set() and not abortar_job_evento.is_set()


def acionar_eixo_z(nivel_z, pulsos_override=None, on_ms_override=None, off_ms_override=None, alvo_xy=None, teste_eletrico=False):
    info = {"pulsos": 0, "tempo_ms": 0, "pino_gpio": None, "erro": ""}
    try:
        sensor = int(nivel_z)
        if not 1 <= sensor <= NIVEIS_MAX:
            raise ValueError(f"nivel fora de 1-{NIVEIS_MAX}: {sensor}")
        num_batidas = int(pulsos_override) if pulsos_override is not None else obter_pulsos_para_nivel(sensor)
        t_on = float(on_ms_override) / 1000.0 if on_ms_override is not None else TEMPO_ON_Z_S
        t_off = float(off_ms_override) / 1000.0 if off_ms_override is not None else TEMPO_OFF_Z_S
    except (TypeError, ValueError, OverflowError) as exc:
        info["erro"] = f"Parametros de Z invalidos: {exc}"
        return False, info
    info["pino_gpio"] = PINOS_GPIO_Z[sensor - 1]
    if not 1 <= num_batidas <= 500 or not 0.001 <= t_on <= 2.0 or not 0 <= t_off <= 2.0:
        info["erro"] = "Pulsos/tempos Z fora da faixa (1..500, ON 1..2000 ms, OFF 0..2000 ms)."
        return False, info

    t_inicio = time.perf_counter()
    with trava_gpio_z, reservar_pulsos_z(), preparar_teste_manual_z(alvo_xy) as (ok_teste, erro_teste):
        if not ok_teste:
            info["erro"] = erro_teste
            return False, info
        permitido, motivo = validar_conexao_fisica_z(alvo_xy, teste_eletrico=teste_eletrico)
        if not permitido:
            info["erro"] = motivo
            return False, info
        modo = obter_modo_z_efetivo()
        if modo == "completo" and (not GPIO_DISPONIVEL or len(reles_z) != len(PINOS_GPIO_Z)):
            info["erro"] = "GPIO fisico Z nao inicializado: acao bloqueada."
            return False, info
        if modo not in ("simulacao", "completo"):
            info["erro"] = f"Modo Z nao autorizado: {modo}"
            return False, info

        ESTADO_ESTUDIO["z_atual"] = sensor
        try:
            return _acionar_pulsos_z_protegidos(
                sensor, num_batidas, t_on, t_off, info, t_inicio, modo, alvo_xy, teste_eletrico=teste_eletrico
            )
        finally:
            ESTADO_ESTUDIO["z_atual"] = 0


def _acionar_pulsos_z_protegidos(sensor, num_batidas, t_on, t_off, info, t_inicio, modo, alvo_xy=None, teste_eletrico=False):
    """Somente modo COMPLETO possui ramo que chama OutputDevice.on()."""
    pulsos_realizados = 0
    if modo == "simulacao":
        for i in range(num_batidas):
            if not aguardar_liberacao_z():
                break
            if abortar_job_evento.wait(t_on):
                break
            pulsos_realizados += 1
            if i < num_batidas - 1 and abortar_job_evento.wait(t_off):
                break
    elif modo == "completo":
        rele = reles_z[sensor - 1]
        try:
            for i in range(num_batidas):
                if not aguardar_liberacao_z():
                    break
                # Reavalia estado local antes de cada pulso. A consulta USB
                # so ocorre se a posicao ja confirmada deixou de ser valida.
                pronto, motivo = validar_conexao_fisica_z(alvo_xy, teste_eletrico=teste_eletrico)
                if not pronto:
                    info["erro"] = motivo
                    break
                if abortar_job_evento.is_set() or not sistema_ativo.is_set():
                    break
                if _job_pausado:
                    # Nao perder pulsos: aguardar retomada e revalidar.
                    while _job_pausado:
                        if not aguardar_liberacao_z():
                            break
                    if not aguardar_liberacao_z():
                        break
                    pronto, motivo = validar_conexao_fisica_z(alvo_xy, teste_eletrico=teste_eletrico)
                    if not pronto or _job_pausado or abortar_job_evento.is_set():
                        info["erro"] = motivo or "Z interrompido antes do pulso."
                        break
                rele.on()
                try:
                    # Event.wait acorda imediatamente ao clicar Abortar, ao
                    # contrario de time.sleep(t_on), que segurava o rele ligado.
                    interrompeu = abortar_job_evento.wait(t_on)
                finally:
                    rele.off()
                if interrompeu or abortar_job_evento.is_set() or not sistema_ativo.is_set():
                    break
                pulsos_realizados += 1
                if i < num_batidas - 1 and abortar_job_evento.wait(t_off):
                    break
        finally:
            rele.off()
    else:
        info["erro"] = "Modo Z invalido: nenhum pulso realizado."
        return False, info

    info["pulsos"] = pulsos_realizados
    info["tempo_ms"] = int((time.perf_counter() - t_inicio) * 1000)
    if pulsos_realizados != num_batidas:
        info["erro"] = info["erro"] or "Z interrompido antes do fim da sequencia de pulsos."
        return False, info
    return True, info


def acionar_sequencia_cabecote(ate_nivel=8, pulsos_por_pino=None, on_ms=None, off_ms=None):
    ate_nivel = max(1, min(NIVEIS_MAX, int(ate_nivel)))
    registrar_log(
        f"[SEQUENCIA CABECOTE] Acionando pinos na ordem {PINOS_GPIO_Z[:ate_nivel]} "
        f"(ON={(on_ms if on_ms is not None else TEMPO_ON_Z_S*1000):.1f}ms)...",
        "info",
    )
    total_pulsos = 0
    falhou = False
    t0 = time.perf_counter()
    for nv in range(1, ate_nivel + 1):
        if abortar_job_evento.is_set():
            break
        ok, info = acionar_eixo_z(nv, pulsos_override=pulsos_por_pino, on_ms_override=on_ms, off_ms_override=off_ms)
        total_pulsos += info.get("pulsos", 0)
        if not ok:
            falhou = True
        registrar_terminal(
            "Z-SEQ",
            f"Ordem #{nv} -> GPIO {PINOS_GPIO_Z[nv-1]} acionado ({info.get('pulsos', 0)} pulsos, {info.get('tempo_ms', 0)} ms)",
            "ok" if ok else "erro",
        )
        if not ok:
            break
    ESTADO_ESTUDIO["z_atual"] = 0
    dt_ms = int((time.perf_counter() - t0) * 1000)
    sucesso = not falhou and not abortar_job_evento.is_set()
    registrar_log(f"[SEQUENCIA CABECOTE] {('Concluida' if sucesso else 'Interrompida')} ({total_pulsos} pulsos em {dt_ms} ms).", "ok" if sucesso else "erro")
    return sucesso


def testar_reles_um_a_um(tempo_ligado_s=0.5):
    """Simulacao jamais percorre uma lista de objetos reais previamente inicializados."""
    if not (0.01 <= float(tempo_ligado_s) <= 2.0):
        registrar_log("Teste Z rejeitado: tempo fora de 0.01..2.0s.", "erro")
        return False
    with trava_gpio_z, reservar_pulsos_z(), preparar_teste_manual_z() as (ok_teste, erro_teste):
        if not ok_teste:
            registrar_log(f"Teste sequencial Z bloqueado: {erro_teste}", "erro")
            return False
        permitido, erro = validar_conexao_fisica_z()
        if not permitido:
            registrar_log(f"Teste sequencial Z bloqueado: {erro}", "erro")
            return False
        modo = obter_modo_z_efetivo()
        if modo not in ("simulacao", "completo"):
            registrar_log(f"Teste sequencial Z rejeitado: modo {modo}.", "erro")
            return False
        if modo == "completo" and (not GPIO_DISPONIVEL or len(reles_z) != NIVEIS_MAX):
            registrar_log("Teste Z bloqueado: relés fisicos nao inicializados.", "erro")
            return False
        try:
            for i, pino in enumerate(PINOS_GPIO_Z, start=1):
                if not aguardar_liberacao_z():
                    return False
                ESTADO_ESTUDIO["z_atual"] = i
                if modo == "simulacao":
                    registrar_log(f"[TESTE SIMULADO] Z{i} GPIO {pino}: sem energia fisica.", "info")
                    time.sleep(tempo_ligado_s)
                    continue
                pronto, motivo = validar_conexao_fisica_z()
                if not pronto:
                    registrar_log(f"Teste Z interrompido: {motivo}", "erro")
                    return False
                rele = reles_z[i - 1]
                try:
                    rele.on()
                    # Teste manual Z tambem precisa desligar ao receber Abortar.
                    interrompeu = abortar_job_evento.wait(tempo_ligado_s)
                finally:
                    rele.off()
                if interrompeu or abortar_job_evento.is_set() or not sistema_ativo.is_set():
                    return False
                if i < NIVEIS_MAX and abortar_job_evento.wait(0.3):
                    return False
        finally:
            if modo == "completo":
                for rele in reles_z:
                    rele.off()
            ESTADO_ESTUDIO["z_atual"] = 0
        registrar_log(f"Teste sequencial Z ({modo}) concluido.", "ok")
        return True


def perguntar_config_pulsos_interativo():
    print("\n" + "=" * 72)
    print("  CONFIGURAÇÃO DO CABEÇOTE Z — SEQUÊNCIA OFICIAL DOS PINOS (DA IMAGEM)")
    print(f"  Ordem exata de ativação GPIO: {PINOS_GPIO_Z}")
    print("=" * 72)
    try:
        in_on = input(f"  1) Duração do pulso LIGADO em ms [Enter = {TEMPO_ON_Z_S*1000:.1f} ms]: ").strip()
        on_ms = float(in_on.replace(",", ".")) if in_on else TEMPO_ON_Z_S * 1000.0

        in_off = input(f"  2) Intervalo DESLIGADO entre pulsos em ms [Enter = {TEMPO_OFF_Z_S*1000:.1f} ms]: ").strip()
        off_ms = float(in_off.replace(",", ".")) if in_off else TEMPO_OFF_Z_S * 1000.0

        in_pausa = input(f"  3) Pausa antes de acionar Z em ms [Enter = {PAUSA_ANTES_Z_S*1000:.1f} ms]: ").strip()
        pausa_ms = float(in_pausa.replace(",", ".")) if in_pausa else PAUSA_ANTES_Z_S * 1000.0

        atual_str = ",".join(str(obter_pulsos_para_nivel(i + 1)) for i in range(NIVEIS_MAX))
        print("  4) Quantidade de pulsos por nível (Z1 a Z8):")
        print("     - Digite 8 valores separados por vírgula (ex: 1,2,3,4,5,6,7,8 ou 2,4,6,8,10,12,14,16)")
        print(f"     - Ou digite 1 único número (ex: {NUM_PULSOS_Z}) para usar esse nº de pulsos em todos os níveis")
        in_pulsos = input(f"     Pulsos [Enter = manter {atual_str}]: ").strip()

        if in_pulsos:
            partes = [int(x.strip()) for x in in_pulsos.split(",") if x.strip()]
            if len(partes) == 1:
                configurar_parametros_pulsos_z(
                    on_ms=on_ms, off_ms=off_ms, pausa_ms=pausa_ms,
                    num_pulsos_fixo=partes[0], pulsos_por_nivel=[partes[0]] * NIVEIS_MAX, usar_fixo=True
                )
            else:
                while len(partes) < NIVEIS_MAX:
                    partes.append(partes[-1])
                configurar_parametros_pulsos_z(
                    on_ms=on_ms, off_ms=off_ms, pausa_ms=pausa_ms,
                    pulsos_por_nivel=partes[:NIVEIS_MAX], usar_fixo=False
                )
        else:
            configurar_parametros_pulsos_z(on_ms=on_ms, off_ms=off_ms, pausa_ms=pausa_ms)
    except (EOFError, KeyboardInterrupt):
        print("\nMantendo configuração padrão de pulsos.")
    except Exception as e:
        registrar_log(f"Aviso ao ler configuração interativa: {e}. Mantendo valores atuais.", "aviso")
# =============================================================================
# 2. DIAGNÓSTICO DE ALARMES, LIMITES E CONTROLADOR GRBL 1.1 + FUNÇÕES UGS
# =============================================================================
def explicar_alarme(linha):
    codigo = linha.split(":", 1)[1].strip() if ":" in linha else ""
    return f"{linha} = {ALARMES_GRBL.get(codigo, 'codigo fora da tabela, veja a doc do firmware')}"


def explicar_erro_grbl(linha):
    codigo = linha.split(":", 1)[1].strip() if ":" in linha else ""
    desc = ERROS_GRBL.get(codigo, "erro GRBL desconhecido")
    return f"{linha} ({desc})"


def pinos_ativos(status):
    m = RE_PINOS_GRBL.search(status or "")
    return m.group(1) if m else ""


def explicar_pinos(status):
    pinos = pinos_ativos(status)
    fins = "/".join(p for p in pinos if p in "XYZABC")
    outros = "".join(p for p in pinos if p not in "XYZABC")
    texto = ""
    if fins:
        texto += f" | fim de curso acionado: {fins}"
    if outros:
        texto += f" | outras entradas ativas: {outros}"
    return texto


def avaliar_status_para_mover(status):
    if not status:
        return False, "GRBL nao respondeu ao '?'"
    if not status.startswith("<Idle"):
        return False, f"GRBL nao esta Idle para movimento: {status}"
    fins_xy = "/".join(p for p in pinos_ativos(status) if p in "XY")
    if fins_xy and not IGNORAR_FIM_DE_CURSO:
        return False, f"fim de curso {fins_xy} acionado com a maquina parada"
    return True, ""


def fora_dos_limites(x_mm, y_mm):
    return not (math.isfinite(x_mm) and math.isfinite(y_mm) and
                XY_X_MIN-0.000001 <= x_mm <= XY_X_MAX+0.000001 and
                XY_Y_MIN-0.000001 <= y_mm <= XY_Y_MAX+0.000001)


def avisos_referencia_grade():
    return [] if PINO_REF_CONFIRMADO else ["Grade provisoria: o ciclo pode iniciar no Home; confirme o alinhamento no primeiro ponto antes de pulsar Z."]


class PortaSimulada:
    """Simulador fiel ao GRBL 1.1h + todos os comandos e registradores do UGS."""
    TEMPO_MOVIMENTO_S = 0.05

    def __init__(self, papel="grbl"):
        self.papel = papel
        self.fila = deque([("Grbl 1.1h ['$' for help]", 0.0)])
        self.is_open = True
        self.ocupado_ate = 0.0
        self.tipo_movimento = "Run"
        self.estado = "Idle"
        self.perder_proximos_status = 0
        self.atraso_proximo_status_s = 0.0
        self._diag_lock = threading.Lock()
        self._diag_trafego = deque(maxlen=400)
        self._diag_seq = 0
        self._diag_inicio = time.monotonic()
        self._diag_chaves = {"X": "normal", "Y": "normal"}
        self.mpos = [0.0, 0.0, 0.0]
        self.wco = [0.0, 0.0, 0.0]
        self.g28_pos = [0.0, 0.0, 0.0]
        self.g30_pos = [0.0, 0.0, 0.0]
        self.wcs_ativo = "G54"
        self.wcs_offsets = {
            "G54": [0.0, 0.0, 0.0],
            "G55": [0.0, 0.0, 0.0],
            "G56": [0.0, 0.0, 0.0],
            "G57": [0.0, 0.0, 0.0],
            "G58": [0.0, 0.0, 0.0],
            "G59": [0.0, 0.0, 0.0],
        }
        self.modo_distancia = "G90"
        self.unidades = "G21"
        self.feed_atual = FEED_RATE
        self.override_pct = 100
        self.rapid_override_pct = 100
        self.spindle_override_pct = 100
        self.check_mode = False
        # Chaves VIRTUAIS apenas no simulador: testes reproduziveis sem acionar hardware.
        self.home_simulado_x = -3.0
        self.home_simulado_y = -3.0
        self.home_simulado_y_sentido = -1  # mesma orientacao nominal da bancada
        self.home_simulado_y_oposto = None  # outra chave Y, somente no simulador
        self.settings = {
            0: ("10", "Step pulse time, microseconds"),
            1: ("25", "Step idle delay, milliseconds"),
            2: ("0", "Step pulse invert, mask"),
            3: ("0", "Step direction invert, mask"),
            4: ("0", "Invert step enable pin, boolean"),
            5: ("0", "Invert limit pins, boolean"),
            6: ("0", "Invert probe pin, boolean"),
            10: ("1", "Status report options, mask"),
            11: ("0.010", "Junction deviation, millimeters"),
            12: ("0.002", "Arc tolerance, millimeters"),
            13: ("0", "Report in inches, boolean"),
            20: ("0", "Soft limits enable, boolean"),
            21: ("0", "Hard limits enable, boolean"),
            22: ("0", "Homing cycle enable, boolean"),
            23: ("3", "Homing direction invert, mask"),
            24: ("25.000", "Homing locate feed rate, mm/min"),
            25: ("500.000", "Homing search seek rate, mm/min"),
            26: ("250", "Homing switch debounce delay, ms"),
            27: ("2.000", "Homing switch pull-off distance, mm"),
            30: ("1000", "Maximum spindle speed, RPM"),
            31: ("0", "Minimum spindle speed, RPM"),
            32: ("0", "Laser-mode enable, boolean"),
            100: ("80.000", "X-axis travel resolution, step/mm"),
            101: ("80.000", "Y-axis travel resolution, step/mm"),
            102: ("80.000", "Z-axis travel resolution, step/mm"),
            110: ("2000.000", "X-axis maximum rate, mm/min"),
            111: ("2000.000", "Y-axis maximum rate, mm/min"),
            112: ("1000.000", "Z-axis maximum rate, mm/min"),
            120: ("100.000", "X-axis acceleration, mm/sec^2"),
            121: ("100.000", "Y-axis acceleration, mm/sec^2"),
            122: ("50.000", "Z-axis acceleration, mm/sec^2"),
            130: ("297.000", "X-axis maximum travel, millimeters"),
            131: ("297.000", "Y-axis maximum travel, millimeters"),
            132: ("50.000", "Z-axis maximum travel, millimeters"),
        }

    def configurar_chaves_bancada(self, recuo=5.0, extensao_y=297.0):
        """Chaves virtuais iguais a bancada: X e Y no canto A (lado negativo)
        e chave 2 de Y na borda C/D (lado positivo). Somente simulador.
        Copia tambem a configuracao da placa: $3=3, $20=$21=$22=0."""
        for numero, valor in ((3, "3"), (20, "0"), (21, "0"), (22, "0")):
            self.settings[numero] = (valor, self.settings[numero][1])
        self.home_simulado_x = float(self.mpos[0]) - 3.0
        self.home_simulado_y = float(self.mpos[1]) - 3.0
        self.home_simulado_y_sentido = -1
        # A fica 'recuo' mm depois do ponto onde a busca parou (ate um trecho
        # alem da chave 1). A chave 2 comuta alguns mm depois do Y nominal de
        # C/D; com o recuo de 15 mm o cabecote volta para dentro da malha.
        self.home_simulado_y_oposto = (
            self.home_simulado_y + float(recuo) + float(extensao_y) + 5.0
        )

    def _diag_registrar(self, direcao, mensagem):
        with self._diag_lock:
            self._diag_seq += 1
            self._diag_trafego.append({
                "seq": self._diag_seq,
                "t": round(time.monotonic() - self._diag_inicio, 3),
                "direcao": direcao, "texto": str(mensagem)[:500],
            })

    def pinos_virtuais(self):
        y_chave_ativa = (
            self.mpos[1] <= self.home_simulado_y
            if self.home_simulado_y_sentido < 0
            else self.mpos[1] >= self.home_simulado_y
        )
        y_oposto_ativo = (
            self.home_simulado_y_oposto is not None and
            (self.mpos[1] <= self.home_simulado_y_oposto
             if self.home_simulado_y_sentido > 0
             else self.mpos[1] >= self.home_simulado_y_oposto)
        )
        natural = (
            ("X" if (self.mpos[0] <= self.home_simulado_x if getattr(self,"home_simulado_x_sentido",-1)<0 else self.mpos[0] >= self.home_simulado_x) else "") +
            ("Y" if (y_chave_ativa or y_oposto_ativo) else "")
        )
        with self._diag_lock:
            modos = dict(self._diag_chaves)
        return "".join(e for e in ("X", "Y") if
                       modos[e] == "acionada" or
                       (modos[e] == "normal" and e in natural))

    def diagnostico(self):
        pinos = self.pinos_virtuais()
        with self._diag_lock:
            return {
                "chaves": dict(self._diag_chaves),
                "pinos_virtuais": pinos,
                "perder_status": self.perder_proximos_status,
                "atraso_status_s": self.atraso_proximo_status_s,
                "trafego": list(self._diag_trafego),
            }

    def configurar_diagnostico(self, acao, valor=None, eixo=None):
        """Injeta falhas somente nesta instancia de porta virtual."""
        with self._diag_lock:
            if acao == "chave" and eixo in ("X", "Y") and valor in ("normal", "livre", "acionada"):
                self._diag_chaves[eixo] = valor
            elif acao == "perder_status" and type(valor) is int and 1 <= valor <= 5:
                self.perder_proximos_status = valor
            elif acao == "atrasar_status" and type(valor) in (int, float) and 0.1 <= valor <= 3:
                self.atraso_proximo_status_s = float(valor)
            elif acao == "normalizar":
                self._diag_chaves = {"X": "normal", "Y": "normal"}
                self.perder_proximos_status = 0
                self.atraso_proximo_status_s = 0.0
            elif acao == "limpar":
                self._diag_trafego.clear()
                return
            else:
                raise ValueError("Falha virtual desconhecida ou valor invalido.")
        self._diag_registrar("SIM", f"{acao}: {eixo or ''} {valor if valor is not None else ''}".strip())

    def write(self, dados):
        agora = time.perf_counter()
        rotulo = {b"\x18": "Ctrl+X", b"\x85": "0x85 (cancelar Jog)"}.get(dados)
        self._diag_registrar("TX", rotulo or dados.decode("ascii", errors="backslashreplace").strip())
        if dados == b"?":
            with self._diag_lock:
                perder = self.perder_proximos_status > 0
                if perder:
                    self.perder_proximos_status -= 1
            if perder:
                self._diag_registrar("SIM", "Resposta ? descartada (falha virtual)")
                return
            if self.check_mode:
                self.estado = "Check"
            elif self.estado not in ("Hold", "Alarm", "Sleep"):
                self.estado = self.tipo_movimento if agora < self.ocupado_ate else "Idle"
            wx = self.mpos[0] - self.wco[0]
            wy = self.mpos[1] - self.wco[1]
            wz = self.mpos[2] - self.wco[2]
            fs = int(self.feed_atual * self.override_pct / 100.0) if self.estado in ("Run", "Jog") else 0
            pn_simulado = self.pinos_virtuais()
            campo_pn = f"|Pn:{pn_simulado}" if pn_simulado else ""
            status = (
                f"<{self.estado}|MPos:{self.mpos[0]:.3f},{self.mpos[1]:.3f},{self.mpos[2]:.3f}|"
                f"WPos:{wx:.3f},{wy:.3f},{wz:.3f}|WCO:{self.wco[0]:.3f},{self.wco[1]:.3f},{self.wco[2]:.3f}|"
                f"FS:{fs},0|Ov:{self.override_pct},{self.rapid_override_pct},{self.spindle_override_pct}{campo_pn}>"
            )
            with self._diag_lock:
                atraso = self.atraso_proximo_status_s
                self.atraso_proximo_status_s = 0.0
            if atraso:
                self._diag_registrar("SIM", f"Resposta ? atrasada em {atraso:g} s")
            self.fila.append((status, agora+atraso if atraso else 0.0))
            return
        if dados == b"!":
            self.estado = "Hold"
            self.ocupado_ate = 0.0
            return
        if dados == b"~":
            self.estado = "Check" if self.check_mode else "Idle"
            return
        if dados == b"\x85":
            self.ocupado_ate = 0.0
            if self.estado == "Jog":
                self.estado = "Idle"
            return
        if dados == b"\x90":
            self.override_pct = 100
            return
        if dados == b"\x91":
            self.override_pct = min(200, self.override_pct + 10)
            return
        if dados == b"\x92":
            self.override_pct = max(10, self.override_pct - 10)
            return
        if dados == b"\x93":
            self.override_pct = min(200, self.override_pct + 1)
            return
        if dados == b"\x94":
            self.override_pct = max(10, self.override_pct - 1)
            return
        if dados == b"\x95":
            self.rapid_override_pct = 100
            return
        if dados == b"\x96":
            self.rapid_override_pct = 50
            return
        if dados == b"\x97":
            self.rapid_override_pct = 25
            return
        if dados == b"\x18":
            self.fila.clear()
            self.check_mode = False
            self.estado = "Idle"
            self.ocupado_ate = 0.0
            self.fila.append(("Grbl 1.1h ['$' for help]", 0.0))
            return

        for linha in dados.decode(errors="ignore").splitlines():
            texto = linha.strip()
            if not texto:
                continue
            up = texto.upper()

            if up == "$":
                self.fila.append(("[HLP:$$ $# $G $I $N $x=val $Nx=line $J=line $SLP $C $X $H ~ ! ? ctrl-x]", 0.0))
                self.fila.append(("ok", 0.0))
                continue
            if up == "$$":
                for k in sorted(self.settings.keys()):
                    val, desc = self.settings[k]
                    self.fila.append((f"${k}={val} ({desc})", 0.0))
                self.fila.append(("ok", 0.0))
                continue
            if up == "$#":
                for wcs_k in ("G54", "G55", "G56", "G57", "G58", "G59"):
                    v = self.wcs_offsets[wcs_k]
                    self.fila.append((f"[{wcs_k}:{v[0]:.3f},{v[1]:.3f},{v[2]:.3f}]", 0.0))
                self.fila.append((f"[G28:{self.g28_pos[0]:.3f},{self.g28_pos[1]:.3f},{self.g28_pos[2]:.3f}]", 0.0))
                self.fila.append((f"[G30:{self.g30_pos[0]:.3f},{self.g30_pos[1]:.3f},{self.g30_pos[2]:.3f}]", 0.0))
                self.fila.append(("[G92:0.000,0.000,0.000]", 0.0))
                self.fila.append(("[TLO:0.000]", 0.0))
                self.fila.append(("[PRB:0.000,0.000,0.000:0]", 0.0))
                self.fila.append(("ok", 0.0))
                continue
            if up == "$G":
                self.fila.append((f"[GC:G0 {self.wcs_ativo} G17 {self.unidades} {self.modo_distancia} G94 M5 M9 T0 F{self.feed_atual:g} S0]", 0.0))
                self.fila.append(("ok", 0.0))
                continue
            if up == "$I":
                self.fila.append(("[VER:1.1h.20190825:SMART_MATRIX_EESC_USP]", 0.0))
                self.fila.append(("[OPT:V,15,128]", 0.0))
                self.fila.append(("ok", 0.0))
                continue
            if up == "$N":
                self.fila.append(("$N0=G21 G90", 0.0))
                self.fila.append(("$N1=", 0.0))
                self.fila.append(("ok", 0.0))
                continue
            if up == "$X":
                self.estado = "Idle"
                self.fila.append(("[MSG:Caution: Unlocked]", 0.0))
                self.fila.append(("ok", 0.0))
                continue
            if up == "$C":
                self.check_mode = not self.check_mode
                self.estado = "Check" if self.check_mode else "Idle"
                self.fila.append((f"[MSG:Check Mode {'Enabled' if self.check_mode else 'Disabled'}]", 0.0))
                self.fila.append(("ok", 0.0))
                continue
            if up == "$SLP":
                self.estado = "Sleep"
                self.fila.append(("[MSG:Sleeping]", 0.0))
                self.fila.append(("ok", 0.0))
                continue
            if up == "$H":
                self.mpos = [0.0, 0.0, 0.0]
                self.wco = [0.0, 0.0, 0.0]
                self.estado = "Idle"
                self.ocupado_ate = agora + 0.1
                self.fila.append(("ok", self.ocupado_ate))
                continue

            m_set = re.match(r"^\$(\d+)\s*=\s*(-?[\d.]+)$", up)
            if m_set:
                cod = int(m_set.group(1))
                val = m_set.group(2)
                desc = self.settings.get(cod, ("", "Custom GRBL setting"))[1]
                self.settings[cod] = (val, desc)
                self.fila.append(("ok", 0.0))
                continue

            if up in ("G54", "G55", "G56", "G57", "G58", "G59"):
                self.wcs_ativo = up
                self.wco = list(self.wcs_offsets[up])
                self.fila.append(("ok", 0.0))
                continue

            if "G90" in up and not up.startswith("$J="):
                self.modo_distancia = "G90"
            if "G91" in up and not up.startswith("$J="):
                self.modo_distancia = "G91"
            if "G20" in up:
                self.unidades = "G20"
            if "G21" in up:
                self.unidades = "G21"

            if up == "G28.1":
                self.g28_pos = list(self.mpos)
                self.fila.append(("ok", 0.0))
                continue
            if up == "G28":
                self.mpos = list(self.g28_pos)
                self.ocupado_ate = agora + self.TEMPO_MOVIMENTO_S
                self.fila.append(("ok", 0.0))
                continue
            if up == "G30.1":
                self.g30_pos = list(self.mpos)
                self.fila.append(("ok", 0.0))
                continue
            if up == "G30":
                self.mpos = list(self.g30_pos)
                self.ocupado_ate = agora + self.TEMPO_MOVIMENTO_S
                self.fila.append(("ok", 0.0))
                continue

            if up.startswith(("G10 P0 L20", "G10 L20 P0", "G10 L20 P1", "G92")):
                mx = re.search(r"X(-?[\d.]+)", up)
                my = re.search(r"Y(-?[\d.]+)", up)
                mz = re.search(r"Z(-?[\d.]+)", up)
                if mx:
                    self.wco[0] = self.mpos[0] - float(mx.group(1))
                if my:
                    self.wco[1] = self.mpos[1] - float(my.group(1))
                if mz:
                    self.wco[2] = self.mpos[2] - float(mz.group(1))
                self.wcs_offsets[self.wcs_ativo] = list(self.wco)
                self.fila.append(("ok", 0.0))
                continue

            if up.startswith("$J="):
                self.tipo_movimento = "Jog"
                corpo_jog = up[3:]
                inc = "G91" in corpo_jog or (self.modo_distancia == "G91" and "G90" not in corpo_jog)
                mx = re.search(r"X(-?[\d.]+)", corpo_jog)
                my = re.search(r"Y(-?[\d.]+)", corpo_jog)
                mz = re.search(r"Z(-?[\d.]+)", corpo_jog)
                mf = re.search(r"F([\d.]+)", corpo_jog)
                if mf:
                    self.feed_atual = float(mf.group(1))
                if mx:
                    v = float(mx.group(1))
                    self.mpos[0] = (self.mpos[0] + v) if inc else (v + self.wco[0])
                if my:
                    v = float(my.group(1))
                    self.mpos[1] = (self.mpos[1] + v) if inc else (v + self.wco[1])
                if mz:
                    v = float(mz.group(1))
                    self.mpos[2] = (self.mpos[2] + v) if inc else (v + self.wco[2])
                self.ocupado_ate = max(agora, self.ocupado_ate) + self.TEMPO_MOVIMENTO_S
                self.fila.append(("ok", 0.0))
                continue

            if re.search(r"\bG0?[01]\b", up):
                self.tipo_movimento = "Run"
                mx = re.search(r"X(-?[\d.]+)", up)
                my = re.search(r"Y(-?[\d.]+)", up)
                mz = re.search(r"Z(-?[\d.]+)", up)
                mf = re.search(r"F([\d.]+)", up)
                if mx or my or mz:
                    inc = "G91" in up or (self.modo_distancia == "G91" and "G90" not in up)
                    if mx:
                        v = float(mx.group(1))
                        self.mpos[0] = (self.mpos[0] + v) if inc else (v + self.wco[0])
                    if my:
                        v = float(my.group(1))
                        self.mpos[1] = (self.mpos[1] + v) if inc else (v + self.wco[1])
                    if mz:
                        v = float(mz.group(1))
                        self.mpos[2] = (self.mpos[2] + v) if inc else (v + self.wco[2])
                    if mf:
                        self.feed_atual = float(mf.group(1))
                    self.ocupado_ate = max(agora, self.ocupado_ate) + self.TEMPO_MOVIMENTO_S

            liberar_em = self.ocupado_ate if up.startswith("G4") else 0.0
            self.fila.append(("ok", liberar_em))

    def readline(self):
        if self.fila:
            texto, liberar_em = self.fila[0]
            espera = liberar_em - time.perf_counter()
            if espera > TIMEOUT_LEITURA_SERIAL_S:
                time.sleep(TIMEOUT_LEITURA_SERIAL_S)
                return b""
            if espera > 0:
                time.sleep(espera)
            self.fila.popleft()
            self._diag_registrar("RX", texto)
            return (texto + "\r\n").encode()
        time.sleep(TIMEOUT_LEITURA_SERIAL_S)
        return b""

    def reset_input_buffer(self):
        self.fila.clear()

    def close(self):
        self.is_open = False


@dataclass(frozen=True)
class EstadoPosicaoGRBL:
    """Uma publicacao indivisivel; vetores em tuplas, nunca alterados in-place."""
    revisao: int = 0
    sessao: int = 0
    sincronizada: bool = False
    estado: str = "SEM REFERENCIA"
    mpos: tuple = (0.0, 0.0, 0.0)
    wpos_grbl: tuple = (0.0, 0.0, 0.0)
    wpos: tuple = (0.0, 0.0, 0.0)
    wco: tuple = (0.0, 0.0, 0.0)
    mpos_valido: bool = False
    wpos_valido: bool = False
    wco_valido: bool = False
    status_valido: bool = False
    ultimo_status_ts: object = None
    ultimo_status_raw: str = ""
    pinos_pn: str = ""
    home_xy_referenciado: bool = False
    wco_home_xy: object = None

    def recente(self, max_idade=3.0, agora=None):
        agora = time.monotonic() if agora is None else agora
        return (self.sincronizada and self.status_valido
                and self.ultimo_status_ts is not None
                and 0 <= agora - self.ultimo_status_ts <= max_idade)

    def trabalho_confirmado(self, agora=None):
        return self.home_xy_referenciado and self.wpos_valido and self.wco_valido and self.recente(agora=agora)


class ControladorGRBL:
    """Controlador GRBL 1.1 completo com todas as funções do UGS + Calibração de Home + Console Serial."""

    def __init__(self):
        self.ser = None
        self.lock = threading.Lock()
        self._write_lock = threading.Lock()  # nao aguarda respostas seriais
        self._rx_buffer = bytearray()
        self._serial_epoch = 0
        self._serial_sincronizada = False
        self._aguarda_banner = False
        # Uma sessao incerta exige reset/banner, mesmo se a porta for reaberta.
        self._exige_banner_reset = False
        self._inicio_sem_banner_permitido = False
        self._reset_sem_banner_permitido = False
        self._comando_pendente = None
        self._status_pendente = False
        self._faltas_status = 0
        self._ultimo_envio_status = None
        self._status_seq = 0
        self.erro_serial = "Conecte ao GRBL."
        self._estado_lock = threading.RLock()
        self._posicao = EstadoPosicaoGRBL()
        self.wcs_ativo = "G54"
        self.feed_override = 100
        self.rapid_override = 100
        self.spindle_override = 100
        self.fs_atual = [0.0, 0.0]
        self.porta_atual = PORTA_GRBL
        self.conexao_real = False
        self.modo_simulacao = False
        # Referencia XY eh valida somente ate reset, alarme ou reconexao da USB.
        self.home_xy_estado = {
            "ativo": False, "concluido": False, "fase": "Nao referenciado",
            "eixo": "", "erro": "", "passos": 0,
        }
        self.config_eeprom = {}
        self.estado_parser = "G0 G54 G17 G21 G90 G94"

    def listar_portas_disponiveis(self):
        portas = ["/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyUSB0", "SIMULADO"]
        if serial is not None and hasattr(serial, "tools"):
            try:
                for p in serial.tools.list_ports.comports():
                    if p.device not in portas:
                        portas.insert(0, p.device)
            except Exception:
                pass
        return portas

    def conectar(self, porta=None, baud=None):
        global SIMULADO, PINO_REF_CONFIRMADO
        PINO_REF_CONFIRMADO=False
        self._assinatura_home_xy=None
        porta = (porta or PORTA_GRBL).strip()
        baud = baud or BAUD
        bloquear_z_fisico("Troca/reconexao da porta GRBL")
        self.invalidar_home_xy("Conexao USB reiniciada")
        self._atualizar_posicao(estado="SEM REFERENCIA", ultimo_status_raw="", pinos_pn="")
        with self.lock:
            with self._write_lock:
                # Nao perder a informacao de uma transacao incerta ao reconectar.
                self._exige_banner_reset = (self._exige_banner_reset
                    or self._comando_pendente is not None or self._status_pendente)
                self._inicio_sem_banner_permitido = not self._exige_banner_reset
                self._reset_sem_banner_permitido = False
                self._serial_epoch += 1
                self._serial_sincronizada = False
                self._aguarda_banner = True
                self._comando_pendente = None
                self._status_pendente = False
                self._faltas_status = 0
                self.erro_serial = "Aguardando banner de inicializacao GRBL."
                self._rx_buffer.clear()
                self.config_eeprom = {}
                self._invalidar_leitura_posicao(descartar_wco=True, estado="SEM REFERENCIA")
            if self.ser and getattr(self.ser, "is_open", False):
                try:
                    self.ser.close()
                except Exception:
                    pass

            self.conexao_real = False
            self.modo_simulacao = False
            if porta.upper() == "SIMULADO" or SIMULADO:
                self.porta_atual = "SIMULADO"
                self.modo_simulacao = True
                self.ser = PortaSimulada("grbl")
                registrar_log("Conexao GRBL em Modo Simulado (UGS Ready).", "info")
            elif serial is None:
                self.ser = None
                self.porta_atual = "DESCONECTADO"
                registrar_log("pyserial ausente: conexao fisica indisponivel. Sem fallback para simulacao.", "erro")
                return False
            else:
                candidatas = [porta]
                for p_alt in ("/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyACM2", "/dev/ttyUSB0", "/dev/ttyUSB1"):
                    if p_alt not in candidatas and os.path.exists(p_alt):
                        candidatas.append(p_alt)
                conectou_real = False
                ultimo_erro = ""
                for p_tentativa in candidatas:
                    try:
                        try:
                            self.ser = serial.Serial(p_tentativa, baud, timeout=TIMEOUT_LEITURA_SERIAL_S, write_timeout=0.3, exclusive=True)
                        except TypeError:
                            self.ser = serial.Serial(p_tentativa, baud, timeout=TIMEOUT_LEITURA_SERIAL_S, write_timeout=0.3)
                        self.porta_atual = p_tentativa
                        self.conexao_real = True
                        conectou_real = True
                        if p_tentativa != porta:
                            registrar_log(f"Porta {porta} mudou para {p_tentativa}! Conectado automaticamente em {p_tentativa}.", "ok")
                        else:
                            registrar_log(f"Porta serial {p_tentativa} aberta ({baud} bps).", "ok")
                        registrar_terminal("SYS", f"Conectado em {p_tentativa} @ {baud} bps", "ok")
                        break
                    except Exception as e:
                        ultimo_erro = str(e)
                if not conectou_real:
                    self.porta_atual = "DESCONECTADO"
                    self.ser = None
                    self.conexao_real = False
                    registrar_log(f"Porta GRBL indisponivel ({ultimo_erro}). JOB BLOQUEADO; reconecte ou execute --simulado.", "erro")
                    registrar_terminal("SYS", "Falha USB: nenhum movimento sera simulado automaticamente.", "erro")
                    return False

            t0 = time.perf_counter()
            sincronizou = self._aguardar_grbl_pronto_nolock(TIMEOUT_BOOT_GRBL_S, interromper_se_abortado=True)
            if not sincronizou and self._inicio_sem_banner_permitido and not operacao_cancelada():
                registrar_log("Sem banner de partida; consultando GRBL ja inicializado (? e $G).", "info")
                sincronizou = self._sincronizar_inicio_sem_banner_nolock()
            self._inicio_sem_banner_permitido = False
            if not sincronizou:
                if self._aguarda_banner:
                    self.erro_serial = "Comunicacao GRBL nao confirmada. Confira alimentacao/USB; use Reiniciar GRBL."
                registrar_log(self.erro_serial, "aviso")
                return False
            registrar_log(f"GRBL sincronizado em {time.perf_counter() - t0:.2f}s.", "ok")

        status_grbl = self.preparar_grbl()
        registrar_log(f"Status do GRBL: {status_grbl or 'sem resposta'}{explicar_pinos(status_grbl)}", "info")
        pronto, motivo = avaliar_status_para_mover(status_grbl)
        if not pronto:
            registrar_log(f"ATENCAO: {motivo}. Do jeito que esta, a trajetoria nao vai comecar.", "aviso")
            if "fim de curso" in motivo:
                registrar_log(DICA_FIM_DE_CURSO, "aviso")
        return bool(pronto and status_grbl.startswith("<Idle"))

    def _ler_linha_nolock(self, limite, interromper_se_abortado=False):
        """Preserva bytes parciais e separa todas as linhas LF/CRLF."""
        while sistema_ativo.is_set() and time.perf_counter() < limite:
            if interromper_se_abortado and operacao_cancelada():
                return ""
            separador = self._rx_buffer.find(b"\n")
            if separador >= 0:
                dados = bytes(self._rx_buffer[:separador])
                del self._rx_buffer[:separador+1]
                linha = dados.decode("utf-8", errors="strict").strip()
                if linha:
                    return linha
                continue
            dados = self.ser.readline()
            if dados:
                self._rx_buffer.extend(dados)
                if len(self._rx_buffer) > 16384:
                    self._rx_buffer.clear()
                    raise ValueError("Buffer serial excedeu 16 KiB sem processamento.")
        return ""

    def _falha_protocolo_nolock(self, motivo, epoch=None):
        """Confirmacao incerta bloqueia novos comandos ate reset/banner."""
        with self._write_lock:
            if epoch is not None and epoch != self._serial_epoch:
                return
            self._serial_sincronizada = False
            self._aguarda_banner = False
            self._exige_banner_reset = True
            self._inicio_sem_banner_permitido = False
            self._reset_sem_banner_permitido = False
            self._comando_pendente = None
            self._status_pendente = False
            self.erro_serial = str(motivo)
            self.invalidar_home_xy(self.erro_serial, estado_grbl="SERIAL DESSINCRONIZADA")
        registrar_log(self.erro_serial + " Use Reiniciar GRBL e refaca Home.", "erro")

    def _registrar_banner_nolock(self, linha, epoch):
        with self._write_lock:
            if epoch != self._serial_epoch or not (self._aguarda_banner or self._serial_sincronizada):
                return False
            self._serial_epoch += 1
            self._serial_sincronizada = True
            self._aguarda_banner = False
            self._exige_banner_reset = False
            self._inicio_sem_banner_permitido = False
            self._reset_sem_banner_permitido = False
            self._comando_pendente = None
            self._status_pendente = False
            self._faltas_status = 0
            self.config_eeprom = {}
            self.estado_parser = ""
            self.erro_serial = ""
            self.invalidar_home_xy("GRBL inicializado/reiniciado; execute Home.", estado_grbl="RESET")
        registrar_terminal("RX", linha, "ok")
        return True

    def _aguardar_grbl_pronto_nolock(self, timeout=TIMEOUT_BOOT_GRBL_S, interromper_se_abortado=False):
        """Banner delimita nova sessao, sem comandos de teste."""
        if self._serial_sincronizada:
            return True
        if not self._aguarda_banner or not self.ser:
            return False
        epoch = self._serial_epoch
        limite = time.perf_counter() + timeout
        try:
            while sistema_ativo.is_set() and time.perf_counter() < limite:
                if epoch != self._serial_epoch or (interromper_se_abortado and operacao_cancelada()):
                    return False
                linha = self._ler_linha_nolock(limite, interromper_se_abortado=interromper_se_abortado)
                if not linha:
                    break
                if linha.startswith("Grbl "):
                    return self._registrar_banner_nolock(linha, epoch)
                # Status nao e ACK; um report espontaneo nao prova nem
                # invalida a sincronizacao de comandos de linha.
                if linha == "ok" or linha.startswith(("error:", "[GC:", "$")):
                    self._inicio_sem_banner_permitido = False
                    self._reset_sem_banner_permitido = False
                    self._exige_banner_reset = True
                registrar_terminal("RX", "Antes do banner (ignorado): " + linha, "aviso")
        except Exception as exc:
            self._falha_protocolo_nolock("Falha ao aguardar banner: " + str(exc), epoch)
        return False

    def _sondar_sessao_nolock(self, epoch, origem, timeout=2.5, cancelar_jog=False):
        """Uma rotina para inicio, reset sem ACK incerto e perda de report.

        Nenhum report intermediario publica posicao. $G tem resposta
        identificavel seguida de ok; status intercalado nao e ACK.
        Dois reports parados na recuperacao, um na abertura inicial.
        Nunca reenvia comandos de movimento.
        """
        inicio = origem == "inicio"
        reset = origem == "reset"
        if self._exige_banner_reset or self._comando_pendente is not None:
            return False
        self._serial_sincronizada = False
        self.invalidar_home_xy("Diagnostico serial; novo Home necessario.", estado_grbl="RECUPERANDO SERIAL")
        fase = "status"
        modal_confirmado = False
        def verificar():
            if (epoch != self._serial_epoch or operacao_cancelada()
                    or _paradas_em_curso or self._exige_banner_reset):
                raise RuntimeError("Diagnostico interrompido.")
        def enviar(dados):
            with self._write_lock:
                verificar()
                if dados == b"?":
                    self._ultimo_envio_status = time.perf_counter()
                    self._status_seq += 1
                elif dados == b"$G\n":
                    self._comando_pendente = "$G"
                n = self.ser.write(dados)
                if n is not None and n != len(dados):
                    raise OSError("Escrita parcial no diagnostico.")
            registrar_terminal("TX", repr(dados) + " (diagnostico)", "cmd")
        def receber(limite):
            verificar()
            linha = self._ler_linha_nolock(limite, interromper_se_abortado=True)
            verificar()
            if not linha:
                raise TimeoutError("Sem resposta completa na fase " + fase)
            registrar_terminal("RX", "Diagnostico: " + linha, "info")
            if linha.startswith("Grbl "):
                if self._registrar_banner_nolock(linha,epoch):
                    raise InterruptedError("Banner recebido; consulte status novamente.")
                raise RuntimeError("Reset inesperado durante diagnostico.")
            return linha
        def validar_status(linha):
            if not (linha.startswith(("<Idle|","<Alarm|")) and linha.endswith(">")):
                raise ValueError("Estado parado nao confirmado: " + linha)
            estado = linha[1:].split("|",1)[0].upper()
            if cancelar_jog and estado != "IDLE":
                raise ValueError("Jog cancelado sem Idle: " + linha)
            campos = {}
            for campo in linha[1:-1].split("|")[1:]:
                if ":" in campo:
                    nome,valor = campo.split(":",1)
                    if nome in campos:
                        raise ValueError("Campo duplicado no status.")
                    campos[nome] = valor
            mp = self._vetor_status(campos,"MPos")
            wp = self._vetor_status(campos,"WPos")
            wc = self._vetor_status(campos,"WCO")
            if mp is None and wp is None:
                raise ValueError("Status sem coordenadas.")
            if mp is not None and wp is not None and wc is not None and any(
                    abs(mp[k]-wp[k]-wc[k])>0.01 for k in range(3)):
                raise ValueError("Coordenadas incoerentes.")
            return estado,mp,wp
        def consultar_status(tentativas=1):
            # Apenas sondagem sem movimento autorizado. Cada tentativa tem
            # prazo proprio, contado apos escrever '?'. Reports anteriores
            # nunca confirmam posicao de movimento.
            for tentativa in range(tentativas):
                verificar()
                if self._ultimo_envio_status is not None:
                    time.sleep(max(0.0,STATUS_INTERVALO_MIN_S-(time.perf_counter()-self._ultimo_envio_status)))
                enviar(b"?")
                limite = time.perf_counter()+timeout
                try:
                    while True:
                        linha = receber(limite)
                        if linha.startswith("<"):
                            return linha,validar_status(linha)
                        if linha.startswith(("ALARM:","[MSG:")):
                            continue
                        raise RuntimeError("Resposta inesperada ao '?': " + linha)
                except TimeoutError:
                    if tentativa+1 >= tentativas:
                        raise
                    # Nao repetir um comando de linha. Somente '?' realtime.
                    # Drena respostas atrasadas sem publicar antes de tentar.
                    registrar_log(f"Diagnostico parado: status {tentativa+1}/{tentativas} sem resposta; nova consulta.", "aviso")
                    fim = time.perf_counter()+JANELA_STATUS_ATRASADO_S
                    while time.perf_counter()<fim:
                        verificar()
                        linha = self._ler_linha_nolock(fim,interromper_se_abortado=True)
                        if not linha:
                            break
                        if linha.startswith("Grbl ") and self._registrar_banner_nolock(linha,epoch):
                            raise InterruptedError("Reset durante diagnostico.")
                        if linha.startswith("<"):
                            validar_status(linha)
                        elif not linha.startswith(("ALARM:","[MSG:")):
                            raise RuntimeError("Dados inesperados na espera: " + linha)
                    if self._rx_buffer:
                        raise RuntimeError("Report parcial na espera; nao repetir consulta.")
            raise TimeoutError("Sem status no diagnostico.")
        try:
            if cancelar_jog:
                enviar(b"\x85")
                registrar_log("Home: leitura perdida; Jog Cancel enviado. Busca interrompida.", "aviso")
            if not inicio:
                # Drenagem limitada, apenas de reports/mensagens. Um ACK
                # inesperado nesta fronteira continua sendo falha de protocolo.
                fim = time.perf_counter()+1.0
                silencio = time.perf_counter()+0.25
                while time.perf_counter()<silencio:
                    verificar()
                    if time.perf_counter()>=fim:
                        raise TimeoutError("Sem silencio serial.")
                    linha = self._ler_linha_nolock(min(fim,silencio), interromper_se_abortado=True)
                    if not linha:
                        continue
                    registrar_terminal("RX","Diagnostico: descartado " + linha,"aviso")
                    if linha.startswith("Grbl ") and self._registrar_banner_nolock(linha,epoch):
                        return True
                    if not linha.startswith(("<","ALARM:","[MSG:")):
                        raise RuntimeError("Linha inesperada antes do diagnostico: " + linha)
                    silencio = time.perf_counter()+0.25
            if self._rx_buffer:
                raise RuntimeError("Dados parciais antes do diagnostico.")
            if inicio:
                ultimo,amostra = consultar_status()
            # Sondagem de linha tem ACK proprio. Status pode chegar antes
            # ou depois do [GC:...] sem pertencer a este comando.
            fase = "modal"
            enviar(b"$G\n")
            limite = time.perf_counter()+timeout
            modal = None
            while True:
                linha = receber(limite)
                if linha.startswith("<") or linha.startswith(("ALARM:","[MSG:")):
                    continue
                if linha.startswith("[GC:") and linha.endswith("]") and modal is None:
                    modos = linha[4:-1].split()
                    if not (sum(v in ("G54","G55","G56","G57","G58","G59") for v in modos)==1
                            and sum(v in ("G20","G21") for v in modos)==1
                            and sum(v in ("G90","G91") for v in modos)==1):
                        raise ValueError("$G incompleto.")
                    modal = linha[4:-1]
                    continue
                if linha == "ok" and modal is not None:
                    with self._write_lock:
                        verificar()
                        if self._comando_pendente != "$G":
                            raise RuntimeError("Consulta modal interrompida.")
                        self._comando_pendente = None
                        modal_confirmado = True
                    break
                raise RuntimeError("Resposta $G inesperada: " + linha)
            fase = "status"
            if not inicio:
                # Reports ja enfileirados depois do ok nao pertencem a
                # nova consulta. Drena sem publicar antes da primeira.
                fim = time.perf_counter()+0.25
                while time.perf_counter()<fim:
                    linha = self._ler_linha_nolock(fim,interromper_se_abortado=True)
                    if not linha:
                        break
                    registrar_terminal("RX","Report anterior descartado: "+linha,"aviso")
                    if not linha.startswith(("<","ALARM:","[MSG:")):
                        raise RuntimeError("Dados inesperados apos $G: "+linha)
                if self._rx_buffer:
                    raise RuntimeError("Dados parciais apos $G.")
                # Apos cancelar Jog, o GRBL deve primeiro confirmar Idle.
                # Se nao responder, a recuperacao nao autoriza nova busca.
                anterior,a = consultar_status(TENTATIVAS_STATUS_PARADO)
                ultimo,b = consultar_status(TENTATIVAS_STATUS_PARADO)
                pares = [(x,y) for x,y in zip(a[1:],b[1:]) if x is not None and y is not None]
                if a[0]!=b[0] or not pares or any(abs(x[k]-y[k])>0.02 for x,y in pares for k in (0,1)):
                    raise ValueError("Estado/posicao mudou na recuperacao.")
                amostra = b
            with self._write_lock:
                verificar()
                self._serial_epoch += 1
                self._serial_sincronizada = True
                self._aguarda_banner = False
                self._inicio_sem_banner_permitido = False
                self._reset_sem_banner_permitido = False
                self._exige_banner_reset = False
                self._status_pendente = False
                self._faltas_status = 0
                self.estado_parser = modal
                self.erro_serial = ""
                self.invalidar_home_xy("Comunicacao confirmada; novo Home necessario.",estado_grbl=amostra[0])
                if not self._parse_status(ultimo):
                    self._serial_sincronizada = False
                    self._exige_banner_reset = True
                    self.invalidar_home_xy("Report final invalido.")
                    return False
            registrar_log("GRBL identificado por ? e $G sem banner de partida." if inicio else
                          f"Status recuperado: $G e dois {amostra[0]} estaveis. Novo Home necessario.", "ok")
            return True
        except InterruptedError:
            return False
        except TimeoutError as exc:
            # Timeout de report nao e ACK incerto. Permite outra sondagem
            # explicita quando parado; timeout de $G exige fronteira de reset.
            if fase == "status" and modal_confirmado and epoch == self._serial_epoch and not inicio:
                with self._write_lock:
                    if epoch == self._serial_epoch:
                        self._serial_sincronizada = True
                        self._status_pendente = True
                        self._reset_sem_banner_permitido = False
                        self.erro_serial = str(exc)
                        self.invalidar_home_xy("Diagnostico sem report; novo Home necessario.")
                registrar_log(str(exc) + "; consulte novamente com a maquina parada.","aviso")
                return False
            self._falha_protocolo_nolock(str(exc),epoch)
            return False
        except Exception as exc:
            self._falha_protocolo_nolock("Diagnostico serial falhou: " + str(exc),epoch)
            return False

    def _sincronizar_inicio_sem_banner_nolock(self, timeout=2.5):
        if (not self._inicio_sem_banner_permitido or self._exige_banner_reset
                or self._serial_sincronizada or not self._aguarda_banner or not self.ser
                or operacao_cancelada()):
            return False
        self._inicio_sem_banner_permitido = False
        return self._sondar_sessao_nolock(self._serial_epoch,"inicio",timeout)

    def _garantir_sessao_nolock(self, timeout=2.5):
        if self._serial_sincronizada:
            return True
        # Reset real com ACK de linha incerto ainda exige banner. Somente
        # reset escrito sem transacao incerta permite sondagem alternativa.
        if self._aguardar_grbl_pronto_nolock(min(timeout,0.35), interromper_se_abortado=False):
            return True
        if self._reset_sem_banner_permitido and not self._exige_banner_reset and not operacao_cancelada():
            self._reset_sem_banner_permitido = False
            return self._sondar_sessao_nolock(self._serial_epoch,"reset")
        if self._aguarda_banner and self._exige_banner_reset and timeout>0.35:
            return self._aguardar_grbl_pronto_nolock(timeout-0.35, interromper_se_abortado=False)
        return False

    def ler_status_grbl(self, timeout=1.2, prazo_apos_envio=False):
        if not self.ser:
            self._invalidar_leitura_posicao()
            return ""
        with self.lock:
            return self._ler_status_nolock(timeout, prazo_apos_envio=prazo_apos_envio)

    def _consultar_status_nolock(self, limite, epoch):
        """Um unico limitador para todos os '?' normais (inclusive Home)."""
        if self._ultimo_envio_status is not None:
            espera = STATUS_INTERVALO_MIN_S - (time.perf_counter()-self._ultimo_envio_status)
            if espera > 0:
                if time.perf_counter()+espera >= limite:
                    return False
                # Nao espera segurando o lock de escrita; parada continua prioritária.
                time.sleep(espera)
        with self._write_lock:
            if (epoch != self._serial_epoch or not self._serial_sincronizada
                    or _paradas_em_curso or self._comando_pendente is not None
                    or time.perf_counter() >= limite):
                return False
            self._status_pendente = True
            self._ultimo_envio_status = time.perf_counter()
            self._status_seq += 1
            n = self.ser.write(b"?")
            if n is not None and n != 1:
                raise OSError("Escrita parcial de consulta '?'")
        return True

    def _receber_status_nolock(self, limite, epoch, publicar, diagnostico_parado=False):
        """Report atrasado e drenado sem publicar coordenadas."""
        while sistema_ativo.is_set() and time.perf_counter() < limite:
            if epoch != self._serial_epoch:
                return ""
            linha = self._ler_linha_nolock(limite)
            if not linha:
                break
            if linha.startswith("Grbl "):
                self._registrar_banner_nolock(linha, epoch)
                return "<Alarm:Reset>"
            if epoch != self._serial_epoch:
                return ""
            if linha.startswith("ALARM:"):
                self.invalidar_home_xy(f"GRBL informou {linha}", estado_grbl="ALARM")
                registrar_terminal("RX", explicar_alarme(linha), "erro")
                return linha
            if linha == "ok" or linha.startswith("error:"):
                self._falha_protocolo_nolock("Resposta de comando sem transacao pendente: " + linha, epoch)
                return ""
            if linha.startswith("<") and linha.endswith(">"):
                with self._write_lock:
                    if epoch != self._serial_epoch or not self._serial_sincronizada:
                        return ""
                    if publicar:
                        if not self._parse_status(linha):
                            registrar_terminal("RX", "Status rejeitado: " + linha, "aviso")
                            continue
                    elif linha.startswith(("<Alarm", "<Door", "<Sleep")) or any(p in pinos_ativos(linha) for p in "XY"):
                        self.invalidar_home_xy("Status atrasado indicou alarme, porta ou fim de curso.")
                        self._status_pendente = False
                        # Em repouso um Alarm atrasado e um report recebido,
                        # nao uma ausencia de resposta. Invalida Home, mas
                        # permite obter outro report fresco sem $G.
                        return linha if diagnostico_parado and linha.startswith("<Alarm|") else "<Alarm:StatusAtrasado>"
                    self._status_pendente = False
                    if not publicar:
                        registrar_terminal("RX", "Status atrasado descartado: " + linha, "aviso")
                    return linha
            registrar_terminal("RX", "Resposta nao utilizada em status: " + linha, "aviso")
        return ""

    def _ler_status_nolock(self, timeout=0.5, diagnostico_parado=False,
                            prazo_apos_envio=False):
        self._invalidar_leitura_posicao()
        limite = time.perf_counter() + timeout
        if not self._serial_sincronizada:
            if not self._garantir_sessao_nolock(max(0.0, limite-time.perf_counter())):
                return ""
            limite = time.perf_counter() + timeout
        epoch = self._serial_epoch
        # Somente consulta nova: a cadencia nao desconta o prazo de resposta.
        # Nunca amplia a espera de um report pendente em movimento.
        prazo_novo = prazo_apos_envio and not self._status_pendente
        try:
            if self._status_pendente:
                # Em diagnostico parado, um report pendente pode estar apenas
                # atrasado. Aproveita o prazo completo antes de sondar $G.
                prazo_anterior = limite
                anterior = self._receber_status_nolock(prazo_anterior, epoch, publicar=False, diagnostico_parado=diagnostico_parado)
                if not anterior or (anterior.startswith(("ALARM", "<Alarm")) and
                        not (diagnostico_parado and anterior.startswith("<Alarm|"))):
                    return self._status_sem_resposta_nolock(epoch, anterior)
            if diagnostico_parado:
                # A espera da resposta anterior e a cadencia nao consomem
                # o prazo de resposta da nova consulta.
                limite = time.perf_counter()+timeout+STATUS_INTERVALO_MIN_S
            if prazo_novo and not diagnostico_parado:
                limite = time.perf_counter()+timeout+STATUS_INTERVALO_MIN_S
            if not self._consultar_status_nolock(limite, epoch):
                return ""
            if diagnostico_parado or prazo_novo:
                limite = time.perf_counter()+timeout
            linha = self._receber_status_nolock(limite, epoch, publicar=True)
            if not linha:
                return self._status_sem_resposta_nolock(epoch)
            if epoch == self._serial_epoch and not self._status_pendente:
                self._faltas_status = 0
                return linha
            if linha.startswith(("ALARM", "<Alarm")):
                return linha
        except Exception as exc:
            self._falha_protocolo_nolock("Falha de consulta serial: " + str(exc), epoch)
        return ""

    def _status_sem_resposta_nolock(self, epoch, resposta=""):
        if epoch == self._serial_epoch and self._serial_sincronizada:
            self._faltas_status += 1
            # Perda de telemetria com ultimo Idle nao e, por si, perda de
            # referencia nem ACK incerto. Nunca autoriza movimento/pulso com
            # leitura invalida. O executor continua responsavel por parar.
            ultimo_idle = (self.ultimo_status_raw.startswith("<Idle|")
                           and self._comando_pendente is None
                           and not self.home_xy_estado.get("ativo"))
            self._invalidar_leitura_posicao()
            registrar_log(
                f"Status ?#{self._status_seq} sem leitura atualizada "
                f"(espera {self._faltas_status}; pendente={self._status_pendente}; "
                f"buffer={len(self._rx_buffer)} bytes; "
                f"tempo desde envio de ?={time.perf_counter()-self._ultimo_envio_status:.3f}s). "
                f"Ultimo: {self.ultimo_status_raw or 'nenhum'}"
                if self._ultimo_envio_status is not None else
                f"Status sem resposta atualizada; nenhum '?' enviado nesta sessao. Ultimo: {self.ultimo_status_raw or 'nenhum'}",
                "aviso")
            # Um report perdido nao e um ACK perdido. Na ausencia de operacao,
            # uma sessao com ultimo estado Idle/Alarm pode tentar recuperacao
            # exclusivamente diagnostica. Nunca desbloqueia o alarme.
            if self._faltas_status >= 3 and not ultimo_idle and not self._pode_recuperar_status_parado():
                self._falha_protocolo_nolock("Status perdido sem repouso confirmado; sessao deve ser verificada.", epoch)
            # Em repouso o diagnostico explicito recupera a sessao; nao
            # disparar recuperacao adicional de dentro do contador.
        return resposta

    def _pode_recuperar_status_parado(self, pre_home=False):
        # pre_home so e usado antes do primeiro comando de movimento da busca.
        contexto = (_tipo_operacao == "home" or _tipo_operacao is None) if pre_home else (
            _tipo_operacao in (None, "manual") and not self.home_xy_estado.get("ativo"))
        return (_tipo_operacao != "job" and not _paradas_em_curso
                and contexto and self.ultimo_status_raw.startswith(("<Idle", "<Alarm")))

    def _recuperar_status_parado_nolock(self, epoch, cancelar_jog=False, pre_home=False):
        if (epoch != self._serial_epoch or not self._serial_sincronizada
                or self._exige_banner_reset or self._comando_pendente is not None
                or not self._status_pendente or operacao_cancelada()):
            return False
        if not cancelar_jog and not self._pode_recuperar_status_parado(pre_home=pre_home):
            return False
        return self._sondar_sessao_nolock(epoch,"status",timeout=TIMEOUT_STATUS_PARADO_S,cancelar_jog=cancelar_jog)

    def recuperar_perda_status_home(self):
        """Chamado pelo Home ao primeiro timeout; nao executa nenhum novo jog."""
        with self.lock:
            if not self._serial_sincronizada or not self._status_pendente:
                return False
            return self._recuperar_status_parado_nolock(self._serial_epoch, cancelar_jog=True)

    def _status_parado_nolock(self, pre_home=False):
        """Caminho unico de diagnostico/preparacao, sem tres esperas iguais.

        Se houver report pendente, recupera a fronteira serial antes de
        emitir novo comando de linha. Nao usado durante busca ou plotagem.
        """
        if not self.ser or operacao_cancelada():
            return ""
        # Primeiro aproveita um report atrasado e solicita outro fresco.
        # So usa $G se o report antigo realmente nao chegou.
        # Prazo longo apenas com Home reservado/sem jog pendente e ultimo
        # Idle. Recuperacao de perda em movimento conserva o prazo anterior.
        timeout = (TIMEOUT_STATUS_HOME_IDLE_S
                   if pre_home and self.ultimo_status_raw.startswith("<Idle|")
                   and not self._status_pendente and self._comando_pendente is None
                   else TIMEOUT_STATUS_PARADO_S)
        st = self._ler_status_nolock(timeout, diagnostico_parado=True)
        if st and not self._status_pendente and not st.startswith("<Alarm:"):
            return st
        if (self._serial_sincronizada and self._status_pendente
                and self._pode_recuperar_status_parado(pre_home=pre_home)):
            if self._recuperar_status_parado_nolock(self._serial_epoch, pre_home=pre_home):
                return self.ultimo_status_raw
        return ""

    def status_pre_home(self):
        """Somente antes da busca; perda de report parado nao exige reset."""
        with self.lock:
            return self._status_parado_nolock(pre_home=True)

    def consultar_status_diagnostico(self):
        """Consulta explicita do terminal. Nunca revalida Home por report bruto."""
        if not self.ser:
            return False, "Porta GRBL desconectada."
        with self.lock:
            if (_tipo_operacao == "job") or _tipo_operacao not in (None,"manual") or _paradas_em_curso or operacao_cancelada():
                return False, "Diagnostico indisponivel durante movimento/parada."
            if self._serial_sincronizada or self._aguarda_banner:
                st = self._status_parado_nolock()
                if st:
                    return True, st
            if self._serial_sincronizada:
                return False, "Sem status confirmado: " + (self.erro_serial or "consulta pendente; aguarde ou reinicie GRBL.")
            # Se houver ACK incerto, nao envia comandos com LF. '?' e byte
            # realtime, nao movimenta e nao completa uma linha anterior.
            epoch = self._serial_epoch
            try:
                if self._ultimo_envio_status is not None:
                    time.sleep(max(0.0, STATUS_INTERVALO_MIN_S-(time.perf_counter()-self._ultimo_envio_status)))
                with self._write_lock:
                    if epoch != self._serial_epoch or operacao_cancelada() or _paradas_em_curso:
                        return False, "Diagnostico cancelado."
                    self._ultimo_envio_status = time.perf_counter()
                    self._status_seq += 1
                    n = self.ser.write(b"?")
                    if n is not None and n != 1:
                        raise OSError("Escrita parcial de consulta '?'")
                limite = time.perf_counter()+1.2
                while epoch == self._serial_epoch and not operacao_cancelada():
                    linha = self._ler_linha_nolock(limite, interromper_se_abortado=True)
                    if not linha:
                        break
                    registrar_terminal("RX", "Diagnostico bruto: " + linha, "info")
                    if linha.startswith("Grbl ") and self._aguarda_banner:
                        self._registrar_banner_nolock(linha,epoch)
                        return True, "Banner recebido. Consulte ? novamente; novo Home obrigatorio."
                    if linha.startswith("<") and linha.endswith(">"):
                        return True, linha + " [diagnostico bruto; serial nao sincronizada; nao autoriza movimento. Reinicie GRBL.]"
                return False, "Sem resposta ao '?' enviado diretamente; " + (self.erro_serial or "confira USB/alimentacao.") + " Movimento bloqueado."
            except Exception as exc:
                return False, "Falha no diagnostico USB: " + str(exc) + ". Movimento bloqueado."

    def atualizar_status(self):
        # Polling da interface e oportunista: nao disputa a porta nem
        # transforma um report perdido em tres falhas da sessao.
        if (_tipo_operacao is not None
                or _paradas_em_curso or not self.ser
                or not self.lock.acquire(blocking=False)):
            return
        try:
            if _tipo_operacao is not None or _paradas_em_curso:
                return
            if self._serial_sincronizada and self._status_pendente:
                # Recuperacao fica a cargo da proxima consulta explicita ou
                # do preflight; enquanto isso a posicao continua invalida.
                return
            if self._serial_sincronizada or self._aguarda_banner:
                # Polling em repouso nao usa o prazo curto dos sensores
                # durante movimento. Mantem um unico report pendente.
                self._ler_status_nolock(TIMEOUT_STATUS_PARADO_S, diagnostico_parado=True)
        finally:
            self.lock.release()

    def capturar_posicao(self):
        """Retorna a mesma versao de todos os campos; seguro para leitores concorrentes."""
        return self._posicao

    def _atualizar_posicao(self, **campos):
        with self._estado_lock:
            self._posicao = replace(self._posicao, revisao=self._posicao.revisao+1,
                                   sessao=self._serial_epoch, sincronizada=self._serial_sincronizada,
                                   **campos)
            return self._posicao

    # Atributos antigos sao apenas views de leitura. Nao ha copias mutaveis
    # de MPos/WPos/WCO mantidas em paralelo ao registro oficial.
    @property
    def mpos(self):
        return list(self._posicao.mpos)

    @property
    def wpos(self):
        return list(self._posicao.wpos)

    @property
    def wpos_grbl(self):
        return list(self._posicao.wpos_grbl)

    @property
    def wco(self):
        return list(self._posicao.wco)

    @property
    def estado(self):
        return self._posicao.estado

    @property
    def pinos_pn(self):
        return self._posicao.pinos_pn

    @property
    def ultimo_status_raw(self):
        return self._posicao.ultimo_status_raw

    @property
    def ultimo_status_ts(self):
        return self._posicao.ultimo_status_ts

    @property
    def status_valido(self):
        return self._posicao.status_valido

    @property
    def mpos_valido(self):
        return self._posicao.mpos_valido

    @property
    def wpos_valido(self):
        return self._posicao.wpos_valido

    @property
    def wco_valido(self):
        return self._posicao.wco_valido

    @property
    def home_xy_referenciado(self):
        return self._posicao.home_xy_referenciado

    def _invalidar_leitura_posicao(self, descartar_wco=False, estado=None):
        campos = dict(status_valido=False, mpos_valido=False, wpos_valido=False,
                      pinos_pn="")
        if descartar_wco:
            campos.update(wco_valido=False, wco_home_xy=None,
                          home_xy_referenciado=False, wco=(0.0,0.0,0.0))
        if estado is not None:
            campos["estado"] = estado
        return self._atualizar_posicao(**campos)

    def status_recente(self, max_idade=3.0):
        return self.capturar_posicao().recente(max_idade=max_idade)

    def posicao_trabalho_confirmada(self, leitura=None):
        leitura = self.capturar_posicao() if leitura is None else leitura
        atual = self.capturar_posicao()
        return (leitura is atual and self._serial_sincronizada
                and leitura.sessao == self._serial_epoch and leitura.trabalho_confirmado())

    def _confirmar_home_posicao(self, leitura):
        """Home so pode confirmar a mesma leitura usada para validar G54."""
        with self._estado_lock:
            if (leitura is not self._posicao or operacao_cancelada()
                    or leitura.sessao != self._serial_epoch or not self._serial_sincronizada
                    or not leitura.recente() or not leitura.wco_valido
                    or not leitura.mpos_valido or not leitura.wpos_valido
                    or leitura.estado != "IDLE" or any(p in leitura.pinos_pn for p in "XY")
                    or abs(leitura.wpos[0]) > 0.15 or abs(leitura.wpos[1]) > 0.15):
                return False
            self._atualizar_posicao(home_xy_referenciado=True, wco_home_xy=leitura.wco[:2])
            return True

    @staticmethod
    def _vetor_status(campos, nome):
        if nome not in campos:
            return None
        partes = campos[nome].split(",")
        if len(partes) not in (3, 4):
            raise ValueError("Quantidade de eixos invalida")
        valores = tuple(float(v) for v in partes)
        if not all(math.isfinite(v) for v in valores):
            raise ValueError("Coordenada nao finita")
        return valores[:3]

    def _parse_status(self, linha):
        """Calcula localmente; publica uma unica vez ao terminar o report."""
        with self._estado_lock:
            anterior = self._posicao
            try:
                if not (linha.startswith("<") and linha.endswith(">")):
                    raise ValueError("Report incompleto")
                partes = linha[1:-1].split("|")
                estado = partes[0].split(":")[0].upper()
                if estado not in ("IDLE", "RUN", "JOG", "HOLD", "ALARM", "DOOR", "CHECK", "HOME", "SLEEP"):
                    raise ValueError("Estado desconhecido")
                campos = {}
                for p in partes[1:]:
                    if ":" in p:
                        nome, valor = p.split(":",1)
                        if nome in campos:
                            raise ValueError("Campo de status duplicado")
                        campos[nome] = valor
                mp = self._vetor_status(campos, "MPos")
                wp = self._vetor_status(campos, "WPos")
                wc = self._vetor_status(campos, "WCO")
                if mp is not None and wp is not None:
                    derivado = tuple(a-b for a,b in zip(mp,wp))
                    if wc is not None and any(abs(a-b)>0.01 for a,b in zip(derivado,wc)):
                        raise ValueError("MPos/WPos/WCO incoerentes")
                    wc = derivado
                # WCO periodico so pode vir da mesma sessao.
                cache = anterior.wco if anterior.wco_valido and anterior.sessao == self._serial_epoch else None
                wco = wc if wc is not None else cache
                home = anterior.home_xy_referenciado and anterior.sessao == self._serial_epoch
                wco_home = anterior.wco_home_xy if home else None
                motivo = None
                if estado in ("ALARM", "SLEEP"):
                    motivo = f"GRBL informou {partes[0]}"
                elif home and (wco_home is None or (wc is not None and any(abs(wc[i]-wco_home[i])>0.02 for i in (0,1)))):
                    motivo = "WCO XY mudou depois do Home; refaca Home."
                if motivo:
                    home, wco_home = False, None
                    self._desarmar_referencia(motivo)
                    if wc is None:
                        wco = None
                if mp is None and wp is not None and wco is not None:
                    mp = tuple(a+b for a,b in zip(wp,wco))
                if wp is None and mp is not None and wco is not None:
                    wp = tuple(a-b for a,b in zip(mp,wco))
                if wp is not None:
                    lx, ly = xy_logico_grbl(*wp[:2])
                    logico = (lx, ly, wp[2])
                else:
                    logico = (0.0,0.0,0.0)
                # Nao aceitar um Idle sem qualquer coordenada como leitura valida.
                if mp is None and wp is None and estado not in ("ALARM","SLEEP","DOOR"):
                    raise ValueError("Report sem coordenadas")
                self._atualizar_posicao(
                    estado=estado, ultimo_status_raw=linha, pinos_pn=pinos_ativos(linha),
                    mpos=mp if mp is not None else (0.0,0.0,0.0),
                    wpos_grbl=wp if wp is not None else (0.0,0.0,0.0),
                    wpos=logico, wco=wco if wco is not None else (0.0,0.0,0.0),
                    mpos_valido=mp is not None, wpos_valido=wp is not None,
                    wco_valido=wco is not None, status_valido=True,
                    ultimo_status_ts=time.monotonic(), home_xy_referenciado=home,
                    wco_home_xy=wco_home)
            except (ValueError, OverflowError):
                self._invalidar_leitura_posicao()
                return False
            m_fs = RE_FS_GRBL.search(linha)
            if m_fs:
                self.fs_atual = [float(m_fs.group(1)), float(m_fs.group(2))]
            m_ov = RE_OV_GRBL.search(linha)
            if m_ov:
                self.feed_override = int(m_ov.group(1))
                self.rapid_override = int(m_ov.group(2))
                self.spindle_override = int(m_ov.group(3))
            return True

    def preparar_grbl(self):
        """Nunca desbloqueia alarmes, ativa modo Check ou simula movimento silenciosamente."""
        if not self.ser or (self.conexao_real == self.modo_simulacao) or (SIMULADO and self.conexao_real):
            registrar_log("Conexao GRBL ausente ou estados fisico/simulado inconsistentes.", "erro")
            return ""
        status = ler_status_com_retentativa(self)
        pronto, motivo = avaliar_status_para_mover(status)
        if not pronto:
            registrar_log(f"GRBL nao esta pronto: {motivo}; corrija manualmente.", "erro")
            return status
        for comando in ("G21", "G90", "G54"):
            ok, msg = self.enviar_comando(comando, logar=False)
            if not ok:
                registrar_log(f"GRBL recusou {comando}: {msg}", "erro")
                return ""
        status = ler_status_com_retentativa(self)
        return status if avaliar_status_para_mover(status)[0] else ""

    def enviar_byte_tempo_real(self, byte_cmd, descricao=""):
        if not self.ser:
            return False
        try:
            with self._write_lock:
                # Cancelamento interno de $J permanece permitido em falha.
                if operacao_cancelada() or (not self._serial_sincronizada and byte_cmd != b"\x85"):
                    return False
                enviados = self.ser.write(byte_cmd)
                if enviados is not None and enviados != len(byte_cmd):
                    raise OSError("Escrita parcial realtime")
            if descricao:
                registrar_log(descricao, "info")
                registrar_terminal("RT", descricao, "info")
            return True
        except Exception:
            return False

    def enviar_override_tempo_real(self, tipo):
        mapa = {
            "feed_100": (b"\x90", "Feed Override: 100% (0x90)"),
            "feed_+10": (b"\x91", "Feed Override: +10% (0x91)"),
            "feed_-10": (b"\x92", "Feed Override: -10% (0x92)"),
            "feed_+1": (b"\x93", "Feed Override: +1% (0x93)"),
            "feed_-1": (b"\x94", "Feed Override: -1% (0x94)"),
            "rapid_100": (b"\x95", "Rapid Override: 100% (0x95)"),
            "rapid_50": (b"\x96", "Rapid Override: 50% (0x96)"),
            "rapid_25": (b"\x97", "Rapid Override: 25% (0x97)"),
            "jog_cancel": (b"\x85", "Jog Cancel em Tempo Real (0x85)"),
        }
        if tipo in mapa:
            b_cmd, desc = mapa[tipo]
            ok = self.enviar_byte_tempo_real(b_cmd, desc)
            self.atualizar_status()
            return ok
        return False

    def cancelar_jog(self):
        # Jog manual usa G1; 0x85 sozinho cancela somente $J.
        return self.parar_grbl()

    def soft_reset(self):
        return self.parar_grbl()

    def controlar_pausa(self, pausar):
        global _job_pausado
        with _job_lock:
            tipo = _tipo_operacao
            geracao = _geracao_operacao
        if pausar and tipo == "home":
            ok = self.parar_grbl()
            return ok, "Home interrompido; refaca Home." if ok else "Falha na parada; use E-stop fisico."
        if tipo not in ("job", "manual_xy"):
            return False, "Nenhum movimento XY ou job ativo para pausar/retomar."
        try:
            with self._write_lock:
                with _job_lock:
                    if operacao_cancelada() or _paradas_em_curso or _geracao_operacao != geracao or _tipo_operacao != tipo:
                        return False, "Operacao interrompida; retomada bloqueada."
                    if not pausar and not _job_pausado:
                        return False, "Operacao nao esta pausada."
                    if pausar:
                        _job_pausado = True
                if not self.ser:
                    raise RuntimeError("GRBL desconectado")
                dado = b"!" if pausar else b"~"
                enviados = self.ser.write(dado)
                if enviados is not None and enviados != len(dado):
                    raise RuntimeError("Escrita parcial")
                with _job_lock:
                    if operacao_cancelada() or _paradas_em_curso or _geracao_operacao != geracao or _tipo_operacao != tipo:
                        return False, "Operacao interrompida durante a solicitacao."
                    if not pausar:
                        _job_pausado = False
            msg = "Feed Hold (!) enviado." if pausar else "Cycle Start (~) enviado."
            registrar_terminal("RT", msg, "info")
            return True, msg
        except Exception as exc:
            self.parar_grbl()
            return False, f"Falha de pausa/retomada: {exc}; confira parada fisica."

    def parar_grbl(self):
        """Sinaliza cancelamento antes da escrita, sem esperar lock de leitura.

        Um comando ja em escrita termina antes de Hold/Reset. Nao confirma
        parada mecanica nem interrompe o Arduino de reset independente.
        """
        iniciar_solicitacao_parada()
        try:
            self.invalidar_home_xy("Abortar/Reset GRBL por comando em tempo real")
            falhas = []
            with self._write_lock:
                # Diferencia reset apos report perdido de reset com ACK
                # de linha incerto. Neste ultimo caso banner continua obrigatorio.
                incerto = self._exige_banner_reset or self._comando_pendente is not None
                self._serial_epoch += 1
                self._serial_sincronizada = False
                self._aguarda_banner = False
                self._exige_banner_reset = incerto
                self._inicio_sem_banner_permitido = False
                self._reset_sem_banner_permitido = False
                self._comando_pendente = None
                self._status_pendente = False
                self._faltas_status = 0
                self.erro_serial = "Parada solicitada; aguardando novo banner GRBL."
                self.invalidar_home_xy("Abortar/Reset GRBL: nova sessao serial")
                porta = self.ser
                if porta is None:
                    falhas.append("GRBL desconectado")
                else:
                    for dado in (b"!", b"\x18"):
                        try:
                            enviados = porta.write(dado)
                            if enviados is not None and enviados != len(dado):
                                falhas.append("escrita parcial")
                            elif dado == b"\x18":
                                self._aguarda_banner = True
                                self._reset_sem_banner_permitido = not incerto
                        except Exception as exc:
                            falhas.append(str(exc))
            if falhas:
                with self._write_lock:
                    self._exige_banner_reset = True
                    self._reset_sem_banner_permitido = False
                registrar_log("Falha ao enviar parada: " + "; ".join(falhas) + ". Use a parada fisica.", "erro")
                return False
            registrar_terminal("RT", "Abortar: Feed Hold (!) + Ctrl+X enviados; Home invalidado", "aviso")
            return True
        finally:
            finalizar_solicitacao_parada()

    def enviar_comando(self, comando, timeout=None, logar=True, registrar_no_terminal=True):
        if not self.ser:
            return False, "Desconectado"
        cmd_limpo = comando.strip()
        if not cmd_limpo:
            return True, ""
        if cmd_limpo.upper() == "$H":
            return False, "Homing $H exige eixo Z nesse firmware. Use Home XY por chaves no SmartV42."
        # Todas as entradas GRBL (inclusive terminal e jog) obedecem a separacao do Z GPIO.
        if re.search(r"Z\s*[+-]?(?:\d|\.)", cmd_limpo.upper()):
            return False, "GRBL bloqueou coordenada cartesiana Z; use comandos discretos Z1..Z8."

        ajuste_xy = re.fullmatch(r"\$(100|101|110|111|120|121)\s*=\s*(\d+(?:\.\d+)?)", cmd_limpo)
        if re.match(r"^\$(?:100|101|110|111|120|121)\s*=", cmd_limpo) and (
                not ajuste_xy or not math.isfinite(float(ajuste_xy[2])) or float(ajuste_xy[2]) <= 0):
            return False, "Parametro de calibracao XY deve ser positivo e finito."
        timeout = TIMEOUT_OK_GRBL if timeout is None else timeout
        if registrar_no_terminal:
            registrar_terminal("TX", f">>> {cmd_limpo}", "cmd")

        linhas_resposta = []
        with self.lock:
            if z_em_execucao.is_set() and cmd_limpo.upper() not in ("$$", "$G", "$#", "$I", "$N"):
                return False, "Comando GRBL bloqueado enquanto Z esta em acionamento."
            if operacao_cancelada():
                return False, "Comando cancelado antes do envio."
            if not self._serial_sincronizada:
                if not self._garantir_sessao_nolock(2.5):
                    return False, self.erro_serial or "Serial dessincronizada. Reinicie GRBL e refaca Home."
            if ajuste_xy:
                if (_tipo_operacao == "job") or _tipo_operacao not in (None, "manual") or _paradas_em_curso:
                    return False, "Calibracao indisponivel durante movimento, Home ou job."
                status = self._status_parado_nolock()
                if (not status or not status.startswith(("<Idle|", "<Idle>"))
                        or not self._serial_sincronizada or self._status_pendente
                        or self._comando_pendente is not None or operacao_cancelada()):
                    return False, "Aguarde GRBL em Idle para alterar a calibracao XY."
            if self._status_pendente:
                consulta = cmd_limpo.upper() in ("$$", "$G", "$#", "$I", "$N", "$X")
                status = self._status_parado_nolock() if consulta else self._ler_status_nolock(0.7)
                if not status or not self._serial_sincronizada or self._status_pendente:
                    return False, "Status pendente sem confirmacao; comando nao enviado. " + self.erro_serial
            epoch = self._serial_epoch
            enviado = False
            cfg_nova = {}
            if cmd_limpo == "$$":
                self.config_eeprom = {}
            try:
                while True:
                    with self._write_lock:
                        if operacao_cancelada() or epoch != self._serial_epoch or not self._serial_sincronizada:
                            return False, "Comando cancelado ou sessao serial alterada."
                        if self._comando_pendente is not None:
                            return False, "Ja existe comando serial pendente."
                        if not _job_pausado:
                            dados = (cmd_limpo + "\n").encode()
                            self._comando_pendente = cmd_limpo
                            enviado = True
                            n = self.ser.write(dados)
                            if n is not None and n != len(dados):
                                raise OSError("Escrita serial parcial")
                            if (cmd_limpo.upper().startswith("$J=")
                                    or re.search(r"\bG0?[01](?![\d.])", cmd_limpo.upper())):
                                self._invalidar_leitura_posicao()
                            break
                    abortar_job_evento.wait(0.05)
                limite = time.perf_counter() + timeout
                while sistema_ativo.is_set() and not operacao_cancelada() and epoch == self._serial_epoch:
                    linha = self._ler_linha_nolock(limite, interromper_se_abortado=True)
                    if operacao_cancelada() or epoch != self._serial_epoch:
                        return False, "Comando interrompido; confirmacao descartada."
                    if not linha:
                        break
                    if linha.startswith("Grbl "):
                        self._registrar_banner_nolock(linha, epoch)
                        return False, "GRBL reiniciou durante comando; refaca Home."
                    if linha.startswith("<"):
                        if linha.startswith(("<Alarm", "<Door", "<Sleep")):
                            if cmd_limpo.upper() in ("$$", "$G", "$#", "$I", "$N") and linha.startswith("<Alarm"):
                                self.invalidar_home_xy("Alarme durante consulta somente leitura.", estado_grbl="ALARM")
                            else:
                                self._falha_protocolo_nolock("Estado inseguro durante comando: " + linha, epoch)
                                return False, linha
                        registrar_terminal("RX", "Status nao solicitado (ignorado): " + linha, "aviso")
                        continue
                    if linha == "ok" or linha.startswith("error:"):
                        with self._write_lock:
                            if (epoch != self._serial_epoch or operacao_cancelada()
                                    or not self._serial_sincronizada or self._comando_pendente != cmd_limpo):
                                return False, "Confirmacao de sessao anterior descartada."
                            self._comando_pendente = None
                            enviado = False
                            if linha == "ok":
                                if cmd_limpo == "$$":
                                    self.config_eeprom = cfg_nova
                                if ajuste_xy:
                                    self.config_eeprom["$" + ajuste_xy[1]] = ajuste_xy[2]
                                    if ajuste_xy[1] in ("100", "101"):
                                        self.invalidar_home_xy("Passos/mm XY alterados; execute novo Home.")
                                if re.match(r"^(?:G10\b|G92\b|G92\.1\b|\$X\b|\$2[012]=)", cmd_limpo, re.I):
                                    self.invalidar_home_xy("Referencia alterada por comando GRBL externo")
                        if linha == "ok":
                            if registrar_no_terminal:
                                registrar_terminal("RX", "ok", "ok")
                            if logar:
                                registrar_log(f"Comando {cmd_limpo} aceito (ok).", "ok")
                            return True, "\n".join(linhas_resposta)
                        msg = explicar_erro_grbl(linha)
                        registrar_log(f"GRBL retornou '{msg}' ({cmd_limpo})", "erro")
                        if registrar_no_terminal:
                            registrar_terminal("RX", msg, "erro")
                        return False, msg
                    if linha.startswith("ALARM:"):
                        msg = explicar_alarme(linha)
                        self._falha_protocolo_nolock(msg, epoch)
                        return False, msg
                    linhas_resposta.append(linha)
                    if registrar_no_terminal:
                        registrar_terminal("RX", linha, "info")
                    if cmd_limpo == "$$":
                        m_cfg = re.match(r"^\$(\d+)=([+-]?\d+(?:\.\d+)?)\s*(?:\(.*\))?$", linha)
                        if m_cfg:
                            cfg_nova["$" + m_cfg.group(1)] = m_cfg.group(2)
                    if linha.startswith("[GC:"):
                        self.estado_parser = linha.strip("[]")[3:]
                return False, f"Sem confirmacao de '{cmd_limpo}'; nao reenviar automaticamente."
            except Exception as exc:
                if registrar_no_terminal:
                    registrar_terminal("RX", f"Erro serial: {exc}", "erro")
                return False, str(exc)
            finally:
                if enviado and epoch == self._serial_epoch and self._serial_sincronizada:
                    self._falha_protocolo_nolock(
                        f"Confirmacao de '{cmd_limpo}' ausente/incerta; comando nao sera repetido.", epoch)

    def consultar_configuracoes_grbl(self):
        ok, resp = self.enviar_comando("$$", timeout=5.0, logar=True)
        if not ok:
            return False, resp, {}
        if not self.config_eeprom:
            return False, "GRBL nao retornou parametros $$ validos.", {}
        return True, resp, dict(self.config_eeprom)

    def gravar_parametro_grbl(self, codigo, valor):
        chave = str(codigo).strip()
        if not chave.startswith("$"):
            chave = f"${chave}"
        cmd = f"{chave}={valor}"
        ok, resp = self.enviar_comando(cmd, timeout=5.0, logar=True)
        if ok:
            self.config_eeprom[chave] = str(valor)
        return ok, resp

    def executar_jog_ugs(self, dx=0.0, dy=0.0, dz=0.0, feed=None):
        if dz or not all(math.isfinite(v) for v in (dx,dy)):
            return False,"Jog somente XY."
        if not self.home_xy_referenciado:
            return False,"Execute Home antes do jog."
        status=ler_status_com_retentativa(self)
        leitura = self.capturar_posicao()
        if not avaliar_status_para_mover(status)[0] or leitura.ultimo_status_raw != status or not self.posicao_trabalho_confirmada(leitura):
            return False,"GRBL sem posicao de trabalho confirmada."
        bloquear_z_fisico("Jog manual XY")
        x=leitura.wpos[0]+dx
        y=leitura.wpos[1]+dy
        ok,st,det=self.mover_xy_e_aguardar(x,y,feed=feed)
        return ok,det or st

    def validar_sentido_home_plotagem(self):
        # O recuo se afasta da chave: busca nativa negativa nos dois eixos
        # para uma area nativa X+/Y+. Nao alterar a rotina de busca.
        assinatura = getattr(self, "_assinatura_home_xy", None)
        if assinatura is None or tuple(assinatura[:2]) != (-1, -1):
            return False, "Sentido Home incompativel com a area: X logico negativo = X GRBL positivo; Y positivo. Confira os sentidos nativos e a bancada antes de mover."
        return True, ""

    def mover_xy_e_aguardar(self,x_mm,y_mm,timeout=None,feed=None):
        if not self.home_xy_referenciado:
            return False,"sem referencia XY","Execute Home pelas chaves."
        sentido_ok, motivo_sentido = self.validar_sentido_home_plotagem()
        if not sentido_ok:
            return False,"sentido Home incompativel",motivo_sentido
        if not self.ser or self.conexao_real==self.modo_simulacao or (SIMULADO and self.conexao_real):
            return False,"Desconectado","Conexao GRBL inconsistente."
        if abortar_job_evento.is_set():
            return False,"abortado","Movimento bloqueado pelo abortamento."
        x_mm,y_mm=float(x_mm),float(y_mm)
        vel=float(FEED_RATE if feed is None else feed)
        if fora_dos_limites(x_mm,y_mm) or not math.isfinite(vel) or vel<=0:
            return False,"alvo/feed invalido",f"Alvo X{x_mm:.3f} Y{y_mm:.3f} fora do envelope ou feed invalido."
        status=ler_status_com_retentativa(self)
        leitura = self.capturar_posicao()
        pronto,motivo=avaliar_status_para_mover(status)
        if not pronto or leitura.ultimo_status_raw != status or not self.posicao_trabalho_confirmada(leitura):
            return False,"GRBL nao pronto",motivo or "Sem coordenadas de trabalho confirmadas."
        wx, wy = leitura.wpos[:2]
        if fora_dos_limites(wx,wy) and not (XY_X_MIN-.20<=wx<=XY_X_MAX+.20 and XY_Y_MIN-.20<=wy<=XY_Y_MAX+.20):
            return False,"posicao atual fora dos limites","Refaca Home e confira as coordenadas antes de continuar."
        dist=math.hypot(x_mm-wx,y_mm-wy)
        if timeout is None:
            timeout=max(TIMEOUT_IDLE_GRBL,dist/vel*60*FATOR_TIMEOUT_MOV+MARGEM_TIMEOUT_MOV_S)
        gx, gy = xy_logico_grbl(x_mm, y_mm)
        comando=f"G21 G54 G90 G1 X{gx:.3f} Y{gy:.3f} F{vel:g}"
        ok,resp=self.enviar_comando(comando,timeout=TIMEOUT_OK_GRBL,logar=False)
        if not ok:
            if not operacao_cancelada():
                self.parar_grbl()
            return False,"movimento nao aceito",resp
        limite=time.monotonic()+timeout
        divergencias_idle=0
        while sistema_ativo.is_set() and not abortar_job_evento.is_set():
            if _job_pausado:
                time.sleep(.05);limite+=.05;continue
            if time.monotonic()>limite:
                self.parar_grbl();return False,"timeout",f"GRBL nao concluiu {comando}"
            st=self.ler_status_grbl(timeout=.5)
            if operacao_cancelada():
                return False,"interrompido","Movimento cancelado."
            if not st:
                self.parar_grbl()
                return False,"sem status",f"Status ausente durante movimento para X{x_mm:.3f} Y{y_mm:.3f}; parada solicitada, refaca Home."
            if any(p in pinos_ativos(st) for p in "XY") or st.startswith(("<Alarm","ALARM","<Door","<Sleep","<Check")):
                self.parar_grbl();return False,"movimento interrompido",st
            if st.startswith("<Idle"):
                leitura = self.capturar_posicao()
                erro_xy = math.hypot(leitura.wpos[0]-x_mm,leitura.wpos[1]-y_mm)
                if leitura.ultimo_status_raw != st or not self.posicao_trabalho_confirmada(leitura) or erro_xy>TOL_POSICAO_XY_MM:
                    divergencias_idle += 1
                    if divergencias_idle < 3:
                        # Pode ser um relatorio antigo anterior ao movimento. Nao reenviar G1.
                        time.sleep(INTERVALO_POLL_IDLE_S)
                        continue
                    detalhe=f"Alvo ({x_mm:.3f},{y_mm:.3f}); GRBL convertido para coordenadas logicas ({leitura.wpos[0]:.3f},{leitura.wpos[1]:.3f}); erro={erro_xy:.3f} mm; limite={TOL_POSICAO_XY_MM:.2f} mm."
                    self.parar_grbl();return False,"posicao divergente",detalhe
                if operacao_cancelada():
                    return False,"interrompido","Movimento cancelado."
                return True,"ok",""
            divergencias_idle = 0
            time.sleep(INTERVALO_POLL_IDLE_S)
        return False,"interrompido","Movimento cancelado."

    def voltar_origem(self, pos=None):
        # Retorna a origem fisica de trabalho, independente da grade.
        alvo_x, alvo_y = (float(v) for v in ponto_home_xy())
        pos_ref = pos or self.capturar_posicao().wpos[:2]
        dist = math.hypot(alvo_x - pos_ref[0], alvo_y - pos_ref[1])
        timeout = max(TIMEOUT_IDLE_GRBL, dist / FEED_RATE * 60.0 * FATOR_TIMEOUT_MOV + MARGEM_TIMEOUT_MOV_S)
        t0 = time.perf_counter()
        registrar_terminal("TX", f">>> Ir a origem (G90 G1 X{alvo_x:.3f} Y{alvo_y:.3f})", "cmd")
        ok, status, detalhe = self.mover_xy_e_aguardar(alvo_x, alvo_y, timeout=timeout)
        if ok:
            registrar_log(f"Cabecote na origem ({alvo_x:.2f}, {alvo_y:.2f}) em {time.perf_counter() - t0:.2f}s.", "ok")
            return True, ""
        registrar_log(detalhe, "erro")
        return False, status

    def invalidar_home_xy(self, motivo="Referencia XY invalidada", estado_grbl=None):
        with self._estado_lock:
            self._invalidar_leitura_posicao(descartar_wco=True, estado=estado_grbl)
            self._desarmar_referencia(motivo)

    def _desarmar_referencia(self, motivo):
        """Desarma Z/grade sem adquirir lock GPIO sob lock serial."""
        global MODO_Z_FISICO_HABILITADO, PINO_REF_CONFIRMADO
        PINO_REF_CONFIRMADO = False
        MODO_Z_FISICO_HABILITADO = False
        estado = getattr(self, "home_xy_estado", None)
        if estado is not None:
            estado.update({"concluido": False})
            if not estado.get("ativo"):
                estado.update({"fase": "Nao referenciado", "erro": motivo})

    def _estado_home_xy(self, fase, eixo="", passos=None):
        self.home_xy_estado.update({"fase": fase, "eixo": eixo})
        if passos is not None:
            self.home_xy_estado["passos"] = passos

    def _aguardar_idle_home(self):
        """Aguarda transicao normal Jog/Run -> Idle, sem emitir movimento."""
        limite = time.monotonic() + 6.0
        status = self.status_pre_home()
        aviso = False
        while True:
            if operacao_cancelada() or _job_pausado:
                raise RuntimeError("Home XY cancelado pelo operador/Hold.")
            if status.startswith(("<Alarm", "ALARM:")):
                raise RuntimeError("GRBL em Alarm. Identifique e corrija a causa; confirme parada fisica antes de novo Home.")
            leitura = self.capturar_posicao()
            if (status.startswith("<Idle|") and leitura.mpos_valido
                    and leitura.recente() and leitura.ultimo_status_raw == status):
                return status
            if not status.startswith(("<Jog|", "<Run|")):
                raise RuntimeError("Home sem estado/posicao confirmados: "
                                   + (status or self.erro_serial or "sem resposta"))
            if time.monotonic() >= limite:
                raise RuntimeError("Movimento anterior nao terminou; Home nao enviou novo jog. Ultimo: " + status)
            if not aviso:
                registrar_log("Home: aguardando termino do movimento anterior, sem enviar novo jog.", "info")
                aviso = True
            time.sleep(0.05)
            status = self.ler_status_grbl(timeout=TIMEOUT_STATUS_HOME_MOV_S,
                                          prazo_apos_envio=True)

    def _status_home_xy(self, parado=False):
        """Espera longa somente sem jog pendente; nunca usa Pn antigo."""
        if operacao_cancelada() or _job_pausado:
            raise RuntimeError("Home XY cancelado pelo operador/Hold.")
        if parado:
            return self._aguardar_idle_home()
        status = self.ler_status_grbl(timeout=TIMEOUT_STATUS_HOME_MOV_S,
                                      prazo_apos_envio=True)
        if status:
            if not status.startswith(("<Idle", "<Jog")):
                raise RuntimeError(f"Estado GRBL nao permite Home XY: {status}")
            leitura = self.capturar_posicao()
            if leitura.mpos_valido and leitura.recente() and leitura.ultimo_status_raw == status:
                return status
        ultimo = self.ultimo_status_raw or "nenhum"
        if not operacao_cancelada() and self.recuperar_perda_status_home():
            raise RuntimeError("Status perdido durante Home; Jog cancelado e comunicacao recuperada. Confira parada fisica e inicie novo Home. Ultimo status: " + ultimo)
        raise RuntimeError("Status GRBL nao confirmado durante Home; busca interrompida. Confira USB/alimentacao e parada fisica. Ultimo status: " + ultimo)


    def _jog_passo_xy_home(self, deslocamentos, feed, passo_max=5.0,
                          detectar_contato=True):
        """Jog incremental XY; 0x85 cancela ambos os eixos em caso de contato."""
        if not deslocamentos or any(
            eixo not in ("X", "Y") or not math.isfinite(delta)
            or abs(delta) <= 1e-7 or abs(delta) > passo_max + 1e-6
            for eixo, delta in deslocamentos.items()
        ):
            raise RuntimeError("Passo de Home XY invalido ou excede o limite.")
        estado = self._status_home_xy(parado=True)
        if not estado.startswith("<Idle"):
            raise RuntimeError("GRBL nao esta Idle antes do passo de Home XY.")
        antes = dict(zip(("X", "Y"), self.mpos[:2]))
        partes = [f"{eixo}{deslocamentos[eixo]:.3f}" for eixo in ("X", "Y")
                  if eixo in deslocamentos]
        comando = f"$J=G91 G21 {' '.join(partes)} F{feed:.1f}"
        if len(deslocamentos) == 2 and not getattr(self, "_home_duplo_registrado", False):
            registrar_log(
                "HOME XY COMANDO CONJUNTO: " + comando +
                " (um jog GRBL com X e Y no mesmo bloco)", "info"
            )
            self._home_duplo_registrado = True
        ok, msg = self.enviar_comando(comando, timeout=5.0, logar=False)
        if not ok:
            raise RuntimeError(f"GRBL rejeitou jog de Home XY: {msg}")
        comprimento = math.hypot(deslocamentos.get("X", 0.0),
                                 deslocamentos.get("Y", 0.0))
        prazo = time.monotonic() + max(5.0, comprimento * 60.0 / feed + 4.0)
        contatos = set()
        movimento_observado = False
        cancelado = False
        while time.monotonic() < prazo:
            estado = self._status_home_xy()
            if estado.startswith(("<Jog", "<Run")):
                movimento_observado = True
            if any(abs(self.mpos[0 if eixo == "X" else 1] - antes[eixo]) >= 0.005
                   for eixo in deslocamentos):
                movimento_observado = True
            if detectar_contato:
                novos = set(deslocamentos).intersection(pinos_ativos(estado))
                contatos.update(novos)
                if novos and not cancelado and estado.startswith(("<Jog", "<Run")):
                    if not self.enviar_byte_tempo_real(
                        b"\x85", f"Home XY: contato {','.join(sorted(novos))}, cancelar jog"
                    ):
                        raise RuntimeError("Falhou o cancelamento de jog no contato.")
                    cancelado = True
            if estado.startswith("<Idle") and movimento_observado:
                if detectar_contato:
                    contatos.update(set(deslocamentos).intersection(pinos_ativos(estado)))
                return contatos, estado
            # Consultas mais frequentes durante o segmento longo reduzem a
            # latencia ate o cancelamento por contato. Nao e um hard limit.
            time.sleep(0.05)
        self.enviar_byte_tempo_real(b"\x85", "Home XY: timeout, cancelar jog")
        raise RuntimeError("Timeout esperando parar jog do Home XY.")

    def _jog_passo_home_xy(self, eixo, deslocamento, feed, passo_max=5.0,
                          detectar_contato=True):
        """Jog de um eixo, inclusive o recuo configurado."""
        contatos, estado = self._jog_passo_xy_home(
            {eixo: deslocamento}, feed, passo_max, detectar_contato
        )
        return eixo in contatos, estado

    def _confirmar_chave_liberada_home(self, eixo):
        """Confirma chave livre em duas leituras Idle consecutivas.

        Aguarda ate ~2 segundos apenas consultando o GRBL, sem mover nenhum
        motor. Isso tolera status serial atrasado ou bounce do contato, mas
        nunca presume liberacao se Pn continuar ativo.
        """
        amostras = []
        livres_seguidas = 0
        estado = ""
        for tentativa in range(12):
            if tentativa:
                time.sleep(0.15)
            estado = self._status_home_xy(parado=True)
            if not estado.startswith("<Idle"):
                raise RuntimeError(
                    f"GRBL saiu de Idle durante verificacao da chave {eixo}: {estado}"
                )
            pn = pinos_ativos(estado)
            amostras.append(pn or "livre")
            livres_seguidas = livres_seguidas + 1 if eixo not in pn else 0
            if livres_seguidas >= 2:
                return True, estado, amostras
        return False, estado, amostras

    def _recuar_chave_home(self, eixo, direcao, feed, recuo, fase):
        """Recuo supervisionado: valida Pn e movimento INFORMADO pelo GRBL.

        MPos e posicao de passos comandados, nao medicao de deslocamento
        mecanico por encoder. Mesmo com MPos correto, confira motor, acoplamento
        e chave fisica antes de repetir o Home.
        """
        self._estado_home_xy(fase, eixo)
        self._status_home_xy(parado=True)
        indice = 0 if eixo == "X" else 1
        posicao_antes = self.mpos[indice]
        deslocamento = -direcao * recuo
        registrar_log(
            f"HOME XY RECUO {eixo}: busca no sentido {direcao:+d}; "
            f"afastamento comandado {eixo}{deslocamento:+.3f} mm, F{feed:.1f}.", "info"
        )
        self._jog_passo_home_xy(eixo, deslocamento, feed, passo_max=recuo,
                                detectar_contato=False)
        liberada, estado, amostras = self._confirmar_chave_liberada_home(eixo)
        deslocamento_grbl = self.mpos[indice] - posicao_antes
        pn = pinos_ativos(estado)
        diagnostico = (f"Comando: {eixo}{deslocamento:+.2f} mm; "
                       f"MPos informado: {deslocamento_grbl:+.2f} mm; "
                       f"Pn final:{pn or 'livre'}; "
                       f"leituras Pn: {' / '.join(amostras)}; "
                       f"estado: {estado.split('|', 1)[0]}.")
        if abs(deslocamento_grbl - deslocamento) > 0.35:
            raise RuntimeError(
                f"Recuo {eixo} nao confirmado pela posicao reportada do GRBL. "
                f"{diagnostico} Pare e verifique comandos, configuracao do eixo e mecanica."
            )
        if not liberada:
            raise RuntimeError(
                f"Chave {eixo} nao liberou apos recuo de {recuo:.1f} mm. "
                f"{diagnostico} O GRBL segue detectando o sensor. Se a chave "
                "solta manualmente, verifique se o acionador ainda a pressiona "
                f"apos os {recuo:.1f} mm (folga, curso de acionamento e posicionamento). "
                "Confira o espaco livre e o sentido antes de repetir. "
                + "Home XY interrompido antes de concluir a referencia."
            )
        registrar_log(f"Home XY: chave {eixo} liberada em leituras consecutivas. {diagnostico}", "ok")

    def _recuar_chaves_home(self, eixos, direcoes, feed, recuos, fase):
        """Recua juntas as duas chaves quando ambas estiverem acionadas.

        Se so uma chave foi detectada, preserva recuo exclusivamente daquele
        eixo. Validacao de Pn e MPos permanece individual e obrigatoria.
        """
        eixos = tuple(e for e in ("X", "Y") if e in eixos)
        if not eixos:
            raise RuntimeError("Recuo Home sem eixo selecionado.")
        if len(eixos) == 1:
            eixo = eixos[0]
            self._recuar_chave_home(eixo, direcoes[eixo], feed, recuos[eixo], fase)
            return
        self._estado_home_xy(fase + " (X e Y juntos)", "XY")
        estado = self._status_home_xy()
        if not estado.startswith("<Idle"):
            raise RuntimeError("GRBL nao esta Idle antes do recuo XY.")
        antes = {"X": self.mpos[0], "Y": self.mpos[1]}
        deslocamentos = {e: -direcoes[e] * recuos[e] for e in eixos}
        registrar_log(
            "HOME XY RECUO CONJUNTO: " +
            " ".join(f"{e}{deslocamentos[e]:+.3f}" for e in eixos) +
            f" F{feed:.1f}", "info",
        )
        self._jog_passo_xy_home(
            deslocamentos, feed, passo_max=max(recuos.values()), detectar_contato=False
        )
        falhas = []
        for eixo in eixos:
            liberada, estado, leituras = self._confirmar_chave_liberada_home(eixo)
            delta = self.mpos[0 if eixo == "X" else 1] - antes[eixo]
            esperado = deslocamentos[eixo]
            registrar_log(
                f"Recuo {eixo}: comando {esperado:+.2f} mm, "
                f"MPos reportado {delta:+.2f} mm, "
                f"Pn: {' / '.join(leituras)}", "info",
            )
            if abs(delta - esperado) > 0.35:
                falhas.append(
                    f"{eixo}: MPos {delta:+.2f} mm, esperado {esperado:+.2f} mm"
                )
            if not liberada:
                falhas.append(
                    f"Chave {eixo} nao liberou apos recuo de {recuos[eixo]:.1f} mm; "
                    f"MPos informado {delta:+.2f} mm; "
                    f"Pn final:{pinos_ativos(estado) or 'livre'}"
                )
        if falhas:
            raise RuntimeError(
                "Recuo conjunto Home XY nao confirmado: " +
                "; ".join(falhas) +
                ". Confira fisicamente os sentidos e o acionamento das chaves. "
                "Home XY interrompido sem referencia valida."
            )
        registrar_log("Home XY: ambas as chaves liberadas apos recuo conjunto.", "ok")

    def _buscar_xy_em_fluxo_home(self, pendentes, direcoes, cursos, percorrido, passo, feed):
        """Jog com fila curta: GRBL planeja blocos sucessivos sem esperar Idle.

        O GRBL 1.1 aceita comandos $J enquanto esta em Jog. A fila mantem
        aproximadamente dois trechos de movimento, sempre sujeitos a Pn
        e cancelamento imediato de toda a fila no primeiro contato.
        """
        pendentes = tuple(pendentes)
        if not pendentes or len(set(pendentes)) != len(pendentes) or not set(pendentes).issubset({"X", "Y"}):
            raise RuntimeError("Busca Home requer X, Y ou ambos.")
        estado = self._status_home_xy(parado=True)
        if not estado.startswith("<Idle"):
            raise RuntimeError("GRBL precisa estar Idle antes de iniciar fluxo Home.")
        inicio = {e: self.mpos[0 if e == "X" else 1] for e in pendentes}
        saldos = {e: cursos[e] - percorrido[e] for e in pendentes}
        planejado = {e: 0.0 for e in pendentes}
        if any(v <= 1e-6 for v in saldos.values()):
            return set(), estado

        limite_fila = 1.5 * passo
        distancia_maxima = math.hypot(*(saldos[e] for e in pendentes))
        prazo = time.monotonic() + max(
            12.0, 3.0 * distancia_maxima * 60.0 / feed + 12.0
        )
        ultimo_log = 0.0
        algum_jog = False
        # Idle permite espera longa apenas sem novo jog enviado.
        fila_vazia_confirmada = True

        while time.monotonic() < prazo:
            estado = self._status_home_xy(parado=fila_vazia_confirmada)
            fila_vazia_confirmada = estado.startswith("<Idle")
            contatos = set(pendentes).intersection(pinos_ativos(estado))
            if contatos:
                registrar_log(
                    "HOME XY SENSOR EM MOVIMENTO: " + "/".join(sorted(contatos)) +
                    "; cancelando fila de jogs antes do recuo.", "info"
                )
                if not self.enviar_byte_tempo_real(
                    b"\x85", "Home XY: contato detectado, cancelar todos os jogs"
                ):
                    raise RuntimeError("Falha ao cancelar jog do Home no contato.")
                limite_parada = time.monotonic() + 6.0
                while time.monotonic() < limite_parada:
                    estado = self._status_home_xy()
                    if estado.startswith("<Idle"):
                        break
                    time.sleep(0.04)
                else:
                    raise RuntimeError("GRBL nao ficou Idle apos cancelar jog no sensor.")
                confirmados = set(pendentes).intersection(pinos_ativos(estado))
                if not contatos.issubset(confirmados):
                    raise RuntimeError(
                        "Contato de " + "/".join(sorted(contatos)) +
                        " nao persistiu apos cancelar o jog. Verifique "
                        "deceleracao, largura do acionador e leitura Pn."
                    )
                return confirmados, estado

            progresso = {
                e: max(0.0, direcoes[e] *
                       (self.mpos[0 if e == "X" else 1] - inicio[e]))
                for e in pendentes
            }
            pendencia = max(planejado[e] - progresso[e] for e in pendentes)
            planejado_ate_limite = any(
                saldos[e] - planejado[e] <= 1e-6 for e in pendentes
            )
            if planejado_ate_limite and estado.startswith("<Idle") and all(
                progresso[e] >= planejado[e] - 0.06 for e in pendentes
            ):
                return set(), estado

            if not planejado_ate_limite and pendencia <= limite_fila - passo * 0.5:
                deslocamentos = {
                    e: direcoes[e] * min(passo, saldos[e] - planejado[e])
                    for e in pendentes
                }
                comando = "$J=G91 G21 " + " ".join(
                    f"{e}{deslocamentos[e]:.3f}" for e in pendentes
                ) + f" F{feed:.1f}"
                if not algum_jog:
                    registrar_log("HOME BUSCA " + "/".join(pendentes) + ": " + comando, "info")
                fila_vazia_confirmada = False
                ok, resposta = self.enviar_comando(
                    comando, timeout=5.0, logar=False
                )
                if not ok:
                    raise RuntimeError(
                        f"GRBL rejeitou fluxo de Jog Home XY: {resposta}"
                    )
                algum_jog = True
                for e in pendentes:
                    planejado[e] += abs(deslocamentos[e])
                continue

            if not algum_jog:
                raise RuntimeError("Fluxo Home XY nao iniciou movimentacao.")
            agora = time.monotonic()
            if agora - ultimo_log > 1.5:
                self._estado_home_xy(
                    "Busca continua " + "/".join(pendentes) + ": " +
                    ", ".join(
                        f"{e}={percorrido[e] + progresso[e]:.1f}/{cursos[e]:.1f} mm"
                        for e in pendentes
                    ), "/".join(pendentes)
                )
                ultimo_log = agora
            time.sleep(0.04)

        self.enviar_byte_tempo_real(b"\x85", "Timeout do fluxo Home XY: cancelar jog")
        raise RuntimeError(
            "Timeout no fluxo Home XY: GRBL nao confirmou final/cancelamento."
        )

    def _home_xy_busca_sincronizada(self, direcoes, cursos, passo, feed, recuos):
        """Busca XY conjunta; apos cada contato, somente eixos pendentes avancam."""
        estado = self._status_home_xy(parado=True)
        registrar_log("Home XY simultaneo; chaves iniciais: "
                      + (pinos_ativos(estado) or "livres"), "info")
        encontrados = set()
        percorrido = {"X": 0.0, "Y": 0.0}
        # Pn:Y pode representar a chave oposta. Preserva liberacao inicial.
        for eixo in ("X", "Y"):
            estado = self._status_home_xy(parado=True)
            if eixo in pinos_ativos(estado):
                self._recuar_chave_home(eixo, direcoes[eixo], feed, recuos[eixo],
                                       "Liberando chave inicial " + eixo)
        while encontrados != {"X", "Y"}:
            pendentes = tuple(e for e in ("X", "Y") if e not in encontrados)
            estado = self._status_home_xy(parado=True)
            if any(e in pinos_ativos(estado) for e in pendentes):
                raise RuntimeError("Chave pendente acionada antes da busca; confira origem e sensores.")
            antes = dict(zip(("X", "Y"), self.mpos[:2]))
            self._estado_home_xy("Buscando chave " + "/".join(pendentes), "/".join(pendentes))
            contatos, estado = self._buscar_xy_em_fluxo_home(
                pendentes, direcoes, cursos, percorrido, passo, feed
            )
            for eixo in pendentes:
                indice = 0 if eixo == "X" else 1
                delta = direcoes[eixo] * (self.mpos[indice] - antes[eixo])
                if delta < -0.06 or percorrido[eixo] + delta > cursos[eixo] + 0.06:
                    raise RuntimeError("Deslocamento Home fora do curso/sentido de " + eixo)
                percorrido[eixo] += max(0.0, delta)
            if not contatos:
                raise RuntimeError("Busca Home encerrada sem Pn:" + "/".join(pendentes) +
                                   "; limite de curso ou tempo atingido.")
            registrar_log("HOME: Pn:" + "/".join(sorted(contatos)) + " detectado.", "ok")
            self._recuar_chaves_home(contatos, direcoes, feed, recuos,
                                     "Recuando chaves apos contato")
            encontrados.update(contatos)
            self.home_xy_estado["chaves_encontradas"] = sorted(encontrados)
            registrar_log("HOME: chaves encontradas e liberadas "
                          + "/".join(sorted(encontrados))
                          + "; pendente(s): "
                          + ("/".join(e for e in ("X","Y") if e not in encontrados) or "nenhum"), "ok")


    def _verificar_origem_home(self, mpos_home):
        """Consulta persistencia de G54 e modo ativo; aceita 3 ou 4 eixos."""
        ok, resposta = self.enviar_comando("$#", timeout=5.0, logar=False)
        if not ok:
            raise RuntimeError("Nao foi possivel consultar $# apos gravar G54: " + resposta)
        registros = {}
        for linha in resposta.splitlines():
            match = re.fullmatch(r"\[(G54|G92):([^\]]+)\]", linha.strip())
            if match:
                nome, vetor = match.groups()
                if nome in registros:
                    raise RuntimeError("Registro duplicado em $#.")
                try:
                    registros[nome] = self._vetor_status({nome: vetor}, nome)
                except (ValueError, OverflowError):
                    raise RuntimeError("Registro invalido em $#.")
        if "G54" not in registros or "G92" not in registros:
            raise RuntimeError("$# nao confirmou G54 e G92.")
        if any(abs(registros["G54"][i]-mpos_home[i])>0.15 for i in (0,1)):
            raise RuntimeError("G54 gravado nao corresponde ao MPos do Home.")
        if any(abs(registros["G92"][i])>0.001 for i in (0,1)):
            raise RuntimeError("G92 XY nao foi zerado.")
        ok, resposta = self.enviar_comando("$G", timeout=5.0, logar=False)
        modos = [linha[4:-1].split() for linha in resposta.splitlines()
                 if linha.startswith("[GC:") and linha.endswith("]")]
        if not ok or len(modos)!=1 or not {"G54","G21","G90"}.issubset(modos[0]):
            raise RuntimeError("$G nao confirmou G54/G21/G90 apos Home.")
        if any(v in modos[0] for v in ("G55","G56","G57","G58","G59","G20","G91")):
            raise RuntimeError("$G informou sistema de coordenadas incompativel.")

    def executar_home_xy_chaves(self, direcao_x, direcao_y, curso_x, curso_y,
                               coord_x=0.0, coord_y=0.0, passo=5.0, feed=500.0,
                               recuo=HOME_AUTO_RECUO_X_MM, seguranca_confirmada=False, recuo_y=None):
        """Referencia X e Y por Pn: via USB; nunca executa $H nem move Z."""
        bloquear_z_fisico("Home XY em andamento: Z fisico proibido")
        self.invalidar_home_xy("Iniciando nova referencia XY")
        self._home_duplo_registrado = False
        self.home_xy_estado.update({
            "ativo": True, "concluido": False, "erro": "",
            "fase": "Validando configuracao GRBL", "eixo": "", "passos": 0,
            "chaves_encontradas": [],
        })
        busca_iniciada = False
        try:
            cfg = ConfiguracaoHomeXY.validar(
                direcao_x=direcao_x,direcao_y=direcao_y,curso_x=curso_x,curso_y=curso_y,
                coord_x=coord_x,coord_y=coord_y,passo=passo,feed=feed,recuo=recuo,
                recuo_y=HOME_AUTO_RECUO_Y_MM if recuo_y is None else recuo_y,
                seguranca_confirmada=seguranca_confirmada)
            recuo_y = cfg.recuo_y
            recuos = {"X": recuo, "Y": recuo_y}
            if not self.ser or (self.conexao_real == self.modo_simulacao) or (SIMULADO and self.conexao_real):
                raise RuntimeError("Conexao GRBL inconsistente: Home XY bloqueado.")
            if operacao_cancelada():
                raise RuntimeError("Home cancelado antes da busca.")
            # $ exige repouso no firmware. Aguarda a transicao em vez de
            # rejeitar um Jog/Run transitorio; nao emite movimento anterior.
            self._aguardar_idle_home()
            ok_cfg, msg_cfg, parametros_grbl = self.consultar_configuracoes_grbl()
            obrigatorios = ("$13", "$20", "$21", "$22")
            if not ok_cfg or any(k not in parametros_grbl for k in obrigatorios):
                raise RuntimeError(f"Nao foi possivel confirmar $13/$20/$21/$22: {msg_cfg}")
            for chave in obrigatorios:
                if float(parametros_grbl[chave]) != 0:
                    raise RuntimeError(f"Home XY por software requer {chave}=0. Revise a placa; EEPROM nao alterada.")
            # Como no V46.5, os jogs declaram G91/G21 no proprio bloco.
            # G54/G90 sao definidos na gravacao da origem apos os recuos.
            # A entrada da busca confirma estado e sensores atuais.
            registrar_log(
                f"Home XY CONFIG: X {'+' if direcao_x > 0 else '-'}, "
                f"Y {'+' if direcao_y > 0 else '-'}, "
                f"F{feed:.1f} mm/min, segmento={passo:.1f} mm por eixo, busca max "
                f"X={curso_x:.1f} mm Y={curso_y:.1f} mm, "
                f"recuo apos contato X={recuo:.1f}, Y={recuo_y:.1f} mm.", "info"
            )
            busca_iniciada = True
            self._home_xy_busca_sincronizada(
                {"X": direcao_x, "Y": direcao_y},
                {"X": curso_x, "Y": curso_y}, passo, feed, recuos
            )
            if abortar_job_evento.is_set():
                raise RuntimeError("Home cancelado antes de gravar origem.")
            for amostra in range(2):
                if amostra:
                    time.sleep(0.15)
                estado = self._status_home_xy(parado=True)
                if not estado.startswith("<Idle") or any(eixo in pinos_ativos(estado) for eixo in "XY"):
                    raise RuntimeError("Home XY exige duas leituras Idle com ambas as chaves livres.")
            mpos_home = self.capturar_posicao().mpos[:2]
            self._estado_home_xy("Gravando origem G54 (sem G92)")
            # Limpa offsets temporarios G92 legados, depois registra somente G54.
            for comando in ("G21", "G90", "G54", "G92.1",
                            f"G10 L20 P1 X{coord_x:.3f} Y{coord_y:.3f}"):
                ok, msg = self.enviar_comando(comando, timeout=5.0, logar=False)
                if not ok:
                    raise RuntimeError(f"GRBL recusou {comando}: {msg}")
            self._estado_home_xy("Verificando G54 e modos GRBL")
            self._verificar_origem_home(mpos_home)
            # G10/G92.1 invalidam WCO anterior. Aguarda relatorio novo e coerente,
            # sem enviar movimento nem presumir WCO=0.
            prazo_origem = time.monotonic() + 4.0
            while True:
                estado = self._status_home_xy(parado=True)
                if not estado.startswith("<Idle") or any(e in pinos_ativos(estado) for e in "XY"):
                    raise RuntimeError("GRBL nao confirmou Idle e chaves livres apos gravar G54.")
                leitura = self.capturar_posicao()
                if (leitura.recente() and leitura.ultimo_status_raw == estado
                        and leitura.wco_valido and leitura.wpos_valido and leitura.mpos_valido
                        and all(abs(leitura.mpos[i]-mpos_home[i]) <= 0.15 for i in (0,1))
                        and all(abs(leitura.wco[i]-mpos_home[i]) <= 0.15 for i in (0,1))
                        and abs(leitura.wpos[0]-coord_x) <= 0.15
                        and abs(leitura.wpos[1]-coord_y) <= 0.15):
                    break
                if time.monotonic() >= prazo_origem:
                    raise RuntimeError("G54 nao confirmado por MPos/WCO/WPos novos. Refaca Home; movimento bloqueado.")
                time.sleep(0.08)
            with _job_lock:
                if operacao_cancelada() or _paradas_em_curso:
                    raise RuntimeError("Home cancelado antes de confirmar G54.")
                if not self._confirmar_home_posicao(leitura):
                    raise RuntimeError("Leitura G54 mudou antes de confirmar Home.")
                self._assinatura_home_xy = (direcao_x,direcao_y,recuo,recuo_y)
                self.home_xy_estado.update({"concluido": True, "fase": "Home XY concluido", "erro": "", "eixo": ""})
            msg = (f"Home XY realizado: chaves X/Y detectadas, recuo "
                   f"X={recuo:.1f} mm, Y={recuo_y:.1f} mm; "
                   f"G54 definido em X{coord_x:.3f} Y{coord_y:.3f}.")
            registrar_log(msg, "ok")
            return True, msg
        except Exception as exc:
            self.invalidar_home_xy("Home XY interrompido")
            erro = str(exc)
            self.home_xy_estado.update({"concluido": False, "fase": "Home XY interrompido", "erro": erro})
            registrar_log(f"HOME XY NAO CONCLUIDO: {erro}", "erro")
            # Se a busca iniciou, nao presumir que a fila de jog esteja vazia.
            # Usa a mesma parada de abortamento; nao repete a busca.
            # Recuperacao bem-sucedida ja cancelou Jog e confirmou dois Idle.
            # Nao apagar uma sessao recuperada por reset desnecessario.
            recuperada = ("Jog cancelado e comunicacao recuperada." in erro)
            if busca_iniciada and not operacao_cancelada() and not recuperada:
                self.parar_grbl()
            return False, erro
        finally:
            self.home_xy_estado["ativo"] = False

def executar_comando_terminal_integrado(texto_cmd, ctrl_grbl):
    cmd = (texto_cmd or "").strip()
    if not cmd:
        return {"ok": True, "resposta": ""}

    up = cmd.upper()

    if up in ("HELP", "AJUDA", "?HELP"):
        ajuda = (
            "=== COMANDOS DO TERMINAL INTEGRADO (UGS + SMART MATRIX) ===\n"
            "  [GRBL / UGS]  $$ (Consultar EEPROM) | $# (Offsets) | $G (Modais) | $I (Info) | $N (Startup)\n"
            "                $X (Destravar; requer novo Home) | RESET / CTRL+X | ! (Pausar) | ~ (Retomar)\n"
            "  [CALIBRACAO XY] $100/$101 (passos/mm), $110/$111 (velocidade), $120/$121 (aceleracao).\n"
            "                  Ex.: $101=38.632. Altere com a maquina parada. Passos/mm exigem novo Home.\n"
            "  [ORIGEM 0,0]  X logico negativo = X GRBL positivo; Y direto. Movimentos G1 X/Y usam coordenadas logicas.\n"
            "                ? e $# exibem dados NATIVOS GRBL; Home usa sentidos NATIVOS.\n"
            "  [PINOS Z]     PINOS (Mostra sequencia GPIO [5, 6, 16, 27, 23, 17, 24, 25] e pulsos)\n"
            "                Z1 a Z8 (Dispara nivel Z) | TESTE_Z (Testa reles 1 a 8) | SEQ_Z (Sequencia 1..8)\n"
            "                MS=10 ou MS=15,10,10 (Configura duracao do pulso ON, OFF e Pausa em ms)\n"
            "                PULSOS=7 (Define no de pulsos padrao para todos os niveis)\n"
            "                PULSOS_NIVEL=1,2,3,4,5,6,7,8 (Define quantos pulsos em cada nivel Z1..Z8)"
        )
        registrar_terminal("TX", f">>> {cmd}", "cmd")
        for l in ajuda.splitlines():
            registrar_terminal("SYS", l, "info")
        return {"ok": True, "resposta": ajuda}

    if up.startswith(("ORIGEM", "SINAL_X")):
        return {"ok":False,"resposta":"Geometria fixa: X logico negativo = X GRBL positivo; Y direto. Use Home."}

    if up == "PINOS":
        registrar_terminal("TX", ">>> PINOS", "cmd")
        cfg = obter_estado_config_z()
        mapa_str = " | ".join(
            f"Z{i+1}->GPIO {cfg['pinos_gpio_z'][i]} ({cfg['pulsos_por_nivel'][i]} pulsos)"
            for i in range(NIVEIS_MAX)
        )
        msg = (
            f"Ordem Oficial Cabeçote: {cfg['pinos_gpio_z']} | "
            f"Pulso ON={cfg['z_on_ms']}ms, OFF={cfg['z_off_ms']}ms, Pausa={cfg['pausa_z_ms']}ms | "
            f"{mapa_str}"
        )
        registrar_terminal("SYS", msg, "ok")
        return {"ok": True, "resposta": msg, "config_z": cfg}

    if up in ("Z1", "Z2", "Z3", "Z4", "Z5", "Z6", "Z7", "Z8"):
        nv = int(up[1])
        registrar_terminal("TX", f">>> {up} (GPIO {PINOS_GPIO_Z[nv-1]})", "cmd")
        if (_tipo_operacao == "job"):
            return {"ok": False, "resposta": "Z manual bloqueado durante job."}
        ok, info = acionar_eixo_z(nv)
        msg = (f"Nivel Z{nv} (GPIO {info['pino_gpio']}) acionado: {info['pulsos']} pulsos em {info['tempo_ms']} ms" if ok else info.get("erro","Z bloqueado"))
        registrar_terminal("RX", msg, "ok" if ok else "erro")
        return {"ok": ok, "resposta": msg}

    if up in ("TESTE_Z", "T"):
        registrar_terminal("TX", f">>> {up}", "cmd")
        if (_tipo_operacao == "job"):
            return {"ok": False, "resposta": "Teste Z bloqueado durante job."}
        ok_teste = testar_reles_um_a_um()
        return {"ok": bool(ok_teste), "resposta": "Teste dos 8 reles concluido." if ok_teste else "Teste Z bloqueado/interrompido."}

    if up == "SEQ_Z":
        registrar_terminal("TX", ">>> SEQ_Z", "cmd")
        if (_tipo_operacao == "job"):
            return {"ok": False, "resposta": "Sequencia Z bloqueada durante job."}
        ok_seq = acionar_sequencia_cabecote(ate_nivel=NIVEIS_MAX)
        return {"ok": bool(ok_seq), "resposta": f"Sequencia {PINOS_GPIO_Z} concluida." if ok_seq else "Sequencia Z interrompida."}

    if up.startswith(("MS=", "ON_MS=")):
        registrar_terminal("TX", f">>> {cmd}", "cmd")
        val_str = cmd.split("=", 1)[1].strip()
        partes = [float(x.strip()) for x in val_str.split(",") if x.strip()]
        on_ms = partes[0] if len(partes) >= 1 else None
        off_ms = partes[1] if len(partes) >= 2 else on_ms
        pausa_ms = partes[2] if len(partes) >= 3 else None
        cfg = configurar_parametros_pulsos_z(on_ms=on_ms, off_ms=off_ms, pausa_ms=pausa_ms)
        return {"ok": True, "resposta": "Tempo de pulso (ms) atualizado.", "config_z": cfg, "atualizar_matriz": True}

    if up.startswith("OFF_MS="):
        registrar_terminal("TX", f">>> {cmd}", "cmd")
        off_ms = float(cmd.split("=", 1)[1].strip())
        cfg = configurar_parametros_pulsos_z(off_ms=off_ms)
        return {"ok": True, "resposta": "Tempo OFF (ms) atualizado.", "config_z": cfg, "atualizar_matriz": True}

    if up.startswith("PAUSA_MS="):
        registrar_terminal("TX", f">>> {cmd}", "cmd")
        pausa_ms = float(cmd.split("=", 1)[1].strip())
        cfg = configurar_parametros_pulsos_z(pausa_ms=pausa_ms)
        return {"ok": True, "resposta": "Pausa antes de Z (ms) atualizada.", "config_z": cfg, "atualizar_matriz": True}

    if up.startswith("PULSOS="):
        registrar_terminal("TX", f">>> {cmd}", "cmd")
        n_p = int(cmd.split("=", 1)[1].strip())
        cfg = configurar_parametros_pulsos_z(
            num_pulsos_fixo=n_p, pulsos_por_nivel=[n_p] * NIVEIS_MAX, usar_fixo=True
        )
        return {"ok": True, "resposta": f"Pulsos configurados para {n_p} em todos os niveis.", "config_z": cfg, "atualizar_matriz": True}

    if up.startswith("PULSOS_NIVEL="):
        registrar_terminal("TX", f">>> {cmd}", "cmd")
        lista_str = cmd.split("=", 1)[1].strip()
        cfg = configurar_parametros_pulsos_z(pulsos_por_nivel=lista_str, usar_fixo=False)
        return {"ok": True, "resposta": "Tabela de pulsos por nivel atualizada.", "config_z": cfg, "atualizar_matriz": True}

    if up in ("RESET", "CTRL+X", "CTRL-X", "0X18"):
        ok = ctrl_grbl.soft_reset()
        return {"ok": ok, "resposta": "Parada e reset enviados; refaca Home." if ok else "Falha de parada; use E-stop fisico."}

    if up == "?":
        registrar_terminal("TX", ">>> ?", "cmd")
        ok, detalhe = ctrl_grbl.consultar_status_diagnostico()
        registrar_terminal("RX", detalhe, "info" if ok else "erro")
        return {"ok": ok, "resposta": detalhe}

    if up == "!":
        ok, msg = ctrl_grbl.controlar_pausa(True)
        return {"ok": ok, "resposta": msg}

    if up == "~":
        ok, msg = ctrl_grbl.controlar_pausa(False)
        return {"ok": ok, "resposta": msg}

    m = re.fullmatch(r"(?:G21\s+)?(?:G54\s+)?(?:G90\s+)?G0?[01]\s+X(-?\d+(?:\.\d+)?)\s+Y(-?\d+(?:\.\d+)?)(?:\s+F(\d+(?:\.\d+)?))?",up)
    if m:
        bloquear_z_fisico("Movimento manual pelo terminal")
        ok,st,det=ctrl_grbl.mover_xy_e_aguardar(float(m[1]),float(m[2]),feed=float(m[3] or 100))
        return {"ok":ok,"resposta":det or st}
    ajuste = re.fullmatch(r"\$(100|101|110|111|120|121)\s*=\s*(\d+(?:[.,]\d+)?)", up)
    if ajuste:
        codigo, valor = ajuste[1], ajuste[2].replace(",", ".")
        if not math.isfinite(float(valor)) or float(valor) <= 0:
            return {"ok": False, "resposta": "Informe um valor positivo e finito."}
        ok, resp = ctrl_grbl.gravar_parametro_grbl(codigo, valor)
        if ok:
            msg = f"${codigo}={valor} gravado no GRBL."
            if codigo in ("100", "101"):
                msg += " Passos/mm alterados: execute novo Home XY."
            registrar_terminal("SYS", msg, "ok")
            return {"ok": True, "resposta": msg}
        return {"ok": False, "resposta": resp}
    if up not in ("$$","$#","$G","$I","$N","$X","G21","G90","G54"):
        return {"ok":False,"resposta":"Comando nao permitido. Use HELP para consultas, movimentos XY e ajustes $100/$101/$110/$111/$120/$121."}
    timeout_cmd = 8.0
    ok, resp = ctrl_grbl.enviar_comando(cmd, timeout=timeout_cmd, logar=True, registrar_no_terminal=True)
    # Consultas de linha ja tem resposta propria; nao criar outro '?'.
    if up not in ("$$", "$#", "$G", "$I", "$N"):
        ctrl_grbl.atualizar_status()
    return {"ok": ok, "resposta": resp}


@dataclass(frozen=True)
class ConfiguracaoHomeXY:
    direcao_x: int = HOME_DIRECOES_GRBL[0]
    direcao_y: int = HOME_DIRECOES_GRBL[1]
    curso_x: float = HOME_AUTO_CURSO_MAX_MM
    curso_y: float = HOME_AUTO_CURSO_MAX_MM
    coord_x: float = 0.0
    coord_y: float = 0.0
    passo: float = HOME_AUTO_TRECHO_MM
    feed: float = HOME_AUTO_FEED
    recuo: float = HOME_AUTO_RECUO_X_MM
    recuo_y: float = HOME_AUTO_RECUO_Y_MM
    seguranca_confirmada: bool = False

    @classmethod
    def validar(cls, **parametros):
        cfg = cls(**parametros)
        if cfg.seguranca_confirmada is not True:
            raise ValueError("Confirme percurso livre, alimentacao dos drivers e parada eletrica independente.")
        if (cfg.direcao_x, cfg.direcao_y) != HOME_DIRECOES_GRBL:
            raise ValueError("Home desta bancada exige busca nativa X- e Y-. Nenhum movimento enviado.")
        if not all(isinstance(v, (int,float)) and not isinstance(v,bool) and math.isfinite(v)
                   for v in (cfg.curso_x,cfg.curso_y,cfg.coord_x,cfg.coord_y,cfg.passo,cfg.feed,cfg.recuo,cfg.recuo_y)):
            raise ValueError("Parametros Home devem ser numeros finitos.")
        if not (1.0 <= cfg.curso_x <= HOME_AUTO_CURSO_MAX_MM and 1.0 <= cfg.curso_y <= HOME_AUTO_CURSO_MAX_MM):
            raise ValueError("Limite de busca X/Y deve estar entre 1 e 300 mm.")
        if not (0.1 <= cfg.passo <= 10.0 and 20.0 <= cfg.feed <= 600.0):
            raise ValueError("Home requer segmento 0,1..10 mm e feed 20..600 mm/min.")
        if (cfg.coord_x,cfg.coord_y) != (0.0,0.0):
            raise ValueError("Home fisico e G54 (0,0); nao depende da grade.")
        if not (0.1 <= cfg.recuo <= 100.0 and 0.1 <= cfg.recuo_y <= 100.0):
            raise ValueError("Recuos X/Y devem estar entre 0,1 e 100 mm por eixo.")
        return cfg


def iniciar_home_xy_em_background(grbl, **parametros):
    """Entrada unica; valida antes de reservar e nao modifica chaves virtuais."""
    try:
        cfg = ConfiguracaoHomeXY.validar(**parametros)
    except (TypeError, ValueError) as exc:
        return False, str(exc)
    if not grbl.ser or grbl.conexao_real == grbl.modo_simulacao:
        return False, "Conecte GRBL fisico ou simulador antes de iniciar Home XY."
    if not reservar_operacao("home"):
        return False, "Maquina ocupada com job, comando manual ou parada."
    bloquear_z_fisico("Home XY reservado: somente motores X/Y autorizados")
    grbl.invalidar_home_xy("Home XY solicitado")
    grbl.home_xy_estado.update({"ativo": True, "concluido": False, "fase": "Preparando Home XY",
                                "eixo": "", "erro": "", "passos": 0})
    def _worker():
        try:
            if not operacao_cancelada():
                grbl.executar_home_xy_chaves(**vars(cfg))
            else:
                grbl.home_xy_estado.update({"fase": "Home cancelado antes do inicio", "erro": "Abortado"})
        finally:
            grbl.home_xy_estado["ativo"] = False
            liberar_operacao()
    try:
        threading.Thread(target=_worker, daemon=True, name="home-xy-chaves").start()
    except Exception as exc:
        grbl.home_xy_estado.update({"ativo": False, "concluido": False, "erro": str(exc),
                                    "fase": "Home nao iniciado"})
        liberar_operacao()
        return False, f"Nao foi possivel iniciar Home XY: {exc}"
    return True, "Home XY iniciou; acompanhe o estado e use Abortar para interromper."


# ==============================================================================
# SECAO 4: PIPELINE DE VISAO COMPUTACIONAL E REDE NEURAL DEEPLABV3+ (INT8 ONNX)
# ==============================================================================

try:
    import onnxruntime as ort
except ImportError:
    ort = None

try:
    from scipy.ndimage import distance_transform_edt
except ImportError:
    distance_transform_edt = None

IMAGENET_MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
IMAGENET_STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)


def calcular_niveis_por_distancia(mascara_binaria, niveis_max=NIVEIS_MAX):
    if not np.any(mascara_binaria):
        return np.zeros_like(mascara_binaria, dtype=np.uint8)

    if distance_transform_edt is not None:
        dist = distance_transform_edt(mascara_binaria)
    else:
        dist = mascara_binaria.astype(np.float32)
        for _ in range(8):
            padded = np.pad(dist, 1, mode="constant", constant_values=0)
            vizinhos = np.minimum(
                np.minimum(padded[:-2, 1:-1], padded[2:, 1:-1]),
                np.minimum(padded[1:-1, :-2], padded[1:-1, 2:])
            )
            dist = np.where(mascara_binaria > 0, vizinhos + 1.0, 0.0)

    d_max = float(dist.max())
    if d_max <= 0:
        return np.zeros_like(mascara_binaria, dtype=np.uint8)
    normalizado = dist / d_max
    niveis = np.ceil(normalizado * niveis_max).astype(np.uint8)
    niveis[mascara_binaria == 0] = 0
    return np.clip(niveis, 0, niveis_max)


def calcular_niveis_por_luminancia(img_gray_100x100, mascara_binaria, niveis_max=NIVEIS_MAX):
    if not np.any(mascara_binaria):
        return np.zeros_like(mascara_binaria, dtype=np.uint8)
    pixels_ativos = img_gray_100x100[mascara_binaria > 0].astype(np.float32)
    v_min, v_max = float(pixels_ativos.min()), float(pixels_ativos.max())
    if v_max - v_min < 1e-5:
        out = np.zeros_like(mascara_binaria, dtype=np.uint8)
        out[mascara_binaria > 0] = niveis_max
        return out
    norm = (img_gray_100x100.astype(np.float32) - v_min) / (v_max - v_min)
    niveis = np.ceil(norm * niveis_max).astype(np.uint8)
    niveis[mascara_binaria == 0] = 0
    return np.clip(niveis, 1, niveis_max) * (mascara_binaria > 0).astype(np.uint8)


def carregar_sessao_onnx():
    global _sessao_onnx, _input_name_onnx, _input_hw_onnx
    if _sessao_onnx is not None:
        return _sessao_onnx, _input_name_onnx
    if ort is None or not os.path.isfile(NOME_MODELO):
        return None, None
    try:
        t0 = time.perf_counter()
        opcoes = ort.SessionOptions()
        opcoes.intra_op_num_threads = 4
        opcoes.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        _sessao_onnx = ort.InferenceSession(
            NOME_MODELO,
            sess_options=opcoes,
            providers=["CPUExecutionProvider"],
        )
        inp = _sessao_onnx.get_inputs()[0]
        _input_name_onnx = inp.name
        shape = inp.shape
        if (
            isinstance(shape, (list, tuple))
            and len(shape) == 4
            and isinstance(shape[2], int)
            and isinstance(shape[3], int)
            and shape[2] > 0
            and shape[3] > 0
        ):
            _input_hw_onnx = (int(shape[2]), int(shape[3]))
        dt = (time.perf_counter() - t0) * 1000.0
        registrar_log(f"Modelo ONNX ({_input_hw_onnx[0]}x{_input_hw_onnx[1]}) carregado em {dt:.1f} ms.")
        return _sessao_onnx, _input_name_onnx
    except Exception as e:
        registrar_log(f"Aviso ONNX: {e}. Usando segmentacao geometrica Otsu/Gradiente.")
        _sessao_onnx = None
        _input_name_onnx = None
        return None, None


def _segmentar_fallback_otsu(img_pil, limiar_ia=LIMIAR_IA_PADRAO):
    img_gray = img_pil.convert("L").resize(TAMANHO_MATRIZ, Image.Resampling.BILINEAR)
    arr = np.asarray(img_gray, dtype=np.float32) / 255.0
    borda = np.concatenate([arr[0, :], arr[-1, :], arr[:, 0], arr[:, -1]])
    fundo_claro = float(np.median(borda)) > 0.5
    saliencia = (1.0 - arr) if fundo_claro else arr
    limiar = float(np.clip(limiar_ia, 0.10, 0.90))
    mascara = (saliencia >= limiar).astype(np.uint8)
    if np.mean(mascara) < 0.01:
        med = float(np.mean(saliencia))
        mascara = (saliencia > med).astype(np.uint8)
    return mascara, (arr * 255.0).astype(np.uint8)


def processar_imagem_para_matriz(
    caminho_ou_pil,
    modo_profundidade=None,
    niveis_max=NIVEIS_MAX,
    limiar_ia=LIMIAR_IA_PADRAO,
    inverter_mascara=False,
):
    if modo_profundidade is None:
        modo_profundidade = MODO_PROFUNDIDADE
    t0 = time.perf_counter()

    if Image is None:
        raise RuntimeError("Biblioteca Pillow indisponivel; nao foi possivel processar a imagem.")

    if isinstance(caminho_ou_pil, str):
        img_pil = Image.open(caminho_ou_pil).convert("RGB")
    else:
        img_pil = caminho_ou_pil.convert("RGB")

    sessao, input_name = carregar_sessao_onnx()
    if sessao is not None and input_name is not None:
        try:
            hw_h, hw_w = _input_hw_onnx
            img_in = img_pil.resize((hw_w, hw_h), Image.Resampling.BILINEAR)
            arr_in = np.asarray(img_in, dtype=np.float32) / 255.0
            arr_in = (arr_in - IMAGENET_MEAN) / IMAGENET_STD
            tensor = np.transpose(arr_in, (2, 0, 1))[np.newaxis, ...].astype(np.float32)
            saida = sessao.run(None, {input_name: tensor})[0]
            if saida.ndim == 4:
                logits = saida[0]
                if logits.shape[0] > 1:
                    exp_l = np.exp(logits - np.max(logits, axis=0, keepdims=True))
                    probs = exp_l / np.sum(exp_l, axis=0, keepdims=True)
                    fg_prob = 1.0 - probs[0]
                    pred = (fg_prob >= float(limiar_ia)).astype(np.uint8)
                else:
                    pred = (logits[0] >= float(limiar_ia)).astype(np.uint8)
            else:
                pred = (saida[0] > 0).astype(np.uint8)

            mask_pil = Image.fromarray((pred * 255).astype(np.uint8)).resize(
                TAMANHO_MATRIZ, Image.Resampling.NEAREST
            )
            mascara = (np.asarray(mask_pil) > 127).astype(np.uint8)
            img_gray_100 = np.asarray(
                img_pil.convert("L").resize(TAMANHO_MATRIZ, Image.Resampling.BILINEAR),
                dtype=np.uint8,
            )
        except Exception as e:
            registrar_log(f"Fallback segmentacao: {e}")
            mascara, img_gray_100 = _segmentar_fallback_otsu(img_pil, limiar_ia)
    else:
        mascara, img_gray_100 = _segmentar_fallback_otsu(img_pil, limiar_ia)

    if inverter_mascara:
        mascara = 1 - mascara

    if modo_profundidade == "luminancia":
        matriz = calcular_niveis_por_luminancia(img_gray_100, mascara, niveis_max)
    elif modo_profundidade == "binario":
        matriz = (mascara > 0).astype(np.uint8) * int(niveis_max)
    else:
        matriz = calcular_niveis_por_distancia(mascara, niveis_max)

    # O processamento legado usa canvas 100x100. Restaurar proporcao original
    # com letterbox antes de encaixar na janela de pinos.
    iw,ih=img_pil.size
    w,h=max(1,round(100*iw/max(iw,ih))),max(1,round(100*ih/max(iw,ih)))
    red=np.asarray(Image.fromarray(matriz.astype(np.uint8)).resize((w,h),Image.Resampling.NEAREST))
    matriz=red
    tempo_ms = (time.perf_counter() - t0) * 1000.0
    registrar_log(f"Inferencia IA concluida ({tempo_ms:.1f} ms)")
    return matriz.astype(np.uint8), tempo_ms


def processar_imagem_cinza_para_matriz(caminho_ou_pil, niveis_max=NIVEIS_MAX):
    """Mapa direto de luminancia: preto=0, branco=Z8, sem segmentacao/ONNX."""
    if Image is None:
        raise RuntimeError("Biblioteca Pillow indisponivel.")
    if not isinstance(niveis_max, int) or not 1 <= niveis_max <= NIVEIS_MAX:
        raise ValueError("Quantidade de niveis invalida.")
    t0 = time.perf_counter()
    if isinstance(caminho_ou_pil, str):
        with Image.open(caminho_ou_pil) as arquivo:
            rgba = arquivo.convert("RGBA")
    else:
        rgba = caminho_ou_pil.convert("RGBA")
    # Pixels transparentes nao devem criar pinos ativos.
    fundo = Image.new("RGBA", rgba.size, (0, 0, 0, 255))
    cinza = Image.alpha_composite(fundo, rgba).convert("L")
    iw, ih = cinza.size
    escala = min(TAMANHO_MATRIZ[1] / iw, TAMANHO_MATRIZ[0] / ih)
    w, h = max(1, round(iw * escala)), max(1, round(ih * escala))
    amostra = cinza.resize((w, h), Image.Resampling.NEAREST)
    # Quantizacao fixa e arredondada: sem normalizar contraste nem forcar Z>=1.
    pixels = np.asarray(amostra, dtype=np.uint16)
    matriz = ((pixels * niveis_max + 127) // 255).astype(np.uint8)
    tempo_ms = (time.perf_counter() - t0) * 1000.0
    registrar_log(f"Imagem em tons de cinza sem IA ({tempo_ms:.1f} ms).")
    return matriz, tempo_ms


def gerar_padrao_teste(nome, niveis_max=NIVEIS_MAX):
    h, w = TAMANHO_MATRIZ
    yy, xx = np.mgrid[0:h, 0:w]
    cx, cy = (w - 1) / 2.0, (h - 1) / 2.0
    nome = str(nome or "").lower().strip()

    if nome == "piramide":
        dx = np.abs(xx - cx) / (w * 0.38)
        dy = np.abs(yy - cy) / (h * 0.38)
        d = np.maximum(dx, dy)
        val = np.clip(1.0 - d, 0.0, 1.0)
        return np.round(val * niveis_max).astype(np.uint8)

    if nome == "ondas":
        r = np.sqrt((xx - cx) ** 2 + (yy - cy) ** 2)
        mask = r <= 42.0
        val = (np.cos(r * 0.28) + 1.0) * 0.5
        out = np.round(val * (niveis_max - 1) + 1).astype(np.uint8)
        out[~mask] = 0
        return out

    if nome == "anel":
        r = np.sqrt((xx - cx) ** 2 + (yy - cy) ** 2)
        anel = np.exp(-((r - 26.0) ** 2) / (2.0 * (5.5 ** 2)))
        centro = np.exp(-(r ** 2) / (2.0 * (7.0 ** 2)))
        val = np.maximum(anel, centro)
        out = np.round(val * niveis_max).astype(np.uint8)
        out[val < 0.15] = 0
        return out

    raise ValueError("Padrao de teste desconhecido ou removido.")



# ==============================================================================
# SECAO 5: GERACAO DE TRAJETORIA SERPENTINA (COM ORIGEM NA DIREITA) E EXECUCAO
# ==============================================================================

def montar_pontos(matriz):
    """Serpentina: primeira coluna ativa da direita, de baixo para cima.
    Alterna por coluna ativa; ignora Z0. Home G54 fica no inferior direito.
    """
    pontos = []
    alt, larg = matriz.shape
    colunas_x = range(larg - 1, -1, -1)

    passo_col = 0
    for x in colunas_x:
        ys = range(alt - 1, -1, -1) if (passo_col % 2 == 0) else range(alt)
        algum_na_coluna = False
        for y in ys:
            nivel = int(matriz[y, x])
            if nivel > 0:
                pontos.append((x, y, nivel))
                algum_na_coluna = True
        if algum_na_coluna:
            passo_col += 1
    return pontos


def compilar_matriz_para_estudio(matriz, modo_operacao="Matriz de pinos"):
    """
    Compila a matriz 100x100 em instrucoes G-Code e pontos de trajetoria,
    usando `indice_para_mm_fisico(x_idx, y_idx)` para que as coordenadas X/Y em mm
    reflitam exatamente a origem fisica configurada (Direita = 0,0 por padrao).
    """
    t0 = time.perf_counter()
    pontos = [
        (xi, yi, nivel) for xi, yi, nivel in montar_pontos(matriz)
        if ponto_na_janela_plotagem(*indice_para_mm_fisico(xi, yi))
    ]
    cfg_z = obter_estado_config_z()
    on_ms = cfg_z["z_on_ms"]
    off_ms = cfg_z["z_off_ms"]

    linhas_gcode = [
        "G21 ; unidades em mm",
        "G90 ; posicionamento absoluto",
        "G54 ; coordenadas LOGICAS Smart Matrix: X negativo = X GRBL positivo; nao enviar diretamente ao GRBL",
    ] if pontos else []

    trajetoria_ui = []
    for x_i, y_i, nivel in pontos:
        x_mm, y_mm = indice_para_mm_fisico(x_i, y_i)
        idx_pino = max(0, min(len(PINOS_GPIO_Z) - 1, int(nivel) - 1))
        pino_bcm = PINOS_GPIO_Z[idx_pino]
        qtd_pulsos = obter_pulsos_para_nivel(nivel)

        linhas_gcode.append(
            f"G1 X{x_mm:.3f} Y{y_mm:.3f} F{FEED_RATE:.0f} ; pino_img=({x_i},{y_i}) nivel={nivel}"
        )
        linhas_gcode.append(
            f"M42 P1 ; Z_LEVEL={nivel} GPIO={pino_bcm} PULSOS={qtd_pulsos} ON_MS={on_ms} OFF_MS={off_ms} IDX=({x_i},{y_i})"
        )
        trajetoria_ui.append({
            "x": int(x_i),
            "y": int(y_i),
            "x_mm": round(float(x_mm), 3),
            "y_mm": round(float(y_mm), 3),
            "nivel": int(nivel),
            "gpio": int(pino_bcm),
            "pulsos": int(qtd_pulsos),
        })

    if VOLTAR_ORIGEM and pontos:
        inicio_home = ponto_home_xy()
        linhas_gcode.append(f"G0 X{inicio_home[0]:.3f} Y{inicio_home[1]:.3f} ; retorna ao Home G54 (0,0)")

    dt_ms = (time.perf_counter() - t0) * 1000.0
    ESTADO_ESTUDIO["matriz"] = matriz.tolist()
    ESTADO_ESTUDIO["pontos"] = trajetoria_ui
    ESTADO_ESTUDIO["linhas_gcode"] = linhas_gcode
    ESTADO_ESTUDIO["resumo"].update({
        "modo_operacao": modo_operacao,
        "pontos_ativos": len(pontos),
        "linhas_gcode_total": len(linhas_gcode),
        "tempo_geracao_gcode_ms": round(dt_ms, 2),
    })
    registrar_log(f"Compilacao G-Code ({dt_ms:.2f} ms | {len(pontos)} pinos | G54 X negativo / Y positivo)")
    return linhas_gcode, trajetoria_ui, dt_ms


# ==============================================================================
# ESTADO E RESERVA EXCLUSIVA DAS OPERACOES DA MAQUINA
# ==============================================================================

_job_lock = threading.Lock()
_tipo_operacao = None  # None = livre; job = plotagem; demais = operacao manual/Home
_geracao_operacao = 0
_paradas_em_curso = 0
_job_pausado = False


def reservar_operacao(tipo):
    """Reserva unica; nao limpa abortamento durante outro worker/parada."""
    global _tipo_operacao, _geracao_operacao, _job_pausado
    with _job_lock:
        if tipo is None or _tipo_operacao is not None or _paradas_em_curso:
            return False
        _geracao_operacao += 1
        _tipo_operacao = tipo
        _job_pausado = False
        abortar_job_evento.clear()
        return True


def liberar_operacao():
    global _tipo_operacao, _job_pausado
    with _job_lock:
        _tipo_operacao = None
        _job_pausado = False


def iniciar_solicitacao_parada():
    global _job_pausado, _paradas_em_curso
    with _job_lock:
        _paradas_em_curso += 1
        _job_pausado = False
        abortar_job_evento.set()


def finalizar_solicitacao_parada():
    global _paradas_em_curso
    with _job_lock:
        _paradas_em_curso -= 1


def operacao_cancelada():
    return abortar_job_evento.is_set() or not sistema_ativo.is_set()


_job_progresso = {
    "ativo": False,
    "pausado": False,
    "atual": 0,
    "total": 0,
    "x_idx": 99,
    "y_idx": 0,
    "x_mm": 0.0,
    "y_mm": 0.0,
    "nivel_z": 0,
    "gpio_atual": 0,
    "pulsos_atuais": 0,
    "inicio_ts": 0.0,
    "aguardando_primeiro_pino": None,
}


def validar_janela_calibrada():
    return (True, "") if obter_indices_janela_plotagem() else (False,"Area sem centros de pinos.")


def analisar_gcode_hibrido(texto):
    """Interpreta e valida TODO o arquivo, sem mover a maquina."""
    if not isinstance(texto, str) or not texto.strip():
        raise ValueError("Arquivo G-code vazio.")
    if len(texto.encode("utf-8")) > 3_000_000:
        raise ValueError("Arquivo G-code excede 3 MB.")
    linhas = texto.splitlines()
    if len(linhas) > 80_000:
        raise ValueError("Limite de 80.000 linhas excedido.")

    programa = []
    houve_xy = False
    numero = r"[+-]?(?:\d+(?:\.\d*)?|\.\d+)"
    padrao_mov = re.compile(r"G0?([01])\s*((?:[XYF]\s*" + numero + r"\s*)+)$")

    for indice, linha in enumerate(linhas, 1):
        corpo, _, comentario = linha.partition(";")
        corpo = re.sub(r"\([^)]*\)", "", corpo).strip().upper()
        if not corpo:
            continue
        bloco = {"linha": indice, "texto": linha.rstrip()}
        if corpo in ("G21", "G90", "G54"):
            bloco.update(tipo="config", comando=corpo)
        elif re.fullmatch(r"G0?4\s*P0(?:\.0+)?", corpo):
            bloco.update(tipo="sync")
        elif corpo in ("M3 S1000", "M3S1000", "M5"):
            bloco.update(tipo="marcador")
        elif re.fullmatch(r"Z[1-8]", corpo):
            bloco.update(tipo="z", nivel=int(corpo[1:]))
        elif re.fullmatch(r"M42\s*P1", corpo):
            nivel_info = re.search(r"\bZ_LEVEL\s*=\s*([1-8])\b", comentario, re.I)
            if not nivel_info:
                raise ValueError(f"Linha {indice}: M42 requer comentario Z_LEVEL=1..8.")
            nivel = int(nivel_info.group(1))
            bloco.update(tipo="z", nivel=nivel)
            for chave, destino in (
                ("GPIO", "gpio"), ("PULSOS", "pulsos"),
                ("ON_MS", "on_ms"), ("OFF_MS", "off_ms"),
            ):
                encontrado = re.search(r"\b" + chave + r"\s*=\s*(\d+(?:\.\d+)?)\b", comentario, re.I)
                if encontrado:
                    valor = float(encontrado.group(1))
                    if destino in ("gpio", "pulsos"):
                        if not valor.is_integer():
                            raise ValueError(f"Linha {indice}: {chave} precisa ser inteiro.")
                        valor = int(valor)
                    bloco[destino] = valor
            if "gpio" in bloco and bloco["gpio"] != PINOS_GPIO_Z[nivel - 1]:
                raise ValueError(f"Linha {indice}: GPIO nao corresponde ao nivel Z{nivel}.")
            if "pulsos" in bloco and not (1 <= bloco["pulsos"] <= 500):
                raise ValueError(f"Linha {indice}: PULSOS fora de 1..500.")
            if "on_ms" in bloco and not (1 <= bloco["on_ms"] <= 2000):
                raise ValueError(f"Linha {indice}: ON_MS fora de 1..2000.")
            if "off_ms" in bloco and not (0 <= bloco["off_ms"] <= 2000):
                raise ValueError(f"Linha {indice}: OFF_MS fora de 0..2000.")
        else:
            mov = padrao_mov.fullmatch(corpo)
            if not mov:
                raise ValueError(
                    f"Linha {indice}: comando nao suportado ({corpo}). "
                    "G0/G1 aceitam somente X,Y,F; para o mecanismo Z use Z1..Z8 "
                    "ou M42 P1 ; Z_LEVEL=N."
                )
            parametros = {}
            for eixo, valor in re.findall(r"([XYF])\s*(" + numero + r")", mov.group(2)):
                if eixo in parametros:
                    raise ValueError(f"Linha {indice}: parametro {eixo} duplicado.")
                numero_float = float(valor)
                if not math.isfinite(numero_float):
                    raise ValueError(f"Linha {indice}: valor nao finito.")
                parametros[eixo] = numero_float
            if "F" in parametros and not (0 < parametros["F"] <= 5000):
                raise ValueError(f"Linha {indice}: Feed deve estar em (0,5000] mm/min.")
            if "X" not in parametros and "Y" not in parametros:
                raise ValueError(f"Linha {indice}: movimento sem X/Y.")
            bloco.update(tipo="xy", x=parametros.get("X"),
                         y=parametros.get("Y"), feed=parametros.get("F"))
            houve_xy = True

        if bloco["tipo"] == "z" and not houve_xy:
            raise ValueError(f"Linha {indice}: Z exige movimento XY anterior.")
        programa.append(bloco)

    if not programa or not any(item["tipo"] == "xy" for item in programa):
        raise ValueError("Arquivo sem movimentos XY.")
    return programa



def gerar_preview_gcode_malha(programa, max_trechos=5000):
    """Previa SOMENTE visual do G-code importado, sem alterar a execucao.

    Cada bloco Z1..Z8 define a altura do pino no ultimo XY explicito,
    com conversao fisica pelo mesmo modelo bilinear dos quatro cantos.
    Linhas G0/G1 sao trajetoria visual, NUNCA pulsos de Z.
    """
    altura, largura = TAMANHO_MATRIZ
    matriz = [[0] * largura for _ in range(altura)]
    tracos = []
    pontos_z_continuos = []
    x = y = None
    anterior = None
    z_comando = 0
    z_visivel = 0
    z_fora = 0
    z_desalinhado = 0
    movimentos_xy = 0
    movimentos_sem_posicao = 0
    max_trechos = max(0, int(max_trechos))
    total_movimentos = sum(b.get("tipo") == "xy" for b in programa)
    amostrar = max(1, math.ceil(total_movimentos / max_trechos)) if max_trechos else total_movimentos + 1

    def posicao_na_grade(xx, yy):
        return mm_fisico_para_indice(xx, yy)

    for bloco in programa:
        tipo = bloco.get("tipo")
        if tipo == "xy":
            movimentos_xy += 1
            anterior = (x, y) if x is not None and y is not None else None
            if bloco.get("x") is not None:
                x = float(bloco["x"])
            if bloco.get("y") is not None:
                y = float(bloco["y"])
            if x is None or y is None:
                movimentos_sem_posicao += 1
                continue
            if anterior is not None and len(tracos) < max_trechos and movimentos_xy % amostrar == 0:
                try:
                    p0 = posicao_na_grade(*anterior)
                    p1 = posicao_na_grade(x, y)
                except (ValueError, ZeroDivisionError):
                    continue
                if all(math.isfinite(v) for v in (*p0, *p1)):
                    g = re.match(r"^\s*G0?([01])\b", bloco.get("texto", "").upper())
                    tracos.append([
                        p0[0], p0[1], p1[0], p1[1],
                        int(g.group(1)) if g else 0,
                    ])
        elif tipo == "z":
            z_comando += 1
            if x is None or y is None:
                z_fora += 1
                continue
            try:
                gx, gy = posicao_na_grade(x, y)
            except (ValueError, ZeroDivisionError):
                z_fora += 1
                continue
            if not (math.isfinite(gx) and math.isfinite(gy) and
                    -1e-6 <= gx <= largura - 1 + 1e-6 and
                    -1e-6 <= gy <= altura - 1 + 1e-6):
                z_fora += 1
                continue
            col, lin = int(round(gx)), int(round(gy))
            centro_x, centro_y = indice_para_mm_fisico(col, lin)
            if math.hypot(x - centro_x, y - centro_y) > TOL_CENTRO_PINO_MM:
                # Nao mostrar pino fisicamente inexequivel como se fosse valido.
                z_desalinhado += 1
                continue
            if not ponto_na_janela_plotagem(x, y):
                z_fora += 1
                continue
            # A matriz discreta e apenas resumo dos pinos; o desenho usa XY
            # continuo do arquivo, inclusive quando dentro da tolerancia Z.
            matriz[lin][col] = max(matriz[lin][col], int(bloco["nivel"]))
            pontos_z_continuos.append([gx, gy, int(bloco["nivel"])])
            z_visivel += 1

    pinos_distintos = sum(bool(nivel) for linha in matriz for nivel in linha)
    notas = []
    if z_comando == 0:
        notas.append("G-code sem comandos Z1..Z8/M42: trajetoria XY, sem relevo programado.")
    if z_fora:
        notas.append(f"{z_fora} acionamentos Z fora da malha/janela ou sem XY completo.")
    if z_desalinhado:
        notas.append(f"{z_desalinhado} acionamentos Z fora dos centros dos pinos (tolerancia 0,35 mm).")
    if movimentos_sem_posicao:
        notas.append(f"{movimentos_sem_posicao} movimentos XY iniciais sem os dois eixos definidos.")
    if total_movimentos > max_trechos:
        notas.append(f"Trajetoria visual reduzida para ate {max_trechos} trechos; execucao integral preservada.")
    return {
        "matriz": matriz,
        "tracos": tracos,
        "pontos_z_continuos": pontos_z_continuos,
        "pinos_ativos": pinos_distintos,
        "acionamentos_z": z_comando,
        "acionamentos_z_visiveis": z_visivel,
        "movimentos_xy": movimentos_xy,
        "notas": notas,
    }


def validar_programa_antes_movimento(grbl, programa):
    """Valida as coordenadas de todos os blocos antes do primeiro movimento."""
    posicao = None
    st = ler_status_com_retentativa(grbl)
    leitura = grbl.capturar_posicao()
    if not avaliar_status_para_mover(st)[0] or leitura.ultimo_status_raw != st or not grbl.posicao_trabalho_confirmada(leitura):
        raise ValueError("GRBL sem posicao de trabalho confirmada antes do programa.")
    wx, wy = leitura.wpos[:2]
    for bloco in programa:
        if bloco["tipo"] == "xy":
            wx = wx if bloco["x"] is None else bloco["x"]
            wy = wy if bloco["y"] is None else bloco["y"]
            if not math.isfinite(wx) or not math.isfinite(wy) or fora_dos_limites(wx, wy):
                raise ValueError(f"Linha {bloco['linha']}: XY fora do envelope XY ({wx}, {wy}).")
            posicao = (wx, wy)
        elif bloco["tipo"] == "z":
            if "gpio" in bloco and bloco["gpio"] != PINOS_GPIO_Z[int(bloco["nivel"]) - 1]:
                raise ValueError(
                    f"Linha {bloco['linha']}: GPIO de Z{bloco['nivel']} nao corresponde ao mapa atual. "
                    "Reimporte o G-code ou restaure o mapa dos pinos."
                )
            if posicao is None:
                raise ValueError(f"Linha {bloco['linha']}: acionamento Z sem deslocamento XY anterior.")
            x, y = posicao
            if not ponto_na_janela_plotagem(x, y):
                raise ValueError(f"Linha {bloco['linha']}: Z fora da janela em ({x}, {y}).")
            if desvio_centro_malha_mm(x, y) > TOL_CENTRO_PINO_MM:
                raise ValueError(
                    f"Linha {bloco['linha']}: Z em ({x:.3f}, {y:.3f}) fora dos centros "
                    "fisicos da matriz (100x100, passo ~3 mm)."
                )
    return True



def assinatura_geometria_execucao():
    """Assinatura da geometria, janela e GPIO usada durante um job."""
    return (
        (PINO_REF_X, PINO_REF_Y, XY_X_MIN,XY_X_MAX,XY_Y_MIN,XY_Y_MAX),
        bool(USAR_JANELA_PLOTAGEM),
        float(PLOT_X_MIN), float(PLOT_X_MAX), float(PLOT_Y_MIN), float(PLOT_Y_MAX),
        tuple(PINOS_GPIO_Z),
    )


@dataclass(frozen=True)
class ConfiguracaoExecucao:
    """Contrato imutavel do job, independente dos campos editaveis da interface.

    Suporta acesso por chave para compatibilidade com o motor e testes legados.
    O mapeamento de GPIO e a calibracao sao assinaturas de verificacao, nunca
    fontes de movimentacao dinamica.
    """
    feed_rate: float
    pulsos_por_nivel: tuple
    on_ms: float
    off_ms: float
    pausa_ms: float
    assinatura_geometria: tuple
    espera_apos_z_ms: float = 0.0

    def __getitem__(self, chave):
        return getattr(self, chave)

    def get(self, chave, default=None):
        return getattr(self, chave, default)

    def to_dict(self):
        return {
            "feed_rate": self.feed_rate,
            "pulsos_por_nivel": list(self.pulsos_por_nivel),
            "on_ms": self.on_ms,
            "off_ms": self.off_ms,
            "pausa_ms": self.pausa_ms,
            "assinatura_geometria": self.assinatura_geometria,
            "espera_apos_z_ms": self.espera_apos_z_ms,
        }

    @classmethod
    def de_snapshot(cls, valores):
        if isinstance(valores, cls):
            return valores
        # Aceita o antigo dicionario como interface de transicao, sem alias.
        assinatura = copy.deepcopy(tuple(valores["assinatura_geometria"]))
        return cls(
            feed_rate=float(valores["feed_rate"]),
            pulsos_por_nivel=tuple(int(v) for v in valores["pulsos_por_nivel"]),
            on_ms=float(valores["on_ms"]), off_ms=float(valores["off_ms"]),
            pausa_ms=float(valores["pausa_ms"]),
            assinatura_geometria=assinatura,
            espera_apos_z_ms=float(valores.get("espera_apos_z_ms", 0.0)),
        )


def capturar_snapshot_parametros_job():
    """Cria uma ConfiguracaoExecucao imutavel antes da reserva do motor."""
    z = obter_estado_config_z()
    return ConfiguracaoExecucao(
        feed_rate=float(FEED_RATE),
        pulsos_por_nivel=tuple(int(v) for v in z["pulsos_por_nivel"]),
        on_ms=float(z["z_on_ms"]), off_ms=float(z["z_off_ms"]),
        pausa_ms=float(z["pausa_z_ms"]),
        assinatura_geometria=assinatura_geometria_execucao(),
        espera_apos_z_ms=max(0.0, float(ESPERA_APOS_Z_S)) * 1000.0,
    )


def validar_snapshot_geometria_job(snapshot):
    if assinatura_geometria_execucao() != snapshot["assinatura_geometria"]:
        raise RuntimeError("Geometria, janela ou pinos GPIO alterados apos preparar o trabalho. Execucao interrompida.")


def aguardar_apos_z(segundos):
    """Espera pos-Z antes do proximo XY. Pausa congela o relogio; abortar interrompe."""
    if segundos <= 0:
        return True
    fim = time.monotonic() + segundos
    while True:
        if abortar_job_evento.is_set() or not sistema_ativo.is_set():
            return False
        if _job_pausado:
            abortar_job_evento.wait(0.05)
            fim += 0.05
            continue
        restante = fim - time.monotonic()
        if restante <= 0:
            return True
        abortar_job_evento.wait(min(0.05, restante))


def aguardar_confirmacao_primeiro_pino(grbl, x, y):
    """Permite transito desde Home sem liberar pulsos em grade nao confirmada."""
    if obter_modo_z_efetivo() != "completo" or PINO_REF_CONFIRMADO:
        return
    alvo = [float(x), float(y)]
    _job_progresso["aguardando_primeiro_pino"] = alvo
    registrar_log(f"Primeiro ponto X{x:.3f} Y{y:.3f}: confirme alinhamento visual na interface. Z em repouso.", "aviso")
    limite = time.monotonic() + TEMPO_CONFIRMACAO_PINO_S
    proxima_leitura = 0.0
    try:
        while not PINO_REF_CONFIRMADO:
            if abortar_job_evento.wait(0.05) or not sistema_ativo.is_set():
                raise RuntimeError("Confirmacao do primeiro pino cancelada.")
            if not grbl.home_xy_referenciado or obter_modo_z_efetivo() != "completo":
                raise RuntimeError("Referencia Home ou modo Z invalido durante confirmacao.")
            if time.monotonic() >= limite:
                raise RuntimeError("Tempo de confirmacao do primeiro pino expirado (120 s). Z nao acionado; reinicie o ciclo.")
            if not _job_pausado and time.monotonic() >= proxima_leitura:
                st = ler_status_com_retentativa(grbl)
                leitura = grbl.capturar_posicao()
                if (not avaliar_status_para_mover(st)[0] or leitura.ultimo_status_raw != st
                        or not grbl.posicao_trabalho_confirmada(leitura)
                        or math.hypot(leitura.wpos[0]-x,leitura.wpos[1]-y)>TOL_POSICAO_XY_MM):
                    raise RuntimeError("Primeiro pino: GRBL nao confirmou posicao parada e chaves livres.")
                proxima_leitura = time.monotonic() + 0.5
        if abortar_job_evento.is_set():
            raise RuntimeError("Job abortado antes do primeiro pulso.")
    finally:
        _job_progresso["aguardando_primeiro_pino"] = None


def confirmar_primeiro_pino_job(grbl, confirmado, alvo_esperado):
    """Confirma a grade planejada sem alterar coordenadas ou recompilar o job."""
    global PINO_REF_CONFIRMADO
    alvo = _job_progresso.get("aguardando_primeiro_pino")
    if confirmado is not True or _tipo_operacao != "job" or alvo is None or alvo_esperado != alvo:
        raise ValueError("Nao ha primeiro pino deste ciclo aguardando confirmacao.")
    if abortar_job_evento.is_set() or not grbl.home_xy_referenciado or obter_modo_z_efetivo() != "completo":
        raise RuntimeError("Ciclo interrompido ou Z nao armado.")
    st = ler_status_com_retentativa(grbl)
    leitura = grbl.capturar_posicao()
    if not st.startswith("<Idle") or any(p in pinos_ativos(st) for p in "XY") or leitura.ultimo_status_raw != st or not grbl.posicao_trabalho_confirmada(leitura):
        raise RuntimeError("GRBL deve confirmar Idle, coordenadas e chaves livres.")
    x, y = leitura.wpos[:2]
    if not ponto_na_janela_plotagem(x, y) or desvio_centro_malha_mm(x,y) > TOL_CENTRO_PINO_MM or math.hypot(x-alvo[0],y-alvo[1]) > TOL_POSICAO_XY_MM:
        raise RuntimeError("Posicao reportada nao coincide com o primeiro pino planejado.")
    with _job_lock:
        if (_job_progresso.get("aguardando_primeiro_pino") is not alvo or _tipo_operacao != "job"
                or abortar_job_evento.is_set() or not grbl.home_xy_referenciado
                or obter_modo_z_efetivo() != "completo" or not grbl.posicao_trabalho_confirmada(leitura)):
            raise RuntimeError("Confirmacao expirada; ciclo interrompido.")
        PINO_REF_CONFIRMADO = True
    registrar_log("Grade confirmada no primeiro ponto. Pulsos Z sujeitos aos intertravamentos normais.", "ok")
    return True


def executar_bloco_hibrido(grbl, bloco, contexto):
    """Executa instrucoes validadas, sem encaminhar Z/M42 ao GRBL."""
    tipo = bloco["tipo"]
    cfg_job = contexto.get("config_job")
    if cfg_job is None:
        cfg_job = capturar_snapshot_parametros_job()  # chamadas legadas fora do job
    validar_snapshot_geometria_job(cfg_job)
    if tipo == "config":
        ok, resp = grbl.enviar_comando(bloco["comando"], logar=False)
        if not ok:
            raise RuntimeError(f"GRBL nao aceitou {bloco['comando']}: {resp}")
        return
    if tipo in ("sync", "marcador"):
        return
    if tipo == "xy":
        anterior = contexto.get("posicao_xy", tuple(grbl.wpos[:2]))
        x = anterior[0] if bloco["x"] is None else bloco["x"]
        y = anterior[1] if bloco["y"] is None else bloco["y"]
        feed = cfg_job["feed_rate"] if bloco["feed"] is None else bloco["feed"]
        ok, estado, detalhe = grbl.mover_xy_e_aguardar(x, y, feed=feed)
        if not ok:
            raise RuntimeError(f"GRBL rejeitou XY: {estado}; {detalhe}")
        contexto["posicao_xy"] = (x, y)
        leitura = grbl.capturar_posicao()
        if not grbl.posicao_trabalho_confirmada(leitura):
            raise RuntimeError("Posicao invalidada apos movimento XY.")
        real_x,real_y=leitura.wpos[:2]
        indice = indice_continuo_na_grade(real_x, real_y)
        xi, yi = indice if indice is not None else (None, None)
        _job_progresso.update({"x_mm": real_x, "y_mm": real_y, "x_idx": xi, "y_idx": yi})
        return
    if tipo == "z":
        pos = contexto.get("posicao_xy")
        if pos is None:
            raise RuntimeError("Z bloqueado: nenhum movimento XY concluido.")
        x, y = pos
        if not ponto_na_janela_plotagem(x,y):
            raise RuntimeError(f"Z fora da janela em X={x:.3f}, Y={y:.3f}.")
        if desvio_centro_malha_mm(x,y) > TOL_CENTRO_PINO_MM:
            raise RuntimeError("Z recusado fora do centro fisico de um pino (passo ~3 mm).")
        if not aguardar_liberacao_z():
            raise RuntimeError("Z interrompido durante pausa.")
        if cfg_job["pausa_ms"] > 0 and abortar_job_evento.wait(cfg_job["pausa_ms"] / 1000.0):
            raise RuntimeError("Z interrompido durante pausa de assentamento.")
        if not aguardar_liberacao_z():
            raise RuntimeError("Z bloqueado por pausa/abortamento.")
        aguardar_confirmacao_primeiro_pino(grbl, x, y)
        if not aguardar_liberacao_z():
            raise RuntimeError("Z interrompido antes do pulso.")
        arquivo_prevalece = bool(contexto.get("usar_parametros_arquivo", False))
        nivel = int(bloco["nivel"])
        pulsos = bloco.get("pulsos") if arquivo_prevalece else None
        on_ms = bloco.get("on_ms") if arquivo_prevalece else None
        off_ms = bloco.get("off_ms") if arquivo_prevalece else None
        ok, info = acionar_eixo_z(
            nivel,
            pulsos_override=pulsos if pulsos is not None else cfg_job["pulsos_por_nivel"][nivel-1],
            on_ms_override=on_ms if on_ms is not None else cfg_job["on_ms"],
            off_ms_override=off_ms if off_ms is not None else cfg_job["off_ms"],
            alvo_xy=(x,y),
        )
        if not ok:
            raise RuntimeError("Falha no mecanismo Z: " + str(info.get("erro", "erro desconhecido")))
        _job_progresso.update({"nivel_z": bloco["nivel"],
                               "gpio_atual": info["pino_gpio"],
                               "pulsos_atuais": info["pulsos"]})
        # Z terminou: XY fica parado ate o cabecote subir/soltar o pino.
        if not aguardar_apos_z(float(cfg_job.get("espera_apos_z_ms", 0.0)) / 1000.0):
            raise RuntimeError("Job interrompido durante a espera pos-Z.")
        return
    raise RuntimeError(f"Tipo de instrucao invalido: {tipo}")


class MotorExecucaoGCode:
    """Executor unico: controla preflight, reserva, progresso, blocos.

    Nunca recebe a matriz ou referencias para programas da interface: somente
    um programa copiado e uma ConfiguracaoExecucao congelada.
    O GRBL e o controlador Z continuam responsaveis pelos intertravamentos.
    """
    def __init__(self, grbl, programa, origem="gcode",
                 usar_parametros_arquivo=False, parametros_job=None,
                 nome_programa=None):
        self.grbl = grbl
        self.programa = copy.deepcopy(list(programa)) if programa is not None else []
        self.origem = origem
        self.usar_parametros_arquivo = bool(usar_parametros_arquivo)
        self.config_job = ConfiguracaoExecucao.de_snapshot(
            parametros_job if parametros_job is not None else capturar_snapshot_parametros_job()
        )
        self.nome_programa = nome_programa or origem

    def validar_antes_de_reservar(self):
        if not self.programa:
            return False
        try:
            validar_snapshot_geometria_job(self.config_job)
            if (hasattr(self.grbl, "home_xy_referenciado")
                    and not getattr(self.grbl, "modo_simulacao", False)
                    and not self.grbl.home_xy_referenciado):
                registrar_log("Job bloqueado: primeiro execute Home XY por chaves.", "erro")
                return False
            sentido_ok, motivo = self.grbl.validar_sentido_home_plotagem()
            if not sentido_ok:
                registrar_log(motivo, "erro")
                return False
            if any(b.get("tipo") == "z" for b in self.programa):
                modo_z = obter_modo_z_efetivo()
                if modo_z not in ("simulacao", "completo", "teste_xy"):
                    registrar_log(f"Job com Z indisponivel no modo {modo_z}. Confira conexao fisica.", "erro")
                    return False
            validar_programa_antes_movimento(self.grbl, self.programa)
        except (ValueError, RuntimeError) as exc:
            registrar_log(f"Programa rejeitado antes de movimentar: {exc}", "erro")
            return False
        return True

    def iniciar(self):
        """Faz uma unica reserva para todos os tipos de programa."""
        if not reservar_operacao("job"):
            registrar_log("Maquina ocupada com job, comando manual ou parada.", "erro")
            return False
        iniciou = False
        try:
            if operacao_cancelada() or not self.validar_antes_de_reservar() or operacao_cancelada():
                return False
            threading.Thread(target=self.executar, daemon=True).start()
            iniciou = True
            return True
        except Exception as exc:
            registrar_log(f"Nao foi possivel iniciar thread do job: {exc}", "erro")
            return False
        finally:
            if not iniciou:
                liberar_operacao()


    def executar(self):
        """Rotina unica para matriz e G-code externo; nao inicia novas threads."""
        global _job_pausado
        grbl = self.grbl
        programa = self.programa
        origem = self.origem
        config_job = self.config_job
        usar_parametros_arquivo = self.usar_parametros_arquivo
        _job_progresso.update({
            "ativo": True, "pausado": False, "atual": 0, "total": len(programa),
            "inicio_ts": time.monotonic(), "nivel_z": 0,
            "origem": origem, "nome_programa": self.nome_programa,
            "usar_parametros_arquivo": usar_parametros_arquivo,
            "parametros_job": {
                "feed_rate": config_job["feed_rate"], "on_ms": config_job["on_ms"],
                "off_ms": config_job["off_ms"], "pausa_ms": config_job["pausa_ms"],
                "pulsos_por_nivel": list(config_job["pulsos_por_nivel"]),
                "espera_apos_z_ms": config_job["espera_apos_z_ms"],
            },
            "erro": "", "concluido": False, "aguardando_primeiro_pino": None,
        })
        try:
            if operacao_cancelada():
                raise RuntimeError("Execucao cancelada antes do inicio.")
            ok_cal, erro_cal = validar_janela_calibrada()
            if not ok_cal:
                raise RuntimeError(erro_cal)
            validar_snapshot_geometria_job(config_job)
            usa_z = any(b.get("tipo") == "z" for b in programa)
            if usa_z and obter_modo_z_efetivo() not in ("simulacao", "completo", "teste_xy"):
                raise RuntimeError("Conexao Z indisponivel antes do job.")
            if self.origem == "teste_xy":
                bloquear_z_fisico("Teste de trajetoria somente XY")
            if not grbl.preparar_grbl():
                raise RuntimeError("GRBL nao ficou pronto; nenhum comando executado.")
            validar_programa_antes_movimento(grbl, programa)
            validar_snapshot_geometria_job(config_job)
            # O Iniciar da plotagem ja solicita a execucao do programa.
            # Inicializa GPIOs em repouso somente se o programa contem Z.
            if usa_z and obter_modo_z_efetivo() == "teste_xy":
                ok_z, detalhe_z = habilitar_z_fisico()
                if not ok_z:
                    raise RuntimeError(detalhe_z)
            if usa_z and obter_modo_z_efetivo() not in ("simulacao", "completo"):
                raise RuntimeError("GPIOs Z nao preparados para a operacao.")
            contexto = {
                "usar_parametros_arquivo": usar_parametros_arquivo,
                "config_job": config_job,
            }
            for pos, bloco in enumerate(programa, 1):
                if abortar_job_evento.is_set() or not sistema_ativo.is_set():
                    raise RuntimeError("Execucao interrompida pelo operador.")
                while _job_pausado and not abortar_job_evento.is_set() and sistema_ativo.is_set():
                    _job_progresso["pausado"] = True
                    time.sleep(0.05)
                if abortar_job_evento.is_set() or not sistema_ativo.is_set():
                    raise RuntimeError("Trabalho interrompido durante pausa.")
                _job_progresso["pausado"] = False
                _job_progresso["atual"] = pos
                try:
                    executar_bloco_hibrido(grbl, bloco, contexto)
                except Exception as exc:
                    raise RuntimeError(f"Linha {bloco['linha']}: {exc}") from exc
            if operacao_cancelada():
                raise RuntimeError("Execucao cancelada antes da conclusao.")
            with _job_lock:
                if operacao_cancelada():
                    raise RuntimeError("Execucao cancelada antes da conclusao.")
                _job_progresso["concluido"] = True
            registrar_log(f"Job {origem} concluido: {len(programa)} blocos.", "ok")
        except Exception as exc:
            _job_progresso["erro"] = str(exc)
            registrar_log(f"JOB {origem} INTERROMPIDO: {exc}", "erro")
        finally:
            # Libera os GPIOs tanto no sucesso quanto na falha, sem exigir
            # que o operador altere um modo manual entre trabalhos.
            if MODO_Z_FISICO_HABILITADO or reles_z:
                bloquear_z_fisico("Operacao encerrada")
            _job_progresso.update({"ativo": False, "pausado": False, "nivel_z": 0, "aguardando_primeiro_pino": None})
            liberar_operacao()


def executar_job_gcode_em_background(grbl, programa, origem="gcode",
                                      usar_parametros_arquivo=False, parametros_job=None,
                                      nome_programa=None):
    """Interface compativel: ambos os tipos de trabalho usam MotorExecucaoGCode."""
    return MotorExecucaoGCode(
        grbl, programa, origem=origem,
        usar_parametros_arquivo=usar_parametros_arquivo,
        parametros_job=parametros_job, nome_programa=nome_programa,
    ).iniciar()
# ==============================================================================
# SECAO 6: INTERFACE WEB STUDIO v1.9 (UGS + CALIBRACAO DE HOME & ORIGEM DIREITA)
# ==============================================================================

import urllib.parse
from http.server import BaseHTTPRequestHandler, HTTPServer


class ThreadingHTTPServer(socketserver.ThreadingMixIn, HTTPServer):
    daemon_threads = True


HTML_CONCEITUAL = r"""<!DOCTYPE html>
<html lang="pt-BR">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Smart Matrix Studio V46</title>
<style>
  :root {
    --bg-main: #0b1020;
    --bg-panel: #131b31;
    --bg-card: #19233f;
    --border: #2a3964;
    --text: #e8eefc;
    --muted: #95a6d1;
    --accent: #38bdf8;
    --emerald: #10b981;
    --amber: #f59e0b;
    --rose: #f43f5e;
    --purple: #a855f7;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    font-family: "DejaVu Sans", "Liberation Sans", system-ui, -apple-system, sans-serif;
    background: var(--bg-main);
    color: var(--text);
    height: 100vh;
    display: flex;
    flex-direction: column;
    overflow: hidden;
  }
  header {
    background: linear-gradient(90deg, #0f172a 0%, #172554 100%);
    border-bottom: 1px solid var(--border);
    padding: 8px 16px;
    display: flex;
    justify-content: space-between;
    align-items: center;
  }
  .brand { display: flex; align-items: center; gap: 10px; }
  .brand-badge {
    width: 34px; height: 34px; border-radius: 8px;
    background: linear-gradient(135deg, #3b82f6, #8b5cf6);
    display: flex; align-items: center; justify-content: center;
    font-weight: bold; font-size: 18px; color: #fff;
  }
  .brand h1 { font-size: 15px; font-weight: 700; }
  .brand p { font-size: 11px; color: var(--muted); }
  .header-right { display: flex; gap: 8px; align-items: center; font-size: 11px; }
  .pill {
    padding: 4px 10px; border-radius: 999px; font-weight: 600;
    background: var(--bg-card); border: 1px solid var(--border);
  }
  .workspace {
    display: grid;
    grid-template-columns: 165px minmax(300px, 370px) minmax(0, 1fr);
    flex: 1;
    min-height: 0;
  }
  .sidebar {
    background: #0d1428;
    border-right: 1px solid var(--border);
    padding: 10px 8px;
    display: flex;
    flex-direction: column;
    gap: 5px;
  }
  .nav-btn {
    width: 100%; text-align: left; padding: 8px 10px;
    background: transparent; border: 1px solid transparent;
    color: var(--text); border-radius: 7px; cursor: pointer;
    font-size: 12px; font-weight: 600; display: flex; align-items: center; gap: 8px;
  }
  #tab-simulacao[hidden] { display:none; }
  .diag-grade { display:grid; grid-template-columns:1fr 1fr; gap:6px; }
  .diag-item { padding:7px; background:var(--bg-main); border-radius:6px; border:1px solid var(--border); font-size:11px; min-width:0; overflow-wrap:anywhere; }
  .diag-item small { display:block; color:var(--muted); margin-bottom:3px; }
  .diag-trafego { max-height:310px; overflow:auto; white-space:pre-wrap; overflow-wrap:anywhere; font:10px/1.5 monospace; background:var(--bg-main); padding:8px; border-radius:6px; border:1px solid var(--border); }
  .nav-btn:hover, .nav-btn.active {
    background: var(--bg-card); border-color: var(--border); color: var(--accent);
  }
  .sidebar-footer {
    margin-top: auto; padding: 8px; border-radius: 7px;
    background: rgba(56, 189, 248, 0.08); border: 1px solid var(--border);
    font-size: 10.5px; color: var(--muted); line-height: 1.35;
  }
  .left-panel {
    background: var(--bg-panel);
    border-right: 1px solid var(--border);
    padding: 10px;
    overflow-y: auto;
    display: flex;
    flex-direction: column;
    gap: 9px;
  }
  .left-panel { overflow: hidden; min-width: 0; }
  .controles-fixos { flex: 0 0 auto; max-height: 55%; overflow-y: auto; display:flex; flex-direction:column; gap:8px; }
  .conteudo-abas { flex:1; min-height:0; overflow-y:auto; }
  .painel-aba { display:flex; flex-direction:column; gap:8px; }
  .painel-aba[hidden] { display:none; }
  .card {
    background: var(--bg-card);
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 9px;
  }
  .card-title {
    font-size: 11.5px; font-weight: 700; color: #cbd5e1;
    margin-bottom: 7px; display: flex; justify-content: space-between; align-items: center;
  }
  .row { display: flex; gap: 6px; align-items: center; margin-bottom: 6px; }
  .row:last-child { margin-bottom: 0; }
  select, input[type="text"], input[type="number"] {
    background: #0d1428; color: var(--text); border: 1px solid var(--border);
    border-radius: 5px; padding: 5px 7px; font-size: 11.5px; width: 100%;
  }
  .btn {
    border: 1px solid var(--border); background: #223159; color: var(--text);
    padding: 6px 8px; border-radius: 6px; font-size: 11.5px; font-weight: 600;
    cursor: pointer; text-align: center; transition: 0.15s;
  }
  .btn:hover { filter: brightness(1.12); }
  .btn-emerald { background: #059669; border-color: #10b981; color: #fff; }
  .btn-amber { background: #d97706; border-color: #f59e0b; color: #fff; }
  .btn-rose { background: #e11d48; border-color: #f43f5e; color: #fff; }
  .btn-sky { background: #0284c7; border-color: #38bdf8; color: #fff; }
  .btn-purple { background: #7e22ce; border-color: #a855f7; color: #fff; }
  .dro-grid {
    display: grid; grid-template-columns: 1fr 1fr; gap: 8px;
    background: #090e1c; padding: 8px; border-radius: 6px; border: 1px solid #1e293b;
  }
  .dro-axis { font-family: "DejaVu Sans Mono", monospace; font-size: 13px; line-height: 1.5; }
  .dro-axis span { color: var(--accent); font-weight: 700; }
  .grid-2 { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 5px; margin-bottom: 5px; }
  .grid-4 { display: grid; grid-template-columns: repeat(4, 1fr); gap: 5px; margin-bottom: 5px; }
  .grid-3 { display: grid; grid-template-columns: repeat(3, 1fr); gap: 5px; }
  .jog-container { display: grid; grid-template-columns: 128px 1fr; gap: 8px; align-items: center; }
  .jog-pad { display: grid; grid-template-columns: repeat(3, 38px); gap: 4px; }
  .jog-btn {
    height: 32px; border-radius: 5px; border: 1px solid var(--border);
    background: #1e2b4d; color: #fff; font-weight: 700; font-size: 11px; cursor: pointer;
  }
  .jog-btn:hover { background: #2d4073; }
  .gpio-grid { display: grid; grid-template-columns: repeat(5, 1fr); gap: 4px; margin-bottom: 6px; }
  .gpio-btn {
    padding: 5px 3px; font-size: 10.5px; border-radius: 5px;
    background: #0f3a36; border: 1px solid #14b8a6; color: #ccfbf1; cursor: pointer; font-weight: 700;
  }
  .pulsos-grid { display: grid; grid-template-columns: repeat(8, 1fr); gap: 3px; margin: 5px 0; }
  .pulsos-cell { text-align: center; font-size: 9.5px; color: var(--muted); }
  .pulsos-cell input { text-align: center; padding: 3px 2px; font-size: 11px; font-weight: 700; margin-top: 2px; }
  .right-panel {
    display: flex; flex-direction: column; padding: 10px; gap: 8px; min-height: 0; min-width: 0; overflow: hidden;
  }
  .top-bar { display: flex; justify-content: space-between; align-items: center; gap: 8px; flex-wrap: wrap; }
  .viz-split {
    display: grid; grid-template-columns: minmax(0, 1fr) clamp(180px, 23%, 250px); gap: 10px; flex: 1; min-height: 0;
  }
  .canvas-card {
    background: var(--bg-card); border: 1px solid var(--border); border-radius: 8px;
    padding: 8px; display: flex; flex-direction: column; min-height: 0; min-width: 0; position: relative;
  }
  .canvas-wrap {
    flex: 1; min-height: 0; min-width: 0; display: flex; align-items: center; justify-content: center;
    background: #070b16; border-radius: 6px; overflow: hidden; position: relative;
  }
  #canvas-matriz { display: block; width: 100%; height: 100%; object-fit: contain; }
  .historico-card { display: flex; flex-direction: column; min-height: 0; min-width: 0; }
  .historico-card .card-title { gap: 6px; flex-wrap: wrap; }
  .historico-card .log-box { min-height: 0; overflow-wrap: anywhere; }
  .mapa-cabecalho { gap: 8px; flex-wrap: wrap; }
  .mapa-acoes { display: flex; align-items: center; gap: 8px; flex-wrap: wrap; }
  #modal-gcode .modal { max-width: 1000px; }
  #box-gcode { height: min(62vh, 580px); min-height: 150px; width: 100%; resize: none; white-space: pre; overflow: auto; flex: none; }
  @media (max-width: 1200px) {
    .right-panel { overflow-y: auto; }
    .viz-split { grid-template-columns: minmax(0, 1fr); grid-template-rows: minmax(340px, 1fr) 180px; min-height: 540px; }
  }
  .code-box, .log-box {
    background: #070b16; border: 1px solid var(--border); border-radius: 6px;
    padding: 7px; font-family: "DejaVu Sans Mono", monospace; font-size: 10.5px;
    color: #a5f3fc; overflow-y: auto; flex: 1; white-space: pre-wrap; line-height: 1.35;
  }
  .log-box { color: #d1fae5; }
  .modal-backdrop {
    display: none; position: fixed; inset: 0; background: rgba(4, 8, 20, 0.78);
    z-index: 100; align-items: center; justify-content: center; padding: 16px;
  }
  .modal-backdrop.open { display: flex; }
  .modal {
    background: var(--bg-panel); border: 1px solid var(--border); border-radius: 10px;
    width: 100%; max-width: 720px; max-height: 90vh; display: flex; flex-direction: column;
    overflow: hidden; box-shadow: 0 20px 50px rgba(0,0,0,0.65);
  }
  .modal-header {
    padding: 12px 16px; background: #0f172a; border-bottom: 1px solid var(--border);
    display: flex; justify-content: space-between; align-items: center; font-weight: 700;
  }
  .modal-body { padding: 14px 16px; overflow-y: auto; display: flex; flex-direction: column; gap: 10px; }
  .coord-banner {
    background: rgba(16, 185, 129, 0.12); border: 1px solid #10b981;
    border-radius: 6px; padding: 7px; font-size: 11px; color: #d1fae5; line-height: 1.35;
  }
</style>
</head>
<body>

<header>
  <div class="brand">
    <div class="brand-badge">❖</div>
    <div>
      <h1>Smart Matrix Studio V46</h1>
      <p>Plataforma CNC tátil · EESC-USP</p>
    </div>
  </div>
  <div class="header-right">
    <span class="pill">Projeto IC • Prof. Mario Tronco</span>
  </div>
</header>

<div class="workspace">
  <aside class="sidebar" role="tablist" aria-label="Seções da máquina" aria-orientation="vertical">
    <button class="nav-btn active" id="tab-operacao" role="tab" aria-selected="true" aria-controls="aba-operacao" onclick="abrirAba('operacao')">▦ Operação</button>
    <button class="nav-btn" id="tab-posicionamento" role="tab" aria-selected="false" aria-controls="aba-posicionamento" onclick="abrirAba('posicionamento')">↔ Posicionamento XY</button>
    <button class="nav-btn" id="tab-area" role="tab" aria-selected="false" aria-controls="aba-area" onclick="abrirAba('area')">▧ Área de plotagem</button>
    <button class="nav-btn" id="tab-z" role="tab" aria-selected="false" aria-controls="aba-z" onclick="abrirAba('z')">▤ Cabeçote Z</button>
    <button class="nav-btn" id="tab-simulacao" role="tab" aria-selected="false" aria-controls="aba-simulacao" hidden onclick="abrirAba('simulacao')">◇ Simulação</button>
    <button class="nav-btn" id="tab-config" role="tab" aria-selected="false" aria-controls="aba-config" onclick="abrirAba('config')">⚙ Configurações</button>
  </aside>

  <section class="left-panel">
    <div class="controles-fixos">
    <!-- VISOR DIGITAL UGS (WPos / MPos) -->
    <div class="card">
      <div class="card-title">
        <span>Posição atual (XY lógico)</span>
        <span id="grbl-state-badge" style="color:#34d399;">Aguardando status</span>
      </div>
      <div class="dro-grid">
        <div class="dro-axis">
          <div>X <span id="dro-wx">0.00 mm</span></div>
          <div>Y <span id="dro-wy">0.00 mm</span></div>
          <div>Z <span id="dro-wz" style="color:#fbbf24;">Nivel 0</span></div>
        </div>
        <div class="dro-axis" style="font-size:11px;color:var(--muted);">
          <div id="dro-pn" style="color:#fbbf24;">Pn: —</div>
          <div id="estado-modo-z" style="font-size:10px;color:var(--accent);">Cabeçote Z em repouso</div>
        </div>
      </div>
    </div>


    <div class="card">
      <div class="card-title">Controle de plotagem</div>
      <div class="grid-4">
        <button class="btn btn-emerald" onclick="iniciarJob()">▶ Iniciar</button>
        <button class="btn btn-amber" onclick="acaoUGS('hold')">❚❚ Pausar</button>
        <button class="btn btn-sky" onclick="acaoUGS('resume')">▶‖ Retomar</button>
        <button class="btn btn-rose" onclick="acaoUGS('abort')">■ Abortar</button>
      </div>

      <div class="grid-2" style="margin:6px 0">
        <label style="font-size:11px;color:var(--muted)">Recuo X (mm)<input id="home-recuo-x" type="number" min="0.1" max="100" step="0.1" value="2" style="width:100%" /></label>
        <label style="font-size:11px;color:var(--muted)">Recuo Y (mm)<input id="home-recuo-y" type="number" min="0.1" max="100" step="0.1" value="6" style="width:100%" /></label>
      </div>
      <div style="font-size:10px;color:var(--muted);margin:4px 0">Home inicia ao clicar. Mantenha o percurso livre, drivers alimentados e parada elétrica independente disponível. Z desligado.</div>
      <div class="row"><button id="btn-home-xy" class="btn btn-purple" onclick="homeAutomatico()" title="Busca somente chaves X/Y e define G54 (0,0)">⌂ Home XY</button></div>
      <div id="v44-ref" style="font-size:10px;color:var(--muted);">Origem da grade</div>
      <div class="row"><button id="v44-confirmar-primeiro" class="btn btn-emerald" style="display:none;" onclick="confirmarPrimeiroPino44()">Confirmar primeiro pino e continuar</button></div>
      <div id="lbl-avisos" style="display:none;white-space:pre-wrap;font-size:10px;color:#fbbf24;"></div>

    </div>
    </div>
    <div class="conteudo-abas">
      <div id="aba-operacao" class="painel-aba" role="tabpanel" aria-labelledby="tab-operacao">
        <div class="card">
          <div class="card-title">Operação</div>
      <div class="row"><button class="btn btn-sky" onclick="testarXY44()">Testar imagem somente XY</button></div>

          <div style="font-size:11px;color:var(--muted);line-height:1.5;">Carregue um trabalho, faça o Home XY e confira o mapa antes de iniciar. Use o teste somente XY para percorrer sem pulsos.</div>
        </div>
      </div>
      <div id="aba-posicionamento" class="painel-aba" role="tabpanel" aria-labelledby="tab-posicionamento" hidden>
    <div class="card" style="border-color:#10b981;">
      <div class="card-title">Mover para coordenadas XY</div>
      <div class="row"><span>X</span><input type="number" id="v44-x" value="-170" step="0.1"><span>Y</span><input type="number" id="v44-y" value="120" step="0.1"><button class="btn btn-sky" onclick="irXY44()">Mover para XY</button></div>
    </div>
    <!-- JOG MANUAL UGS & CALIBRACAO ZERO -->
    <div class="card">
      <div class="card-title">
        <span>Movimentação manual</span>
        <button class="btn btn-rose" style="padding:2px 7px;font-size:10px;" onclick="acaoUGS('jog_cancel')" title="Interrompe XY com reset GRBL; requer novo Home">■ Parar Jog</button>
      </div>
      <div class="row" style="font-size:11px;margin-bottom:7px;">
        <span>Passo (mm):</span>
        <label><input type="radio" name="jog-step" value="0.5">0.5</label>
        <label><input type="radio" name="jog-step" value="1.0">1.0</label>
        <label><input type="radio" name="jog-step" value="2.5" checked>2.5</label>
        <label><input type="radio" name="jog-step" value="10">10</label>
        <label><input type="radio" name="jog-step" value="25">25</label>
      </div>
      <div class="jog-container">
        <div class="jog-pad">
          <button class="jog-btn" onclick="jog(-1, 1)">↖</button>
          <button class="jog-btn" onclick="jog(0, 1)">↑ Y+</button>
          <button class="jog-btn" onclick="jog(1, 1)">↗</button>
          <button class="jog-btn" onclick="jog(-1, 0)">← X-</button>
          <button class="jog-btn" style="background:#0284c7;" onclick="acaoUGS('ir_zero_trabalho')">(0,0)</button>
          <button class="jog-btn" onclick="jog(1, 0)">→ X+</button>
          <button class="jog-btn" onclick="jog(-1, -1)">↙</button>
          <button class="jog-btn" onclick="jog(0, -1)">↓ Y-</button>
          <button class="jog-btn" onclick="jog(1, -1)">↘</button>
        </div>
        <div style="display:flex;flex-direction:column;gap:5px;">
          <div style="display:grid;grid-template-columns:1fr 1fr;gap:4px;">


          </div>
        </div>
      </div>
    </div>


      </div>
      <div id="aba-area" class="painel-aba" role="tabpanel" aria-labelledby="tab-area" hidden>
    <!-- AREA COM PINOS (JANELA DE PLOTAGEM) -->
    <div class="card" style="border-color:#38bdf8;">
      <div class="card-title">
        <span style="color:#38bdf8;">Área de plotagem</span>
      </div>
      <div class="row" style="font-size:10px;gap:4px;">
        <span>X mín/máx</span>
        <input type="number" id="inp-plot-xmin" value="-211.6" step="0.5">
        <input type="number" id="inp-plot-xmax" value="-124" step="0.5">
      </div>
      <div class="row" style="font-size:10px;gap:4px;">
        <span>Y mín/máx</span>
        <input type="number" id="inp-plot-ymin" value="44.7" step="0.5">
        <input type="number" id="inp-plot-ymax" value="177.7" step="0.5">
      </div>
      <div class="row">
        <span style="font-size:10px;color:var(--muted);flex:1;">Encaixe automático na área definida.</span>
        <button class="btn btn-emerald" style="white-space:nowrap;" onclick="aplicarJanelaPlotagem()">✓ Aplicar</button>
      </div>
      <div id="lbl-status-janela" style="font-size:10px;color:#95a6d1;">Aguardando configuração da área.</div>
    </div>


      </div>
      <div id="aba-z" class="painel-aba" role="tabpanel" aria-labelledby="tab-z" hidden>
    <!-- CABECOTE Z: ORDEM EXATA [5, 6, 16, 27, 23, 17, 24, 25] -->
    <div class="card">
      <div class="card-title">
        <span>Cabeçote Z</span>
        <span style="font-size:10px;color:var(--accent);">Acionamento protegido</span>
      </div>
      <div style="font-size:10px;color:var(--muted);margin:5px 0 9px;">Teste elétrico dos GPIOs (1–8): isole fisicamente a alimentação dos atuadores antes de clicar. Teste 't' e Seq 1..8 continuam sendo testes físicos na área Z.</div>
      <div class="gpio-grid">
        <button class="gpio-btn" onclick="testarNivelZ(1)">1:GPIO5</button>
        <button class="gpio-btn" onclick="testarNivelZ(2)">2:GPIO6</button>
        <button class="gpio-btn" onclick="testarNivelZ(3)">3:GPIO16</button>
        <button class="gpio-btn" onclick="testarNivelZ(4)">4:GPIO27</button>
        <button class="gpio-btn" onclick="testarNivelZ(5)">5:GPIO23</button>
        <button class="gpio-btn" onclick="testarNivelZ(6)">6:GPIO17</button>
        <button class="gpio-btn" onclick="testarNivelZ(7)">7:GPIO24</button>
        <button class="gpio-btn" onclick="testarNivelZ(8)">8:GPIO25</button>
        <button class="gpio-btn" style="background:#1e3a8a;border-color:#3b82f6;" onclick="acaoUGS('teste_t')">Teste 't'</button>
        <button class="gpio-btn" style="background:#581c87;border-color:#a855f7;" onclick="acaoUGS('seq_cabecote')">Seq 1..8</button>
      </div>
      <div class="row" style="font-size:11px;">
        <span>ON(ms):</span><input type="number" id="inp-on-ms" value="10" step="1" min="1" max="2000">
        <span>OFF(ms):</span><input type="number" id="inp-off-ms" value="10" step="1" min="1" max="2000">
        <span>PausaZ:</span><input type="number" id="inp-pausa-ms" value="10" step="1" min="0" max="2000">
        <span>Feed:</span><input type="number" id="inp-feed" value="900" step="50" min="50" max="5000">
      </div>
      <div style="display:flex;justify-content:space-between;align-items:center;font-size:10.5px;margin-top:4px;">
        <span>Quantidade de Pulsos em Cada Nivel (Z1 a Z8):</span>
        <div style="display:flex;gap:3px;align-items:center;">
          <span>Fixo:</span>
          <input type="number" id="inp-pulsos-fixo" value="7" style="width:42px;padding:2px 4px;">
          <button class="btn" style="padding:2px 5px;font-size:10px;" onclick="preencherPulsosFixo()">Todos=N</button>
          <button class="btn" style="padding:2px 5px;font-size:10px;" onclick="preencherPulsosEscada()">1..8</button>
        </div>
      </div>
      <div class="pulsos-grid">
        <div class="pulsos-cell">Z1(P5)<input type="number" id="p-nv-1" value="1" min="1" max="50"></div>
        <div class="pulsos-cell">Z2(P6)<input type="number" id="p-nv-2" value="2" min="1" max="50"></div>
        <div class="pulsos-cell">Z3(P16)<input type="number" id="p-nv-3" value="3" min="1" max="50"></div>
        <div class="pulsos-cell">Z4(P27)<input type="number" id="p-nv-4" value="4" min="1" max="50"></div>
        <div class="pulsos-cell">Z5(P23)<input type="number" id="p-nv-5" value="5" min="1" max="50"></div>
        <div class="pulsos-cell">Z6(P17)<input type="number" id="p-nv-6" value="6" min="1" max="50"></div>
        <div class="pulsos-cell">Z7(P24)<input type="number" id="p-nv-7" value="7" min="1" max="50"></div>
        <div class="pulsos-cell">Z8(P25)<input type="number" id="p-nv-8" value="8" min="1" max="50"></div>
      </div>
      <button class="btn btn-emerald" style="width:100%;margin-top:4px;" onclick="salvarConfigCabecote()">Aplicar parâmetros Z</button>
    </div>


      </div>
      <div id="aba-simulacao" class="painel-aba" role="tabpanel" aria-labelledby="tab-simulacao" hidden>
        <div class="card">
          <div class="card-title"><span>Diagnóstico da simulação</span><span style="color:var(--emerald)">VIRTUAL</span></div>
          <div style="font-size:11px;color:var(--muted);margin-bottom:8px">Observe o estado real do Python e as respostas do GRBL virtual, sem hardware.</div>
          <div class="diag-grade">
            <div class="diag-item"><small>Operação atual</small><b id="diag-op">—</b></div>
            <div class="diag-item"><small>Operação nº</small><b id="diag-geracao">—</b></div>
            <div class="diag-item"><small>GRBL reportado</small><b id="diag-grbl">—</b></div>
            <div class="diag-item"><small>Abortamento</small><b id="diag-abort">—</b></div>
            <div class="diag-item"><small>Pausa / paradas em curso</small><b id="diag-pausa">—</b></div>
            <div class="diag-item"><small>Comunicação pendente</small><b id="diag-pendente">—</b></div>
          </div>
          <div class="diag-item" style="margin-top:6px"><small>Fase do Home</small><b id="diag-home">—</b><div id="diag-encontradas"></div></div>
          <div class="diag-item" style="margin-top:6px"><small>Último report recebido pelo Python</small><span id="diag-raw">—</span><div id="diag-erro" style="color:var(--amber)"></div></div>
        </div>
        <div class="card">
          <div class="card-title">Sensores virtuais</div>
          <div class="diag-grade">
            <div class="diag-item"><small>Chave X</small><b id="diag-pin-x">—</b></div>
            <div class="diag-item"><small>Chave Y</small><b id="diag-pin-y">—</b></div>
          </div>
          <div style="font-size:11px;color:var(--muted);margin:8px 0">Forçar leitura para testar chave travada ou que não responde. O estado virtual pode diferir do último report recebido.</div>
          <div class="row"><label for="diag-chave-x">X</label><select id="diag-chave-x" onchange="acaoDiag('chave',this.value,'X')"><option value="normal">Automática</option><option value="livre">Sempre livre</option><option value="acionada">Sempre acionada</option></select></div>
          <div class="row"><label for="diag-chave-y">Y</label><select id="diag-chave-y" onchange="acaoDiag('chave',this.value,'Y')"><option value="normal">Automática</option><option value="livre">Sempre livre</option><option value="acionada">Sempre acionada</option></select></div>
        </div>
        <div class="card">
          <div class="card-title">Falhas de comunicação</div>
          <div class="grid-2">
            <button class="btn btn-amber" onclick="acaoDiag('perder_status',1)">Perder 1 status</button>
            <button class="btn btn-amber" onclick="acaoDiag('perder_status',3)">Perder 3 status</button>
            <button class="btn" onclick="acaoDiag('atrasar_status',1)">Atrasar 1 s</button>
            <button class="btn" onclick="acaoDiag('atrasar_status',3)">Atrasar 3 s</button>
          </div>
          <div id="diag-falhas" style="font-size:11px;color:var(--muted);margin:6px 0"></div>
          <div style="font-size:10px;color:var(--muted);margin-bottom:6px">A próxima consulta, inclusive a telemetria quando ocioso, consome a falha. Acione durante a operação para testar sua recuperação.</div>
          <button class="btn btn-emerald" style="width:100%" onclick="acaoDiag('normalizar')">Restaurar simulação normal</button>
        </div>
        <div class="card">
          <div class="card-title">Comunicação TX / RX</div>
          <div class="row" style="flex-wrap:wrap">
            <label style="font-size:11px"><input type="checkbox" id="diag-mostrar-status" style="width:auto" onchange="renderDiagTrafego()"> Incluir consultas ?</label>
            <button class="btn" onclick="acaoDiag('limpar')">Limpar histórico</button>
          </div>
          <pre class="diag-trafego" id="diag-trafego" aria-label="Histórico da comunicação virtual">Sem tráfego.</pre>
          <div style="font-size:10px;color:var(--muted);margin-top:5px">Últimos 400 eventos. TX = Python → placa virtual; RX = placa → Python; SIM = falha injetada.</div>
        </div>
      </div>
      <div id="aba-config" class="painel-aba" role="tabpanel" aria-labelledby="tab-config" hidden>
    <!-- PORTAS USB -->
    <div class="card">
      <div class="card-title">
        <span>Conexões USB</span>
        <span id="status-porta-pill" style="color:var(--muted);font-size:11px;">Aguardando status</span>
      </div>
      <div class="row">
        <select id="sel-porta-grbl">
          <option value="/dev/ttyACM0">GRBL: /dev/ttyACM0</option>
          <option value="/dev/ttyACM1">GRBL: /dev/ttyACM1</option>
          <option value="/dev/ttyUSB0">GRBL: /dev/ttyUSB0</option>
          <option value="SIMULADO">GRBL: SIMULADO</option>
        </select>
        <button class="btn btn-sky" onclick="conectarPortas()" style="white-space:nowrap;">↻ Conectar</button>
      </div>
    </div>


        <div class="card">
          <div class="card-title">Sentidos do Home XY</div>
      <div class="row"><span>Busca nativa GRBL: X− / Y−</span></div>
      <div style="font-size:10px;">Ajuste os recuos nos campos ao lado do botão Home XY. G54 (0,0) é definido após liberar as chaves; confira a referência da grade ao alterar os recuos.</div>

        </div>
        <div class="card">
          <div class="card-title">Diagnóstico GRBL</div>
        <div class="dro-axis" style="font-size:11px;color:var(--muted);">
          <div>MPos nativo X: <span id="dro-mx" style="color:#cbd5e1;">0.00 mm</span></div>
          <div>MPos nativo Y: <span id="dro-my" style="color:#cbd5e1;">0.00 mm</span></div>
          <div>G54 nativo X: <span id="dro-gx">0.00 mm</span></div>
        </div>

          <div class="grid-2" style="margin-top:8px;">        <button class="btn btn-amber" onclick="acaoUGS('unlock')">Desbloquear alarme</button>
        <button class="btn btn-rose" onclick="acaoUGS('soft_reset')">Reiniciar GRBL</button>
</div>
          <button class="btn" onclick="abrirModal('modal-grbl')">Parâmetros GRBL ($$)</button>
        </div>
      </div>
    </div>
  </section>

  <!-- PAINEL DIREITO: VISUALIZACAO 2D/3D, UPLOAD IA, G-CODE E LOGS -->
  <section class="right-panel">
    <div class="top-bar">
      <div style="display:flex;gap:6px;align-items:center;">
        <button class="btn btn-sky" onclick="alternarVista()" id="btn-modo-vista">Vista 3D</button>
      </div>
      <div style="display:flex;gap:6px;align-items:center;flex-wrap:wrap;">
        <label class="btn btn-emerald" style="cursor:pointer;">
          ⬆ Carregar Imagem IA (ONNX)
          <input type="file" id="inp-file-img" accept="image/*" style="display:none;" onchange="enviarImagemIA(this)">
        </label>
        <label class="btn" style="cursor:pointer;" title="Sem IA: preto = Z0 (ignorado), branco = Z8; tons intermediarios = Z1 a Z7.">
          ⬆ Carregar imagem em tons de cinza
          <input type="file" id="inp-file-cinza" accept="image/*" style="display:none;" onchange="enviarImagemIA(this, 'cinza')">
        </label>
        <label class="btn btn-sky" style="cursor:pointer;" title="Importe XY logico (X negativo, Y positivo); conversao ao GRBL automatica; Z aos GPIOs">
          ⬆ Importar G-code logico XY + Z
          <input type="file" id="inp-file-gcode" accept=".gcode,.nc,.tap,.txt" style="display:none;" onchange="importarGcodeHibrido(this)">
        </label>
        <label style="display:flex;gap:5px;align-items:center;font-size:10px;" title="Desmarcado usa a configuracao Z atual; marcado usa ON/OFF/PULSOS do arquivo.">
          <input id="usar-parametros-gcode" type="checkbox" style="width:auto;" onchange="alterarPreferenciaGcode()"> Z do arquivo
        </label>
        <select id="sel-profundidade" style="width:125px;" onchange="reprocessarProfundidade()">
          <option value="distancia">Prof: Distancia EDT</option>
          <option value="luminancia">Prof: Luminancia</option>
          <option value="binario">Prof: Binario (Z8)</option>
        </select>
      </div>
    </div>
    <div id="trabalho-atual" role="status" style="font-size:11px;color:#cbd5e1;margin:4px 2px 8px;overflow-wrap:anywhere;">Nenhum trabalho carregado</div>

    <div class="viz-split">
      <div class="canvas-card">
        <div class="card-title mapa-cabecalho">
          <span id="titulo-mapa">Mapa Tatil 2D/3D — Origem Fisica (0,0) na Extremidade DIREITA</span>
          <div class="mapa-acoes">
            <span id="badge-qtd-pinos">0 pinos</span>
            <button class="btn" id="btn-ver-gcode" onclick="abrirGcode()">Ver G-code</button>
          </div>
          <span id="info-progresso" style="color:var(--accent);">Pronto</span>
        </div>
        <div class="canvas-wrap">
          <canvas id="canvas-matriz" width="620" height="620"></canvas>
        </div>
        <div id="preview-gcode-info" style="display:none;font-size:11px;line-height:1.5;color:#cbd5e1;padding:6px 8px;white-space:normal;"></div>
      </div>

      <div class="card historico-card">
        <div class="card-title">
          <span>Histórico de operações</span>
          <button class="btn" style="padding:3px 6px;font-size:10px;" onclick="abrirModal('modal-terminal')">Abrir Terminal</button>
        </div>
        <div class="log-box" id="box-logs">Inicializando...</div>
      </div>
    </div>
  </section>
</div>

<!-- MODAL: INSTRUCOES G-CODE DO TRABALHO ATUAL (SOMENTE LEITURA) -->
<div class="modal-backdrop" id="modal-gcode">
  <div class="modal" role="dialog" aria-modal="true" aria-labelledby="titulo-modal-gcode">
    <div class="modal-header">
      <span id="titulo-modal-gcode">Instruções G-code</span>
      <button class="btn btn-rose" onclick="fecharModais()">✕ Fechar</button>
    </div>
    <div class="modal-body">
      <div class="row" style="justify-content:space-between;flex-wrap:wrap;">
        <button class="btn" onclick="exportarGCode()">Exportar G-code</button>
        <span id="gcode-linhas-info" style="font-size:11px;color:var(--muted);">0 linhas</span>
        <span style="font-size:11px;color:var(--muted);">XY lógico · Z discreto · somente leitura</span>
      </div>
      <textarea class="code-box" id="box-gcode" readonly aria-label="G-code do trabalho atual" spellcheck="false"></textarea>
    </div>
  </div>
</div>

<!-- MODAL 2: TERMINAL SERIAL UGS INTEGRADO -->
<div class="modal-backdrop" id="modal-terminal">
  <div class="modal">
    <div class="modal-header">
      <span>⌨ Terminal Serial Integrado (Universal Gcode Sender + Comandos do Cabecote)</span>
      <button class="btn btn-rose" onclick="fecharModais()">✕ Fechar</button>
    </div>
    <div class="modal-body">
      <div style="font-size:11px;color:var(--muted);">
        Comandos: <code>$</code>, <code>$X</code>, <code>?</code>, <code>Home XY via interface</code>, <code>ORIGEM_DIREITA</code>, <code>ORIGEM_ESQUERDA</code>, <code>SINAL_X=-1</code>, <code>SINAL_X=1</code>, <code>MS=12,10,15</code>, <code>PULSOS_NIVEL=1,2,3,4,5,6,7,8</code>, <code>T</code>, <code>SEQ_Z</code>, <code>Z1..Z8</code>.
      </div>
      <div class="log-box" id="term-historico" style="height:280px;font-size:11.5px;"></div>
      <div class="row">
        <input type="text" id="inp-cmd-term" placeholder="Digite qualquer comando G-Code, GRBL ($3=1, $100=80) ou comando interno..." onkeydown="if(event.key==='Enter') enviarCmdTerminal()">
        <button class="btn btn-emerald" style="white-space:nowrap;" onclick="enviarCmdTerminal()">Enviar ⏎</button>
      </div>
    </div>
  </div>
</div>

<!-- MODAL 3: CONFIGURACAO EEPROM GRBL ($$) -->
<div class="modal-backdrop" id="modal-grbl">
  <div class="modal">
    <div class="modal-header">
      <span>⚙ Configuracao de Parametros do GRBL ($$ — Passos/mm, Direcao $3 e Limites)</span>
      <button class="btn btn-rose" onclick="fecharModais()">✕ Fechar</button>
    </div>
    <div class="modal-body">
      <div class="row">
        <button class="btn btn-sky" onclick="consultarSettingsGrbl()">↻ Ler Parametros Atuais ($$)</button>


      </div>
      <div class="code-box" id="box-grbl-settings" style="height:260px;">Clique em "Ler Parametros Atuais ($$)" para listar a EEPROM do GRBL.</div>
    </div>
  </div>
</div>

<script>
let estadoMatriz = [];
let previaGcode = null;
let modoVista3D = false;
let posCabecote = { valido: false, x_mm: null, y_mm: null, x_idx: null, y_idx: null, nivel_z: 0 };
let configCoord = {};
let fonteJobAtiva = 'matriz';
let revisaoProjeto = null;
let nomeGcodeCarregado = null;
let descricaoTrabalho = null;
let linhasGcodeAtual = [];

function atualizarVisualizacaoGcode() {
  document.getElementById('box-gcode').value = linhasGcodeAtual.join('\n');
  document.getElementById('gcode-linhas-info').textContent = linhasGcodeAtual.length + ' linhas' +
    (descricaoTrabalho ? ' · ' + descricaoTrabalho : ' · Nenhum programa carregado');
}

function abrirGcode() {
  atualizarVisualizacaoGcode();
  abrirModal('modal-gcode');
}

let ultimoDiag = null;
let diagEmCurso = false;
function renderDiagTrafego() {
  if (!ultimoDiag) return;
  const box = document.getElementById('diag-trafego');
  const incluir = document.getElementById('diag-mostrar-status').checked;
  const pertoFim = box.scrollHeight - box.scrollTop - box.clientHeight < 30;
  const texto = (ultimoDiag.trafego || []).filter(e => incluir || !(e.texto === '?' || (e.direcao === 'RX' && e.texto.startsWith('<'))))
    .map(e => e.t.toFixed(3) + 's  ' + e.direcao + '  ' + e.texto).join('\n');
  if (box.textContent !== texto) { box.textContent = texto || 'Sem tráfego neste filtro.'; if (pertoFim) box.scrollTop = box.scrollHeight; }
}
function renderDiagnostico(st) {
  const d = st.diagnostico_simulacao;
  const tab = document.getElementById('tab-simulacao');
  tab.hidden = !d;
  if (!d) {
    ultimoDiag = null;
    if (tab.classList.contains('active')) abrirAba('operacao');
    return;
  }
  ultimoDiag = d;
  const txt = (id, v) => { document.getElementById(id).textContent = v; };
  const nomes = {job:'Plotagem',home:'Home',manual_xy:'Movimento XY',manual:'Manual'};
  txt('diag-op', nomes[d.operacao] || d.operacao || 'Livre');
  txt('diag-geracao', d.geracao);
  txt('diag-grbl', st.estado_grbl + (st.serial_sincronizada ? '' : ' / sem sincronismo'));
  txt('diag-abort', d.abortado ? 'SOLICITADO' : 'Inativo');
  txt('diag-pausa', (d.pausado ? 'Pausado' : 'Não') + ' / ' + d.paradas);
  txt('diag-pendente', (d.status_pendente ? '?' : '') + (d.comando_pendente ? ' ACK' : '') || 'Nenhuma');
  txt('diag-home', d.fase_home || '—');
  txt('diag-encontradas', 'Encontradas: ' + ((d.chaves_encontradas || []).join(', ') || '—'));
  txt('diag-raw', d.status_raw || 'Sem report');
  txt('diag-erro', d.erro_serial || '');
  for (const e of ['X','Y']) {
    const el = document.getElementById('diag-pin-' + e.toLowerCase());
    const ativa = (d.pinos_virtuais || '').includes(e);
    el.textContent = ativa ? '● Acionada' : '○ Livre';
    el.style.color = ativa ? 'var(--emerald)' : 'var(--muted)';
    if (!diagEmCurso) document.getElementById('diag-chave-' + e.toLowerCase()).value = d.chaves[e];
  }
  txt('diag-falhas', 'A descartar: ' + d.perder_status + ' | Atraso armado: ' + d.atraso_status_s + ' s');
  if (tab.classList.contains('active')) renderDiagTrafego();
}
async function acaoDiag(acao_diag, valor=null, eixo=null) {
  if (!ultimoDiag || diagEmCurso) return;
  diagEmCurso = true;
  try {
    const r = await apiPost('simulacao_diagnostico', {acao_diag, valor, eixo});
    if (!r.ok) alert(r.erro || 'Falha no diagnóstico virtual.');
  } catch(e) { alert('Falha de comunicação com o simulador.'); }
  finally { diagEmCurso = false; await atualizarStatus(); }
}
function abrirAba(id) {
  if (id === 'simulacao' && !ultimoDiag) return;
  document.querySelectorAll('.painel-aba').forEach(p => { p.hidden = p.id !== 'aba-' + id; });
  document.querySelectorAll('.sidebar [role="tab"]').forEach(b => {
    const ativo = b.id === 'tab-' + id;
    b.classList.toggle('active', ativo);
    b.setAttribute('aria-selected', String(ativo));
  });
  if (id === 'simulacao') renderDiagTrafego();
}

function abrirModal(id) {
  document.querySelectorAll('.modal-backdrop').forEach(m => m.classList.remove('open'));
  document.getElementById(id).classList.add('open');
}
function fecharModais() {
  document.querySelectorAll('.modal-backdrop').forEach(m => m.classList.remove('open'));
}

async function apiPost(acao, payload = {}) {
  const res = await fetch('/api/action', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ action: acao, ...payload })
  });
  let dados;
  try { dados = await res.json(); }
  catch (e) { return { ok: false, erro: 'Resposta invalida do servidor: ' + res.status }; }
  if (!res.ok) console.error('API Smart Matrix:', acao, dados);
  return dados;
}

function lerNumeroInput(id, padrao) {
  const v = parseFloat(document.getElementById(id).value);
  return Number.isFinite(v) ? v : padrao;
}

async function aplicarJanelaPlotagem() {
  const usar = true;
  const modo = 'encaixar';
  const r = await apiPost('config_janela_plotagem', {
    usar_janela_plotagem: usar,
    modo_janela_plotagem: modo,
    plot_x_min: lerNumeroInput('inp-plot-xmin', 246),
    plot_x_max: lerNumeroInput('inp-plot-xmax', 270),
    plot_y_min: lerNumeroInput('inp-plot-ymin', 29),
    plot_y_max: lerNumeroInput('inp-plot-ymax', 50)
  });
  if (!r.ok) { alert(r.erro || 'Erro ao aplicar area de plotagem.'); return; }
  if (r.coord) configCoord = r.coord;
  await carregarEstadoInicial();
}

async function conectarPortas() {
  const pGrbl = document.getElementById('sel-porta-grbl').value;
  const resp = await apiPost('conectar_portas', { porta_grbl: pGrbl });
  if (!resp.ok) alert('Falha ao conectar GRBL. Confira a porta USB.');
  atualizarStatus();
}

function obterPassoJog() {
  const sel = document.querySelector('input[name="jog-step"]:checked');
  return sel ? parseFloat(sel.value) : 2.5;
}

async function jog(dxSign, dySign) {
  const passo = obterPassoJog();
  const feed = parseFloat(document.getElementById('inp-feed').value) || 900;
  const resp = await apiPost('jog', { dx: dxSign * passo, dy: dySign * passo, feed });
  if (!resp.ok) alert(resp.erro || 'Jog bloqueado; confira estado GRBL e logs.');
  atualizarStatus();
}

async function acaoUGS(tipo) {
  if (tipo === 'abort' || tipo === 'jog_cancel' || tipo === 'soft_reset') {
    // Nao espera atualizarStatus(), fetch de telemetria ou animacao.
    const painel = document.getElementById('info-progresso');
    if (painel) painel.textContent = 'ABORTAR solicitado: aguarde confirmacao do GRBL; use E-stop fisico se necessario.';
    try {
      const resp = await apiPost('ugs_cmd', { cmd: tipo });
      if (!resp.ok) alert(resp.erro || 'Falha na parada serial: USE PARADA FISICA.');
      else if (painel) painel.textContent = resp.mensagem || 'Comando de abortamento enviado ao GRBL.';
    } catch (erro) {
      alert('Sem confirmacao USB. USE A PARADA FISICA de emergencia.');
    }
    return;
  }
  const resp = await apiPost('ugs_cmd', { cmd: tipo });
  if (!resp.ok) alert(resp.erro || 'Comando nao executado.');
  atualizarStatus();
}

let homePedidoEmCurso = false;
function carregarRecuosHome() {
  try {
    const cfg = JSON.parse(localStorage.getItem('smartv46.home.recuos') || '{}');
    for (const e of ['x','y']) {
      if (Number.isFinite(cfg[e]) && cfg[e] >= 0.1 && cfg[e] <= 100)
        document.getElementById('home-recuo-' + e).value = cfg[e];
    }
  } catch(e) { /* sem armazenamento, usa os valores padrao */ }
}
async function homeAutomatico() {
  if (homePedidoEmCurso) return;
  const x = document.getElementById('home-recuo-x').valueAsNumber;
  const y = document.getElementById('home-recuo-y').valueAsNumber;
  if (![x,y].every(v => Number.isFinite(v) && v >= 0.1 && v <= 100)) {
    alert('Informe recuos X e Y entre 0,1 e 100 mm.');
    return;
  }
  homePedidoEmCurso = true;
  try {
    const resp = await apiPost('iniciar_home_xy',{seguranca_confirmada:true,recuo_x:x,recuo_y:y});
    if (!resp.ok) { alert(resp.erro || 'Home nao iniciado.'); return; }
    try { localStorage.setItem('smartv46.home.recuos', JSON.stringify({x,y})); } catch(e) {}
  } catch(e) { alert('Falha de comunicação ao solicitar Home. Verifique o estado antes de tentar novamente.'); }
  finally { homePedidoEmCurso = false; atualizarStatus(); }
}
async function irXY44(){
  const x=Number.parseFloat(document.getElementById('v44-x').value),y=Number.parseFloat(document.getElementById('v44-y').value);
  if(!Number.isFinite(x)||!Number.isFinite(y)){alert('Informe X e Y.');return;}
  if(!confirm(`Mover XY para X${x} Y${y}, com Z desligado? Confirme caminho livre.`))return;
  const r=await apiPost('ir_xy_mm',{x,y}); if(!r.ok)alert(r.erro); atualizarStatus();
}
let primeiroPinoPendente44 = null;
async function confirmarPrimeiroPino44(){
  const alvo = primeiroPinoPendente44;
  if(!alvo) return;
  if(!confirm(`O cabecote esta fisicamente alinhado ao centro do pino X${alvo[0]} Y${alvo[1]}? Ao confirmar, os pulsos Z poderao iniciar imediatamente. Se nao estiver alinhado, aborte e calibre a grade.`)) return;
  const r=await apiPost('confirmar_primeiro_pino_job',{confirmado:true,alvo});
  if(!r.ok)alert(r.erro); await atualizarStatus();
}
async function testarXY44(){
  if(!confirm('Percorrer a imagem sem pulsos Z, a F100? Confirme caminho livre e parada fisica.'))return;
  const r=await apiPost('testar_trajetoria_xy',{});if(!r.ok)alert(r.erro);atualizarStatus();
}

async function testarNivelZ(nv) {
  const resultado = await apiPost('testar_gpio_isolado', { nivel: nv });
  if (!resultado.ok) alert('Falha no acionamento Z: ' + ((resultado.info && resultado.info.erro) || resultado.erro || 'consulte os logs'));
}

function preencherPulsosFixo() {
  const v = parseInt(document.getElementById('inp-pulsos-fixo').value) || 7;
  for (let i = 1; i <= 8; i++) document.getElementById('p-nv-' + i).value = v;
}

function preencherPulsosEscada() {
  for (let i = 1; i <= 8; i++) document.getElementById('p-nv-' + i).value = i;
}

async function salvarConfigCabecote() {
  const pulsos = [];
  for (let i = 1; i <= 8; i++) {
    pulsos.push(parseInt(document.getElementById('p-nv-' + i).value) || i);
  }
  const on_ms = lerNumeroInput('inp-on-ms', 10);
  const off_ms = lerNumeroInput('inp-off-ms', 10);
  const pausa_ms = lerNumeroInput('inp-pausa-ms', 10);
  const feed = lerNumeroInput('inp-feed', 900);
  const resp = await apiPost('config_cabecote', { on_ms, off_ms, pausa_ms, feed, pulsos_por_nivel: pulsos });
  if (!resp.ok) { alert(resp.erro || 'Parametros Z invalidos'); return; }
  await carregarEstadoInicial();
}

async function iniciarJob() {
  if (revisaoProjeto === null) { alert('Atualize o estado antes de iniciar uma plotagem.'); return; }
  if (!descricaoTrabalho) { alert('Carregue uma imagem ou um G-code antes de iniciar.'); return; }
  const descricao = descricaoTrabalho;
  if (!confirm('Iniciar plotagem usando: ' + descricao + '?\nNa CNC real, o ciclo executa XY e os pulsos Z do trabalho. A fonte e os parametros serao congelados ate o fim do job.')) return;
  const resposta = await apiPost('iniciar_job', {
    fonte_esperada: fonteJobAtiva, revisao_esperada: revisaoProjeto
  });
  if (!resposta.ok) {
    alert(resposta.erro || 'Job nao iniciado; consulte os logs.');
    await carregarEstadoInicial();
  }
  atualizarStatus();
}

async function alterarPreferenciaGcode() {
  if (fonteJobAtiva !== 'gcode' || !nomeGcodeCarregado) return; // preferencia para o proximo arquivo
  const escolha = !!document.getElementById('usar-parametros-gcode').checked;
  const resposta = await apiPost('definir_parametros_gcode', { usar_parametros_arquivo: escolha });
  if (!resposta.ok) alert(resposta.erro || 'Preferencia de parametros nao alterada.');
  await carregarEstadoInicial();
}

async function reprocessarProfundidade() {
  const modo = document.getElementById('sel-profundidade').value;
  if (fonteJobAtiva === 'gcode') return; // apenas escolhe o modo da proxima imagem IA
  const resp = await apiPost('mudar_profundidade', { modo });
  if (!resp.ok) { alert(resp.erro || 'Nao foi possivel reprocessar.'); return; }
  await carregarEstadoInicial();
}

async function importarGcodeHibrido(input) {
  if (!input.files || !input.files[0]) return;
  const arquivo = input.files[0];
  input.value = '';
  if (arquivo.size > 3000000) {
    alert('Arquivo maior que 3 MB. Divida a trajetoria.');
    return;
  }
  const texto = await arquivo.text();
  const usar_parametros_arquivo = document.getElementById('usar-parametros-gcode').checked;
  const resp = await apiPost('carregar_gcode', { nome: arquivo.name, conteudo: texto, usar_parametros_arquivo });
  if (!resp.ok) {
    alert('Erro ao importar G-code: ' + (resp.erro || 'formato nao suportado'));
    return;
  }
  await carregarEstadoInicial();
  const painel = document.getElementById('info-progresso');
  if (painel) painel.textContent = 'G-code validado: ' + resp.blocos +
    ' blocos. Z nao sera enviado ao GRBL.';
}

async function enviarImagemIA(input, processamento = 'ia') {
  if (!input.files || !input.files[0]) return;
  const arquivo = input.files[0];
  input.value = '';
  const reader = new FileReader();
  reader.onload = async function(e) {
    const modo = document.getElementById('sel-profundidade').value;
    const resp = await apiPost('upload_imagem', { imagem_b64: e.target.result, modo_profundidade: modo, processamento, nome: arquivo.name });
    if (!resp.ok) { alert(resp.erro || 'Falha ao carregar imagem.'); return; }
    await carregarEstadoInicial();
  };
  reader.onerror = () => alert('Nao foi possivel ler a imagem.');
  reader.readAsDataURL(arquivo);
}

async function enviarCmdTerminal() {
  const inp = document.getElementById('inp-cmd-term');
  const cmd = inp.value.trim();
  if (!cmd) return;
  inp.value = '';
  const r = await apiPost('terminal_cmd', { cmd });
  if (!r.ok) alert(r.erro || r.resp || 'Erro no terminal integrado.');
  if (r.historico) {
    const box = document.getElementById('term-historico');
    box.textContent = r.historico.slice().reverse().map(h => `[${h.hora}] (${h.dir}) ${h.msg}`).join('\n');
    box.scrollTop = box.scrollHeight;
  }
  await carregarEstadoInicial();
}

async function consultarSettingsGrbl() {
  const r = await apiPost('ler_settings_grbl');
  document.getElementById('box-grbl-settings').textContent = (r.linhas || []).join('\n') || 'Sem resposta.';
}

function alternarVista() {
  modoVista3D = !modoVista3D;
  document.getElementById('btn-modo-vista').textContent = modoVista3D ? 'Vista 2D' : 'Vista 3D';
  desenharMatriz();
}

async function exportarGCode() {
  // Recupera TODAS as linhas; a caixa na interface exibe somente uma previa.
  const resposta = await fetch('/api/matrix');
  const dados = await resposta.json();
  const texto = '; SMART MATRIX: XY LOGICO; X GRBL = -X LOGICO. NAO ENVIAR DIRETAMENTE AO GRBL.\n' + (dados.gcode || []).join('\n') + '\n';
  const url = URL.createObjectURL(new Blob([texto], {type:'text/plain;charset=utf-8'}));
  const a = document.createElement('a');
  a.href = url;
  a.download = dados.gcode_importado ? 'smart_matrix_importado_logico.gcode' : 'smart_matrix_v46_logico.gcode';
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

function desenharMatriz() {
  const canvas = document.getElementById('canvas-matriz');
  const ctx = canvas.getContext('2d');
  const W = canvas.width, H = canvas.height;
  ctx.fillStyle = '#070b16';
  ctx.fillRect(0, 0, W, H);

  if (!estadoMatriz || !estadoMatriz.length) return;
  const rows = estadoMatriz.length;
  const cols = estadoMatriz[0].length;
  const cores = ['#0f172a', '#1e3a8a', '#1d4ed8', '#0284c7', '#0891b2', '#0d9488', '#10b981', '#f59e0b', '#f43f5e'];

  if (!modoVista3D) {
    const pad = 28;
    const cellW = (W - pad * 2) / cols;
    const cellH = (H - pad * 2) / rows;

    if (fonteJobAtiva === 'gcode' && previaGcode && Array.isArray(previaGcode.tracos)) {
      // Trajetoria: apenas os quadrados coloridos representam acionamentos de Z.
      ctx.save();
      ctx.lineWidth = 1.1;
      for (const segmento of previaGcode.tracos) {
        const [x0, y0, x1, y1, tipo] = segmento;
        if (![x0, y0, x1, y1].every(Number.isFinite)) continue;
        ctx.beginPath();
        ctx.strokeStyle = tipo === 1 ? 'rgba(34,211,238,.64)' : 'rgba(148,163,184,.17)';
        ctx.setLineDash(tipo === 1 ? [] : [2, 4]);
        ctx.moveTo(pad + (x0 + 0.5) * cellW, pad + (y0 + 0.5) * cellH);
        ctx.lineTo(pad + (x1 + 0.5) * cellW, pad + (y1 + 0.5) * cellH);
        ctx.stroke();
      }
      ctx.restore();
    }

    const zImportado = fonteJobAtiva === 'gcode' && Array.isArray(previaGcode?.pontos_z_continuos);
    if (zImportado) {
      for (const [x,y,nv] of previaGcode.pontos_z_continuos) {
        ctx.fillStyle = cores[Math.min(8, nv)];
        ctx.fillRect(pad + x*cellW, pad + y*cellH, Math.max(1.5,cellW-0.4), Math.max(1.5,cellH-0.4));
      }
    } else {
      for (let y = 0; y < rows; y++) {
        for (let x = 0; x < cols; x++) {
          const nv = estadoMatriz[y][x] || 0;
          if (nv === 0) continue;
          ctx.fillStyle = cores[Math.min(8, nv)];
          ctx.fillRect(pad + x * cellW, pad + y * cellH, Math.max(1.5, cellW - 0.4), Math.max(1.5, cellH - 0.4));
        }
      }
    }

    ctx.strokeStyle = '#334155';
    ctx.strokeRect(pad, pad, W - pad * 2, H - pad * 2);

    if (configCoord.usar_janela_plotagem && Array.isArray(configCoord.janela_indices)) {
      const [c0, c1, r0, r1] = configCoord.janela_indices;
      ctx.save();
      ctx.strokeStyle = '#38bdf8';
      ctx.lineWidth = 1.5;
      ctx.setLineDash([6, 4]);
      ctx.strokeRect(pad + c0 * cellW, pad + r0 * cellH, (c1 - c0 + 1) * cellW, (r1 - r0 + 1) * cellH);
      ctx.restore();
    }

    ctx.font = 'bold 11px monospace';
    {
      const [xMin,yTopo] = configCoord.grade_top_left || [-297,297];
      const [xMax,yBase] = configCoord.grade_bottom_right || [0,0];
      ctx.fillStyle = '#f43f5e';
      ctx.fillText(`(${Number(xMin).toFixed(2)}, ${Number(yTopo).toFixed(2)})`, pad + 2, 18);
      ctx.fillStyle = '#fbbf24';
      ctx.fillText(`(${Number(xMax).toFixed(2)}, ${Number(yTopo).toFixed(2)})`, W - pad - 88, 18);
      ctx.fillStyle = '#10b981';
      ctx.fillText(`(${Number(xMin).toFixed(2)}, ${Number(yBase).toFixed(2)})`, pad + 2, H - 8);
      ctx.fillStyle = '#38bdf8';
      ctx.fillText(`(${Number(xMax).toFixed(2)}, ${Number(yBase).toFixed(2)})`, W - pad - 88, H - 8);
    }

    // A origem de trabalho nao e necessariamente um centro de pino.
    const [gx, gy] = configCoord.grade_top_left || [-297, 297];
    const passo = configCoord.passo_nominal_mm || 3;
    const projetar = (x,y) => [pad + ((x-gx)/passo+0.5)*cellW, pad + ((gy-y)/passo+0.5)*cellH];
    const [hx,hy] = projetar(...(configCoord.ponto_home_xy || [0,0]));
    ctx.save();
    ctx.fillStyle = '#fbbf24';
    ctx.fillRect(hx-3, hy-3, 6, 6);
    ctx.font = 'bold 11px monospace';
    ctx.textAlign = 'right';
    ctx.fillText('Home (0,0)', Math.min(W-8,hx-8), Math.min(H-22,hy-12));
    ctx.restore();
    // Pino de referencia e um ponto independente, nao altera o Home.
    if (Array.isArray(configCoord.pino_ref)) {
      const [rx,ry] = projetar(...configCoord.pino_ref);
      ctx.save();
      ctx.strokeStyle = '#38bdf8';
      ctx.lineWidth = 1.5;
      ctx.strokeRect(rx-4, ry-4, 8, 8);
      ctx.fillStyle = '#38bdf8';
      ctx.font = '10px monospace';
      ctx.fillText('Origem da grade', rx+7, ry+15);
      ctx.restore();
    }
    if (posCabecote.valido) {
      const [cx,cy] = projetar(posCabecote.x_mm,posCabecote.y_mm);
      ctx.strokeStyle = '#f43f5e';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(cx, cy, 7, 0, Math.PI * 2);
      ctx.stroke();
    }
  } else {
    const cx0 = W * 0.5, cy0 = H * 0.16;
    const scale = Math.min(W, H) * (2.65 / 620);
    const zImportado = fonteJobAtiva === 'gcode' && Array.isArray(previaGcode?.pontos_z_continuos);
    const desenharPino = (x,y,nv) => {
      const isoX = cx0 + (x-y)*scale;
      const isoY = cy0 + (x+y)*(scale*0.52) - nv*3.2;
      ctx.fillStyle = nv > 0 ? cores[Math.min(8,nv)] : '#162038';
      ctx.fillRect(isoX,isoY,3.2,3.2+nv*2.2);
    };
    for (let y = 0; y < rows; y += 2) {
      for (let x = 0; x < cols; x += 2) desenharPino(x,y,0);
    }
    if (zImportado) {
      for (const [x,y,nv] of previaGcode.pontos_z_continuos) desenharPino(x,y,nv);
    } else {
      for (let y=0;y<rows;y++) for (let x=0;x<cols;x++) {
        const nv=estadoMatriz[y][x] || 0;
        if (nv>0) desenharPino(x,y,nv);
      }
    }
    const [gx,gy] = configCoord.grade_top_left || [-297,297];
    const passo = configCoord.passo_nominal_mm || 3;
    const isoXY = (x,y) => {
      const col=(x-gx)/passo, lin=(gy-y)/passo;
      return [cx0+(col-lin)*scale,cy0+(col+lin)*(scale*0.52)];
    };
    const [hx,hy] = isoXY(...(configCoord.ponto_home_xy || [0,0]));
    ctx.fillStyle='#fbbf24';ctx.fillRect(hx-3,hy-3,6,6);
    ctx.font='11px monospace';ctx.fillText('Home (0,0)',hx+8,hy+14);
    if (Array.isArray(configCoord.pino_ref)) {
      const [rx,ry]=isoXY(...configCoord.pino_ref);
      ctx.strokeStyle='#38bdf8';ctx.strokeRect(rx-4,ry-4,8,8);
    }
    if (posCabecote.valido) {
      const [cx,cy]=isoXY(posCabecote.x_mm,posCabecote.y_mm);
      ctx.strokeStyle='#f43f5e';ctx.beginPath();ctx.arc(cx,cy,6,0,Math.PI*2);ctx.stroke();
    }
  }
}

async function carregarEstadoInicial() {
  const res = await fetch('/api/matrix');
  const d = await res.json();
  if (d.fontes_job) {
    const f = d.fontes_job;
    fonteJobAtiva = f.fonte_ativa;
    revisaoProjeto = f.revisao;
    nomeGcodeCarregado = f.nome_gcode;
    descricaoTrabalho = f.trabalho_atual || null;
    document.getElementById('trabalho-atual').textContent = descricaoTrabalho
      ? 'Trabalho atual: ' + descricaoTrabalho
      : 'Nenhum trabalho carregado';
  }
  if (d.coord) {
    configCoord = d.coord;
    document.getElementById('v44-ref').textContent = 'Origem da grade: ' + d.coord.pino_ref.join(', ');
    if (d.coord.plot_x_min !== undefined) document.getElementById('inp-plot-xmin').value = d.coord.plot_x_min;
    if (d.coord.plot_x_max !== undefined) document.getElementById('inp-plot-xmax').value = d.coord.plot_x_max;
    if (d.coord.plot_y_min !== undefined) document.getElementById('inp-plot-ymin').value = d.coord.plot_y_min;
    if (d.coord.plot_y_max !== undefined) document.getElementById('inp-plot-ymax').value = d.coord.plot_y_max;
    const ji = d.coord.janela_indices;
    const lblJ = document.getElementById('lbl-status-janela');
    if (d.coord.usar_janela_plotagem) {
      if (ji) {
        const nc = ji[1] - ji[0] + 1, nr = ji[3] - ji[2] + 1;
        lblJ.style.color = '#34d399';
        lblJ.textContent = `Área ativa (${d.coord.modo_janela_plotagem}): ${nc}×${nr} = ${ji[4]} pinos na janela.`;
      } else {
        lblJ.style.color = '#fbbf24';
        lblJ.textContent = '⚠ 0 pinos nessa janela! Confira se X e Y estão dentro dos limites Z.';
      }
    } else {
      lblJ.style.color = '#95a6d1';
      lblJ.textContent = 'Área total ativa (100 × 100 pinos).';
    }
    const av = document.getElementById('lbl-avisos');
    av.style.display = (d.coord.avisos && d.coord.avisos.length) ? 'block' : 'none';
    av.textContent = (d.coord.avisos || []).map(a => '⚠ ' + a).join('\n');
  }
  const cinzaDireto = d.imagem_cinza_direta === true;
  const seletorProf = document.getElementById('sel-profundidade');
  seletorProf.disabled = cinzaDireto && fonteJobAtiva !== 'gcode';
  seletorProf.title = fonteJobAtiva === 'gcode' ? 'Modo para a proxima imagem IA; nao altera o G-code.' : (cinzaDireto ? 'Tons de cinza diretos: niveis fixos, sem IA. Carregue uma imagem IA para usar estes modos.' : 'Modo de profundidade da imagem IA.');
  previaGcode = fonteJobAtiva === 'gcode' ? (d.gcode_preview || null) : null;
  estadoMatriz = previaGcode ? previaGcode.matriz : (d.matriz || []);
  const info = document.getElementById('preview-gcode-info');
  const titulo = document.getElementById('titulo-mapa');
  if (previaGcode) {
    info.style.display = 'block';
    const mensagens = [
      'Prévia do G-code: ' + previaGcode.pinos_ativos + ' pinos distintos, ' +
      previaGcode.acionamentos_z + ' acionamentos Z e ' +
      previaGcode.movimentos_xy + ' movimentos XY.',
      'Traços ciano: G1 (movimento). Traços cinza: G0 (deslocamento). ' +
      'Apenas quadrados coloridos representam pinos acionados.',
      ...(previaGcode.notas || [])
    ];
    info.textContent = mensagens.join(' ');
    titulo.textContent = 'Malha 100 × 100 — G-code importado: ' + (nomeGcodeCarregado || 'arquivo');
  } else {
    info.textContent = '';
    info.style.display = 'none';
    titulo.textContent = cinzaDireto ? 'Mapa Tátil 2D/3D — Tons de cinza (sem IA)' : 'Mapa Tátil 2D/3D — Matriz 100 × 100';
  }
  linhasGcodeAtual = Array.isArray(d.gcode) ? d.gcode : [];
  if (document.getElementById('modal-gcode').classList.contains('open')) atualizarVisualizacaoGcode();
  document.getElementById('badge-qtd-pinos').textContent = previaGcode
    ? String(previaGcode.pinos_ativos) + ' pinos no G-code'
    : String(d.pinos_ativos || 0) + ' pinos';
  if (fonteJobAtiva === 'gcode' && d.gcode_importado) document.getElementById('usar-parametros-gcode').checked = !!d.usar_parametros_arquivo;
  desenharMatriz();
}

let statusEmCurso45 = false;
async function atualizarStatus() {
  if (statusEmCurso45) return;
  statusEmCurso45 = true;
  try {
    const res = await fetch('/api/status');
    const st = await res.json();
    renderDiagnostico(st);
    if(st.coord) document.getElementById('v44-ref').textContent = 'Origem da grade: ' + st.coord.pino_ref.join(', ');
    const posicaoValida = st.posicao_valida === true;
    const textoXY = i => posicaoValida ? st.wpos[i].toFixed(3)+' mm' : (!st.status_recente ? 'Sem leitura' : !st.home_xy?.referenciado ? 'Não referenciado' : 'Posição inválida');
    document.getElementById('dro-wx').textContent = textoXY(0);
    document.getElementById('dro-wy').textContent = textoXY(1);
    document.getElementById('dro-wz').textContent = `Nivel ${st.job.nivel_z || 0}`;
    document.getElementById('dro-mx').textContent = st.mpos_valido ? st.mpos[0].toFixed(2)+' mm' : '—';
    document.getElementById('dro-gx').textContent = st.wpos_valido ? st.wpos_grbl[0].toFixed(2)+' mm (bruto)' : '—';
    document.getElementById('dro-my').textContent = st.mpos_valido ? st.mpos[1].toFixed(2)+' mm' : '—';
    const estado = document.getElementById('grbl-state-badge');
    estado.textContent = !st.serial_sincronizada ? 'Serial não sincronizada' : !st.status_recente ? 'Sem status recente' : `${st.simulado ? 'Simulado' : 'GRBL'} · ${st.estado_grbl} · ${posicaoValida ? 'Home OK' : 'Sem posição válida'}`;
    estado.style.color = posicaoValida ? '#34d399' : '#fbbf24';
    estado.title = st.erro_serial || '';
    document.getElementById('status-porta-pill').textContent = `Porta: ${st.porta_grbl || '—'} · ${st.serial_sincronizada ? 'sincronizada' : 'sem sincronismo'}`;
    primeiroPinoPendente44 = st.job?.aguardando_primeiro_pino || null;
    document.getElementById('v44-confirmar-primeiro').style.display = primeiroPinoPendente44 ? '' : 'none';
    if (st.modo_z) {
      const nomesModo = {
        simulacao: 'Simulacao integral — relés fisicos Z desativados',
        teste_xy: 'Z em repouso — testes diretos disponíveis',
        completo: 'Z preparado para a operação atual',
        desconectado: 'GRBL desconectado — Z bloqueado',
        inconsistente: 'Falha de modo — Z bloqueado'
      };
      const el = document.getElementById('estado-modo-z');
      el.textContent = nomesModo[st.modo_z.modo] || st.modo_z.mensagem;
      el.style.color = st.modo_z.fisico_habilitado ? '#fbbf24' : '#38bdf8';
    }

    posCabecote = {
      valido: posicaoValida,
      x_mm: posicaoValida ? st.wpos[0] : null,
      y_mm: posicaoValida ? st.wpos[1] : null,
      x_idx: posicaoValida && st.idx ? st.idx[0] : null,
      y_idx: posicaoValida && st.idx ? st.idx[1] : null,
      nivel_z: st.job.nivel_z || 0
    };
    document.getElementById('dro-pn').textContent = st.status_recente
      ? 'Chaves XY/GRBL: ' + (st.pinos_ativos || 'livres') + (posicaoValida ? (st.idx ? ' | Grade: col. '+st.idx[0].toFixed(3)+', lin. '+st.idx[1].toFixed(3) : ' | Fora dos centros extremos') : '')
      : 'Status GRBL indisponível';

    if (st.home_xy && st.home_xy.ativo) {
      document.getElementById('info-progresso').textContent = 'Home XY: ' + st.home_xy.fase;
    } else if (primeiroPinoPendente44) {
      document.getElementById('info-progresso').textContent = 'Aguardando confirmacao do primeiro pino (ate 120 s): Z em repouso. Use o botão de confirmação no controle de plotagem.';
    } else if (st.job && st.job.ativo) {
      document.getElementById('info-progresso').textContent = `${st.job.nome_programa || 'Job'}: ${st.job.atual}/${st.job.total} (X=${st.job.x_mm}mm, Y=${st.job.y_mm}mm)`;
    } else {
      document.getElementById('info-progresso').textContent =
        st.job.erro ? 'Falha: ' + st.job.erro : (st.job.concluido ? 'Concluido' : (st.home_xy?.erro ? 'Home: '+st.home_xy.erro : st.home_xy?.referenciado ? 'Home XY confirmado · G54' : 'Execute Home XY'));
    }
    if (st.logs) {
      const lb = document.getElementById('box-logs');
      lb.textContent = st.logs.slice().reverse().map(l => `[${l.hora}] ${l.msg}`).join('\n');
      lb.scrollTop = lb.scrollHeight;
    }
    desenharMatriz();
  } catch (e) {
    posCabecote.valido = false;
    document.getElementById('dro-wx').textContent = 'Sem leitura';
    document.getElementById('dro-wy').textContent = 'Sem leitura';
    document.getElementById('grbl-state-badge').textContent = 'Sem comunicação';
    document.getElementById('grbl-state-badge').style.color = '#fbbf24';
    desenharMatriz();
    console.error('Falha ao atualizar telemetria Smart Matrix:', e);
    document.getElementById('info-progresso').textContent = 'Telemetria indisponivel';
  } finally { statusEmCurso45 = false; }
}

window.addEventListener('DOMContentLoaded', async () => {
  carregarRecuosHome();
  await carregarEstadoInicial();
  await atualizarStatus();
  setInterval(atualizarStatus, 650);
});
</script>
</body>
</html>
"""


# ==============================================================================
# SECAO 7: SERVIDOR HTTP/JSON E PONTO DE ENTRADA PRINCIPAL
# ==============================================================================

_grbl_global = None
# Adaptadores legados para a API, telemetria e testes: centralizar MUTACOES
# em RepositorioProjetoStudio, sem mudar o formato HTTP nem o HTML atual.
_matriz_atual = None
_matriz_bruta = None
_modo_operacao_atual = "Aguardando imagem"
_gcode_atual = []
_trajetoria_atual = []
estado_importacao_gcode = {"linhas": None, "programa": None, "nome": None, "usar_parametros_arquivo": False}
_imagem_origem = None
_estado_projeto_lock = threading.RLock()
# Fonte e numero de revisao pertencem somente ao RepositorioProjetoStudio.


class RepositorioProjetoStudio:
    """Dono das transacoes de edicao da matriz, importacao e fonte ativa.

    Os nomes globais antigos continuam apenas como ponte temporaria para
    codigo externo: mutacoes de projeto sao concentradas neste componente.
    O lock e compartilhado com a API para leitura consistente do preview.
    """
    def __init__(self, lock):
        self.lock = lock
        self._fonte = "matriz"
        self._revisao = 0
        self._nome_matriz = None
        self.importacao = estado_importacao_gcode

    def resumo(self):
        with self.lock:
            importado = self.importacao["programa"] is not None
            trabalho = None
            if self._fonte == "gcode" and importado:
                trabalho = "G-code — " + (self.importacao.get("nome") or "arquivo.gcode")
            elif self._fonte == "matriz" and _modo_operacao_atual not in ("Aguardando imagem", "Matriz vazia"):
                trabalho = _modo_operacao_atual
                if self._nome_matriz:
                    trabalho += " — " + self._nome_matriz
            return {
                "trabalho_atual": trabalho,
                "fonte_ativa": self._fonte,
                "revisao": self._revisao,
                "gcode_importado": importado,
                "nome_gcode": self.importacao.get("nome") if importado else None,
                "blocos_gcode": len(self.importacao["programa"] or []),
                "usar_parametros_arquivo": bool(self.importacao.get("usar_parametros_arquivo", False)),
                "matriz_disponivel": _matriz_atual is not None,
            }

    def fonte_ativa(self):
        with self.lock:
            return self._fonte

    def publicar_matriz(self, nova_matriz, modo_operacao, selecionar_matriz, nome_imagem=None):
        global _matriz_atual, _matriz_bruta, _modo_operacao_atual
        global _gcode_atual, _trajetoria_atual
        nova = np.array(nova_matriz, dtype=np.uint8, copy=True)
        if nova.ndim != 2 or any(not 1 <= d <= 100 for d in nova.shape):
            raise ValueError("Imagem processada deve ter ate 100x100 pixels, sem deformar proporcao.")
        with self.lock:
            modo_novo = modo_operacao or _modo_operacao_atual
            matriz_efetiva = aplicar_janela_na_matriz(nova)
            # Publicar somente apos compilacao bem-sucedida.
            linhas, trajetoria, _ = compilar_matriz_para_estudio(
                matriz_efetiva, modo_novo
            )
            _matriz_bruta = nova
            _modo_operacao_atual = modo_novo
            _matriz_atual = matriz_efetiva
            _gcode_atual = list(linhas)
            _trajetoria_atual = list(trajetoria)
            if selecionar_matriz:
                self._fonte = "matriz"
                self._nome_matriz = str(nome_imagem or "")[:120] or None
                self.importacao.update({"linhas": None, "programa": None, "nome": None, "usar_parametros_arquivo": False})
            elif modo_novo in ("Aguardando imagem", "Matriz vazia"):
                self._nome_matriz = None
            self._revisao += 1

    def importar(self, conteudo, nome, usar_parametros_arquivo=False):
        with self.lock:
            # Uma importacao invalida jamais substitui o arquivo anterior.
            programa = analisar_gcode_hibrido(conteudo)
            linhas = tuple(conteudo.splitlines())
            self.importacao.update({
                "linhas": linhas,
                "programa": tuple(copy.deepcopy(programa)),
                "nome": str(nome or "arquivo.gcode")[:120],
                "usar_parametros_arquivo": bool(usar_parametros_arquivo),
            })
            self._fonte = "gcode"
            self._revisao += 1
            return self.resumo()

    def definir_preferencia_gcode(self, valor):
        if not isinstance(valor, bool):
            raise ValueError("A preferencia deve ser um booleano.")
        with self.lock:
            if self._fonte != "gcode" or self.importacao["programa"] is None:
                raise ValueError("Importe um G-code antes de definir seus parametros.")
            if self.importacao["usar_parametros_arquivo"] != valor:
                self.importacao["usar_parametros_arquivo"] = valor
                self._revisao += 1
            return self.resumo()

    def preparar_plano(self, fonte_esperada=None, revisao_esperada=None):
        """Copia programacao e parametros sem fazer qualquer movimento."""
        with self.lock:
            fonte = self._fonte
            if fonte_esperada is not None and fonte_esperada != fonte:
                return None, "Fonte alterada na interface. Atualize o painel antes de iniciar."
            if revisao_esperada is not None and int(revisao_esperada) != self._revisao:
                return None, "O projeto foi modificado depois da ultima visualizacao. Confira programa e parametros."
            if fonte == "gcode":
                programa_fonte = self.importacao["programa"]
                if not programa_fonte:
                    return None, "Arquivo G-code selecionado nao esta disponivel."
                programa = copy.deepcopy(list(programa_fonte))
                nome = self.importacao.get("nome") or "arquivo.gcode"
                usar_arquivo = bool(self.importacao["usar_parametros_arquivo"])
            else:
                if _matriz_atual is None or not np.any(_matriz_atual):
                    return None, "Matriz vazia ou indisponivel."
                if not _gcode_atual:
                    return None, "G-code da matriz ainda nao foi compilado."
                programa = analisar_gcode_hibrido("\n".join(_gcode_atual))
                nome = "Matriz 100x100"
                usar_arquivo = False
            snapshot = capturar_snapshot_parametros_job()
            return PlanoJobStudio.criar(fonte, nome, usar_arquivo, programa, snapshot), ""


@dataclass(frozen=True)
class PlanoJobStudio:
    """Plano puramente de dados: nao guarda ponteiros para um projeto editavel."""
    origem: str
    nome_programa: str
    usar_parametros_arquivo: bool
    blocos: tuple
    configuracao: ConfiguracaoExecucao

    @classmethod
    def criar(cls, origem, nome, usar_arquivo, programa, configuracao):
        # Blocos do parser possuem apenas valores escalares imutaveis.
        # Tuplas de pares evitam aliasing com a lista original importada.
        blocos = tuple(tuple(sorted(b.items())) for b in programa)
        return cls(
            origem=origem, nome_programa=nome, usar_parametros_arquivo=bool(usar_arquivo),
            blocos=blocos, configuracao=ConfiguracaoExecucao.de_snapshot(configuracao),
        )

    def programa(self):
        return [dict(b) for b in self.blocos]


_repositorio_projeto = RepositorioProjetoStudio(_estado_projeto_lock)


# Funcoes antigas permanecem como ADAPTADORES. Novos caminhos usam
# RepositorioProjetoStudio + PlanoJobStudio + MotorExecucaoGCode.
def obter_fonte_job_ativa():
    return _repositorio_projeto.fonte_ativa()


def obter_estado_fontes_job():
    return _repositorio_projeto.resumo()


def atualizar_matriz_global(nova_matriz, modo_operacao=None, descartar_importacao=False, nome_imagem=None):
    """Uma nova imagem seleciona a matriz e substitui o G-code anterior."""
    # Recompilar a matriz publicada (ex.: apos mudar calibracao/janela) deve partir
    # da imagem BRUTA; reaplicar 'encaixar' sobre a ja encaixada a encolheria de novo.
    if _matriz_atual is not None and nova_matriz is _matriz_atual and _matriz_bruta is not None:
        nova_matriz = _matriz_bruta
    return _repositorio_projeto.publicar_matriz(nova_matriz, modo_operacao, descartar_importacao, nome_imagem)


def configurar_janela_plotagem(usar, modo, x_min, x_max, y_min, y_max):
    global PLOT_X_MIN,PLOT_X_MAX,PLOT_Y_MIN,PLOT_Y_MAX,MODO_JANELA_PLOTAGEM
    if usar is not True or modo != "encaixar":
        raise ValueError("Area Z obrigatoria, modo encaixar.")
    x0,x1,y0,y1=map(float,(x_min,x_max,y_min,y_max))
    a,b,c,d=AREA_Z_MAXIMA
    if not (a<=x0<x1<=b and c<=y0<y1<=d):
        raise ValueError("Area deve estar dentro dos limites Z informados.")
    anterior=(PLOT_X_MIN,PLOT_X_MAX,PLOT_Y_MIN,PLOT_Y_MAX)
    PLOT_X_MIN,PLOT_X_MAX,PLOT_Y_MIN,PLOT_Y_MAX=x0,x1,y0,y1
    if obter_indices_janela_plotagem() is None:
        PLOT_X_MIN,PLOT_X_MAX,PLOT_Y_MIN,PLOT_Y_MAX=anterior
        raise ValueError("Area sem centros de pinos.")
    if _matriz_bruta is not None: atualizar_matriz_global(_matriz_bruta)
    return obter_estado_coordenadas()


def carregar_gcode_importado(conteudo, nome, usar_parametros_arquivo=False):
    return _repositorio_projeto.importar(conteudo, nome, usar_parametros_arquivo)


def definir_preferencia_parametros_gcode(valor):
    return _repositorio_projeto.definir_preferencia_gcode(valor)


class PreparadorJobStudio:
    """Faz a ponte entre plano de dados e unico executor de hardware."""
    def __init__(self, repositorio):
        self.repositorio = repositorio

    def iniciar(self, grbl, fonte_esperada=None, revisao_esperada=None):
        # Preserva lock da fonte ate confirmar a reserva do executor,
        # evitando um job de outra revisao por corrida entre requests.
        with self.repositorio.lock:
            plano, erro = self.repositorio.preparar_plano(fonte_esperada, revisao_esperada)
            if plano is None:
                return False, erro
            ok = executar_job_gcode_em_background(
                grbl, plano.programa(),
                origem=plano.origem,
                usar_parametros_arquivo=plano.usar_parametros_arquivo,
                parametros_job=plano.configuracao,
                nome_programa=plano.nome_programa,
            )
            if not ok:
                return False, "Job nao iniciado: maquina ocupada, nao referenciada ou validacao falhou."
            return True, f"Job iniciado com snapshot do programa {plano.nome_programa} ({plano.origem})."


_preparador_jobs = PreparadorJobStudio(_repositorio_projeto)


def iniciar_job_selecionado(grbl, fonte_esperada=None, revisao_esperada=None):
    return _preparador_jobs.iniciar(grbl, fonte_esperada, revisao_esperada)


def obter_porta_diagnostico_virtual(grbl):
    """Nunca entrega uma porta fisica ao painel de injecao de falhas."""
    if grbl is None or not grbl.modo_simulacao or grbl.conexao_real:
        return None
    porta = grbl.ser
    return porta if isinstance(porta, PortaSimulada) and porta.is_open else None


def obter_diagnostico_simulacao(grbl, leitura):
    porta = obter_porta_diagnostico_virtual(grbl)
    if porta is None:
        return None
    with _job_lock:
        estado = {
            "operacao": _tipo_operacao,
            "geracao": _geracao_operacao,
            "pausado": _job_pausado,
            "abortado": abortar_job_evento.is_set(),
            "paradas": _paradas_em_curso,
        }
    return dict(porta.diagnostico(), **estado,
                fase_home=grbl.home_xy_estado.get("fase", ""),
                chaves_encontradas=grbl.home_xy_estado.get("chaves_encontradas", []),
                status_raw=leitura.ultimo_status_raw,
                erro_serial=grbl.erro_serial,
                status_pendente=grbl._status_pendente,
                comando_pendente=bool(grbl._comando_pendente))


class StudioRequestHandler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        return

    def _enviar_json(self, dados, status=200):
        corpo = json.dumps(dados, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(corpo)))
        self.end_headers()
        self.wfile.write(corpo)

    def do_GET(self):
        parsed = urllib.parse.urlparse(self.path)
        if parsed.path in ("/", "/index.html"):
            corpo = HTML_CONCEITUAL.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(corpo)))
            self.end_headers()
            self.wfile.write(corpo)
            return

        if parsed.path == "/api/matrix":
            with _estado_projeto_lock:
                fonte = obter_estado_fontes_job()
                matriz = _matriz_atual.tolist() if _matriz_atual is not None else []
                gcode = (list(estado_importacao_gcode["linhas"] or []) if _repositorio_projeto.fonte_ativa() == "gcode"
                         else list(_gcode_atual))
                pins = int(np.count_nonzero(_matriz_atual)) if _matriz_atual is not None else 0
                linhas_importadas = len(estado_importacao_gcode["linhas"] or [])
                coord = obter_estado_coordenadas()
                imagem_cinza_direta = _modo_operacao_atual == "Imagem em tons de cinza (sem IA)"
                # Nao sobrescrever a matriz de IA: o G-code importado possui
                # sua propria previa, alinhada aos mesmos 4 cantos fisicos.
                programa_importado = estado_importacao_gcode["programa"]
                gcode_preview = (
                    gerar_preview_gcode_malha(programa_importado)
                    if fonte["fonte_ativa"] == "gcode" and programa_importado is not None
                    else None
                )
            self._enviar_json({
                "matriz": matriz, "gcode": gcode, "gcode_importado": fonte["gcode_importado"],
                "gcode_preview": gcode_preview,
                "imagem_cinza_direta": imagem_cinza_direta,
                "usar_parametros_arquivo": fonte["usar_parametros_arquivo"],
                "linhas_importadas": linhas_importadas,
                "pinos_ativos": pins, "coord": coord, "fontes_job": fonte,
            })
            return

        if parsed.path == "/api/status":
            # Durante operacao, o executor/Home e dono das consultas seriais.
            # A interface le a ultima telemetria sem criar fila de comandos ?.
            if _tipo_operacao is None:
                _grbl_global.atualizar_status()
            leitura = _grbl_global.capturar_posicao()
            agora = time.monotonic()
            recente = leitura.recente(agora=agora)
            posicao_valida = (leitura.trabalho_confirmado(agora=agora)
                              and not fora_dos_limites(*leitura.wpos[:2]))
            self._enviar_json({
                "serial_sincronizada": leitura.sincronizada,
                "erro_serial": _grbl_global.erro_serial,
                "revisao_posicao": leitura.revisao,
                "sessao_serial": leitura.sessao,
                "status_recente": recente,
                "mpos_valido": leitura.mpos_valido and recente,
                "wpos_valido": leitura.wpos_valido and recente,
                "wco_valido": leitura.wco_valido and recente,
                "posicao_valida": posicao_valida,
                "porta_grbl": _grbl_global.porta_atual,
                "simulado": bool(_grbl_global.modo_simulacao and not _grbl_global.conexao_real),
                "modo_z": obter_estado_modo_z(),
                "estado_grbl": leitura.estado,
                "wpos": leitura.wpos if posicao_valida else None,
                "wpos_grbl": leitura.wpos_grbl if recente and leitura.wpos_valido else None,
                "mpos": leitura.mpos if recente and leitura.mpos_valido else None,
                "wco": leitura.wco if recente and leitura.wco_valido else None,
                "pinos_ativos": leitura.pinos_pn if recente else None,
                "wcs": _grbl_global.wcs_ativo,
                "coord": obter_estado_coordenadas(),
                "idx": indice_continuo_na_grade(*leitura.wpos[:2]) if posicao_valida else None,
                "job": dict(_job_progresso),
                "home_xy": dict(_grbl_global.home_xy_estado, referenciado=leitura.home_xy_referenciado),
                "diagnostico_simulacao": obter_diagnostico_simulacao(_grbl_global, leitura),
                "logs": list(ESTADO_ESTUDIO["logs"])[:35],  # mais recentes primeiro
            })
            return

        self._enviar_json({"erro": "Rota nao encontrada"}, 404)

    def do_POST(self):
        global _job_pausado, MODO_PROFUNDIDADE, FEED_RATE
        tamanho = int(self.headers.get("Content-Length", 0))
        if tamanho > 6_000_000:
            self._enviar_json({"ok": False, "erro": "Requisicao maior que 6 MB."}, 413)
            return
        try:
            bruto = self.rfile.read(tamanho).decode("utf-8") if tamanho > 0 else "{}"
            dados = json.loads(bruto) if bruto else {}
            if not isinstance(dados, dict):
                raise ValueError("JSON deve conter um objeto.")
        except (UnicodeError, ValueError) as exc:
            self._enviar_json({"ok": False, "erro": f"Requisicao invalida: {exc}"}, 400)
            return
        acao = dados.get("action", "")
        if acao == "simulacao_diagnostico":
            return self._executar_acao_com_erros(acao, dados)
        # Serializa acoes manuais/mutacoes e reserva a maquina ate a sua conclusao.
        # Hold, resume, abort e iniciar_job nao podem depender dessa reserva.
        simultanea = acao in ("confirmar_primeiro_pino_job", "testar_trajetoria_xy", "iniciar_job", "iniciar_home_xy", "home_automatico") or (
            acao == "ugs_cmd" and dados.get("cmd") in ("hold", "resume", "abort", "jog_cancel", "soft_reset")
        ) or (
            acao == "terminal_cmd" and str(dados.get("cmd", "")).strip().upper() in ("!", "~", "RESET", "CTRL+X", "CTRL-X", "0X18")
        )
        if simultanea:
            return self._executar_acao_com_erros(acao, dados)
        manual_xy = (acao in ("jog", "ir_xy_mm") or
                     (acao == "ugs_cmd" and dados.get("cmd") == "ir_zero_trabalho") or
                     (acao == "terminal_cmd" and bool(re.search(r"\bG0?[01]\s+X", str(dados.get("cmd", "")).upper()))))
        if not reservar_operacao("manual_xy" if manual_xy else "manual"):
            self._enviar_json({"ok": False, "erro": "Maquina ocupada: finalize ou aborte o trabalho atual."}, 409)
            return
        try:
            return self._executar_acao_com_erros(acao, dados)
        finally:
            liberar_operacao()

    def _executar_acao_com_erros(self, acao, dados):
        try:
            return self._executar_acao_POST(acao, dados)
        except (ValueError, TypeError, KeyError, OverflowError) as exc:
            registrar_log(f"Acao {acao} rejeitada: {exc}", "erro")
            self._enviar_json({"ok": False, "erro": str(exc)}, 400)
        except RuntimeError as exc:
            # Erros de estado da CNC (chave nao detectada, limite de busca,
            # Pn:Y ainda ativo, GRBL em Alarm ou comunicacao serial) sao
            # esperados e precisam chegar ao operador, nunca como HTTP 500.
            detalhe = str(exc) or "Operacao interrompida sem diagnostico."
            registrar_log(f"Acao {acao} interrompida: {detalhe}", "erro")
            self._enviar_json({
                "ok": False, "erro": detalhe, "acao": acao,
                "orientacao": "Verifique estado do GRBL e registros da operacao.",
            }, 409)
        except Exception as exc:
            registrar_log(f"Acao {acao} falhou: {type(exc).__name__}: {exc}", "erro")
            self._enviar_json({
                "ok": False,
                "erro": "Falha interna inesperada; verifique os logs do SmartV46.",
                "acao": acao,
            }, 500)

    def _executar_acao_POST(self, acao, dados):
        global _job_pausado, MODO_PROFUNDIDADE, FEED_RATE, _imagem_origem

        if acao == "simulacao_diagnostico":
            porta = obter_porta_diagnostico_virtual(_grbl_global)
            if porta is None:
                self._enviar_json({"ok": False, "erro": "Disponivel somente com GRBL virtual."}, 403)
                return
            porta.configurar_diagnostico(dados.get("acao_diag"), dados.get("valor"), dados.get("eixo"))
            self._enviar_json({"ok": True})
            return

        if acao == "carregar_gcode":
            conteudo = dados.get("conteudo", "")
            estado = carregar_gcode_importado(
                conteudo, dados.get("nome", "arquivo.gcode"),
                usar_parametros_arquivo=dados.get("usar_parametros_arquivo", False),
            )
            registrar_log(
                f"G-code importado e selecionado: {estado['nome_gcode']} "
                f"({estado['blocos_gcode']} blocos), independente da matriz.",
                "ok",
            )
            self._enviar_json({"ok": True, "blocos": estado["blocos_gcode"], "fontes_job": estado})
            return

        if acao == "definir_parametros_gcode":
            estado = definir_preferencia_parametros_gcode(dados.get("usar_parametros_arquivo"))
            self._enviar_json({"ok": True, "fontes_job": estado})
            return

        if acao == "ir_xy_mm":
            x,y=float(dados["x"]),float(dados["y"])
            bloquear_z_fisico("Movimento manual XY")
            ok,st,det=_grbl_global.mover_xy_e_aguardar(x,y,feed=100.0)
            self._enviar_json({"ok":ok,"erro":None if ok else det or st},200 if ok else 409)
            return
        if acao == "confirmar_primeiro_pino_job":
            confirmar_primeiro_pino_job(_grbl_global, dados.get("confirmado"), dados.get("alvo"))
            self._enviar_json({"ok": True})
            return
        if acao == "config_janela_plotagem":
            estado = configurar_janela_plotagem(
                dados.get("usar_janela_plotagem"), dados.get("modo_janela_plotagem", "encaixar"),
                dados.get("plot_x_min"), dados.get("plot_x_max"),
                dados.get("plot_y_min"), dados.get("plot_y_max"),
            )
            self._enviar_json({"ok": True, "coord": estado})
            return

        if acao == "conectar_portas":
            p_grbl = dados.get("porta_grbl", _grbl_global.porta_atual)
            ok_grbl = _grbl_global.conectar(p_grbl)
            # Conectar() desarma e fecha SEMPRE os GPIOs fisicos antes de trocar a porta.
            self._enviar_json({"ok": bool(ok_grbl), "grbl": ok_grbl,
                               "modo_z": obter_estado_modo_z()})
            return

        if acao == "jog":
            dx = float(dados.get("dx", 0.0))
            dy = float(dados.get("dy", 0.0))
            feed = float(dados.get("feed", FEED_RATE))
            ok, detalhe = _grbl_global.executar_jog_ugs(dx=dx, dy=dy, feed=feed)
            self._enviar_json({"ok": ok, "erro": None if ok else detalhe}, 200 if ok else 409)
            return

        if acao in ("home_automatico", "iniciar_home_xy"):
            # Mesmos defaults e validacao para ambos os nomes da API.
            if dados.get("seguranca_confirmada") is not True:
                self._enviar_json({"ok": False, "erro": "Confirme alimentacao, percurso livre e parada eletrica independente."}, 400)
                return
            try:
                parametros = {
                    "direcao_x": float(dados.get("direcao_x", HOME_DIRECOES_GRBL[0])),
                    "direcao_y": float(dados.get("direcao_y", HOME_DIRECOES_GRBL[1])),
                    "curso_x": float(dados.get("curso_x", HOME_AUTO_CURSO_MAX_MM)),
                    "curso_y": float(dados.get("curso_y", HOME_AUTO_CURSO_MAX_MM)),
                    "passo": float(dados.get("passo", HOME_AUTO_TRECHO_MM)),
                    "feed": float(dados.get("feed", HOME_AUTO_FEED)),
                    "recuo": float(dados.get("recuo_x", HOME_AUTO_RECUO_X_MM)),
                    "recuo_y": float(dados.get("recuo_y", HOME_AUTO_RECUO_Y_MM)),
                    "coord_x": float(dados.get("coord_x", 0.0)),
                    "coord_y": float(dados.get("coord_y", 0.0)),
                    "seguranca_confirmada": True,
                }
                # Os sentidos sao inteiros apos validacao sem truncar sinais invalidos.
                if (parametros["direcao_x"], parametros["direcao_y"]) != HOME_DIRECOES_GRBL:
                    raise ValueError("Home exige busca nativa X- e Y-.")
                parametros["direcao_x"],parametros["direcao_y"] = HOME_DIRECOES_GRBL
                ConfiguracaoHomeXY.validar(**parametros)
            except (TypeError, ValueError, OverflowError) as exc:
                self._enviar_json({"ok": False, "erro": str(exc)}, 400)
                return
            ok, mensagem = iniciar_home_xy_em_background(_grbl_global, **parametros)
            self._enviar_json({"ok": ok, "mensagem": mensagem, "erro": None if ok else mensagem},
                              200 if ok else 409)
            return

        if acao == "ugs_cmd":
            cmd = dados.get("cmd", "")
            if cmd in ("hold", "resume"):
                ok, mensagem = _grbl_global.controlar_pausa(cmd == "hold")
                self._enviar_json({"ok": ok, "mensagem": mensagem, "erro": None if ok else mensagem}, 200 if ok else 409)
                return
            elif cmd in ("abort", "jog_cancel", "soft_reset"):
                ok_parada = _grbl_global.parar_grbl()
                mensagem = ("Hold + Ctrl+X enviados ao GRBL. Home invalidado; confirme a parada fisica."
                            if ok_parada else
                            "Nao foi possivel enviar parada pela USB. ACIONE A PARADA ELETRICA.")
                self._enviar_json({
                    "ok": bool(ok_parada), "mensagem": mensagem,
                    "erro": None if ok_parada else mensagem,
                }, 200 if ok_parada else 503)
                return
            elif cmd == "unlock":
                ok, detalhe = _grbl_global.enviar_comando("$X")
                if not ok:
                    raise RuntimeError(detalhe or "GRBL nao confirmou desbloqueio.")
            elif cmd == "ir_zero_trabalho":
                bloquear_z_fisico("Retorno manual a origem")
                ok, detalhe = _grbl_global.voltar_origem()
                if not ok:
                    raise RuntimeError(f"Retorno a origem falhou: {detalhe}")
            elif cmd == "teste_t":
                if not testar_reles_um_a_um():
                    self._enviar_json({"ok": False, "erro": "Teste Z interrompido ou bloqueado."}, 409)
                    return
            elif cmd == "seq_cabecote":
                if not acionar_sequencia_cabecote():
                    self._enviar_json({"ok": False, "erro": "Sequencia Z interrompida ou bloqueada."}, 409)
                    return
            else:
                raise ValueError("Comando nao suportado. Use Home XY e os controles atuais.")
            self._enviar_json({"ok": True})
            return

        if acao in ("testar_z", "testar_gpio_isolado"):
            if (_tipo_operacao == "job"):
                self._enviar_json({"ok": False, "erro": "Z manual bloqueado durante job."})
                return
            nv = int(dados.get("nivel", 1))
            if acao == "testar_gpio_isolado":
                registrar_log("Teste eletrico GPIO: alimentacao dos atuadores deve estar isolada fisicamente.", "aviso")
            ok, info = acionar_eixo_z(nv, teste_eletrico=(acao == "testar_gpio_isolado"))
            self._enviar_json({"ok": ok, "info": info, "erro": None if ok else info.get("erro")}, 200 if ok else 409)
            return

        if acao == "config_cabecote":
            try:
                feed_novo = float(dados.get("feed", FEED_RATE))
                if not math.isfinite(feed_novo) or not 50 <= feed_novo <= 5000:
                    raise ValueError("Feed deve estar entre 50 e 5000 mm/min.")
                parametros = {
                    "on_ms": dados.get("on_ms"), "off_ms": dados.get("off_ms"),
                    "pausa_ms": dados.get("pausa_ms"),
                    "pulsos_por_nivel": dados.get("pulsos_por_nivel"),
                    "usar_fixo": False,
                }
                configurar_parametros_pulsos_z(**parametros)
                FEED_RATE = feed_novo
            except (ValueError, TypeError) as exc:
                self._enviar_json({"ok": False, "erro": str(exc)}, 400)
                return
            if _matriz_atual is not None:
                atualizar_matriz_global(_matriz_bruta)
            self._enviar_json({"ok": True})
            return

        if acao == "testar_trajetoria_xy":
            if not _grbl_global.home_xy_referenciado:
                raise ValueError("Execute Home antes do teste XY.")
            with _estado_projeto_lock:
                if _repositorio_projeto.fonte_ativa() != "matriz":
                    raise ValueError("Teste XY de matriz indisponivel com G-code ativo. Importe uma imagem para testar a matriz.")
                if _matriz_atual is None or not np.any(_matriz_atual): raise ValueError("Importe imagem primeiro.")
                linhas,_,_=compilar_matriz_para_estudio(_matriz_atual)
                prog=[b for b in analisar_gcode_hibrido("\n".join(linhas)) if b["tipo"]!="z"]
                # Feed baixo fixo para primeiro teste. Nenhum GPIO Z.
                for b in prog:
                    if b["tipo"]=="xy": b["feed"]=100.0
                ok=executar_job_gcode_em_background(_grbl_global,prog,origem="teste_xy",nome_programa="Teste XY sem Z")
            self._enviar_json({"ok":ok,"erro":None if ok else "Teste XY nao iniciado; confira log."},200 if ok else 409)
            return
        if acao == "iniciar_job":
            if not _grbl_global.home_xy_referenciado:
                self._enviar_json({"ok": False, "erro": "Home XY por chaves nao confirmado nesta conexao. Execute Home XY antes da plotagem."}, 409)
                return
            ok, mensagem = iniciar_job_selecionado(
                _grbl_global,
                fonte_esperada=dados.get("fonte_esperada"),
                revisao_esperada=dados.get("revisao_esperada"),
            )
            self._enviar_json({"ok": ok, "mensagem": mensagem,
                               "erro": None if ok else mensagem}, 200 if ok else 409)
            return

        if acao == "gerar_padrao":
            padrao = dados.get("padrao")
            nova = gerar_padrao_teste(padrao, NIVEIS_MAX)
            _imagem_origem = None
            atualizar_matriz_global(nova, f"Padrao: {padrao.upper()}", descartar_importacao=True)
            self._enviar_json({"ok": True})
            return

        if acao == "mudar_profundidade":
            if _repositorio_projeto.fonte_ativa() == "gcode":
                self._enviar_json({"ok": False, "erro": "G-code ativo: profundidade nao altera este trabalho."}, 409)
                return
            if _modo_operacao_atual == "Imagem em tons de cinza (sem IA)":
                self._enviar_json({"ok": False, "erro": "Imagem sem IA usa niveis fixos de cinza. Carregue uma imagem IA para mudar a profundidade."}, 409)
                return
            modo = dados.get("modo", "distancia")
            if modo not in ("distancia", "luminancia", "binario"):
                self._enviar_json({"ok": False, "erro": "Modo de profundidade invalido."}, 400)
                return
            if _imagem_origem is None and modo == "luminancia":
                self._enviar_json({"ok": False, "erro": "Luminancia precisa da imagem original; importe uma imagem primeiro."}, 409)
                return
            MODO_PROFUNDIDADE = modo
            if _imagem_origem is not None:
                nova, _ = processar_imagem_para_matriz(_imagem_origem, modo_profundidade=modo)
            elif _matriz_atual is not None:
                mascara = ((_matriz_bruta if _matriz_bruta is not None else _matriz_atual) > 0).astype(np.uint8)
                nova = mascara * NIVEIS_MAX if modo == "binario" else calcular_niveis_por_distancia(mascara, NIVEIS_MAX)
            else:
                self._enviar_json({"ok": False, "erro": "Nao ha matriz para reprocessar."}, 409)
                return
            atualizar_matriz_global(nova)
            self._enviar_json({"ok": True})
            return

        if acao == "upload_imagem":
            processamento = dados.get("processamento", "ia")
            if processamento not in ("ia", "cinza"):
                raise ValueError("Processamento de imagem invalido.")
            if Image is None:
                raise ValueError("Biblioteca Pillow indisponivel.")
            b64_str = dados.get("imagem_b64", "")
            if "," in b64_str:
                b64_str = b64_str.split(",", 1)[1]
            raw = base64.b64decode(b64_str, validate=True)
            with Image.open(io.BytesIO(raw)) as arquivo:
                pil_img = arquivo.convert("RGBA" if processamento == "cinza" else "RGB")
            if processamento == "cinza":
                nova, _ = processar_imagem_cinza_para_matriz(pil_img)
                atualizar_matriz_global(nova, "Imagem em tons de cinza (sem IA)", descartar_importacao=True, nome_imagem=dados.get("nome"))
                _imagem_origem = None
            else:
                modo = dados.get("modo_profundidade", MODO_PROFUNDIDADE)
                if modo not in ("distancia", "luminancia", "binario"):
                    raise ValueError("Modo de profundidade invalido.")
                nova, _ = processar_imagem_para_matriz(pil_img, modo_profundidade=modo)
                atualizar_matriz_global(nova, "Imagem IA (ONNX)", descartar_importacao=True, nome_imagem=dados.get("nome"))
                _imagem_origem = pil_img.copy()
                MODO_PROFUNDIDADE = modo
            self._enviar_json({"ok": True})
            return

        if acao == "terminal_cmd":
            cmd = dados.get("cmd", "")
            res = executar_comando_terminal_integrado(cmd, _grbl_global)
            if _matriz_atual is not None and res.get("atualizar_matriz"):
                atualizar_matriz_global(_matriz_bruta)
            self._enviar_json({
                "ok": res.get("ok", True),
                "resp": res.get("resposta", ""),
                "historico": list(ESTADO_ESTUDIO["terminal"])[:60],  # mais recentes primeiro
            })
            return

        if acao == "ler_settings_grbl":
            ok, detalhe, cfg = _grbl_global.consultar_configuracoes_grbl()
            linhas = [f"{k}={v}" for k, v in cfg.items()]
            self._enviar_json({"ok": ok, "linhas": linhas, "erro": None if ok else detalhe}, 200 if ok else 409)
            return

        self._enviar_json({"erro": f"Acao desconhecida: {acao}"}, 400)


def main():
    global _grbl_global, SIMULADO

    parser = argparse.ArgumentParser(description="Smart Matrix Studio V46 (G-code XY + Z GPIO)")
    parser.add_argument("--simulado", action="store_true", help="Forca operacao em modo simulado")
    parser.add_argument("--porta", type=str, default=PORTA_GRBL, help="Porta serial do GRBL")
    parser.add_argument("--http-port", type=int, default=0, help="Porta HTTP fixa (0 = automatica)")
    args, _ = parser.parse_known_args()

    if args.simulado:
        SIMULADO = True
    _grbl_global = ControladorGRBL()
    grbl_conectado = _grbl_global.conectar("SIMULADO" if SIMULADO else args.porta, BAUD)
    # Padrao seguro: Z permanece desarmado inclusive com GRBL fisico conectado.
    # GPIOs Z sao preparados sob demanda.
    bloquear_z_fisico("Inicializacao: Z fisico desativado por padrao")
    if not grbl_conectado:
        registrar_log("GRBL nao esta pronto; Z mantido bloqueado.", "erro")

    # Inicializa sem imagem ou trajetoria de demonstracao.
    matriz_inicial = np.zeros(TAMANHO_MATRIZ, dtype=np.uint8)
    atualizar_matriz_global(matriz_inicial, "Aguardando imagem")

    t_tel = threading.Thread(target=monitorar_telemetria, daemon=True)
    t_tel.start()

    servidor = ThreadingHTTPServer(("127.0.0.1", args.http_port), StudioRequestHandler)
    porta_http = servidor.server_address[1]
    url = f"http://127.0.0.1:{porta_http}"
    registrar_log(f"Smart Matrix Studio V46 (X logico invertido na fronteira GRBL) iniciado em {url}")

    try:
        webbrowser.open(url)
    except Exception:
        pass

    try:
        servidor.serve_forever()
    except KeyboardInterrupt:
        registrar_log("Encerrando Smart Matrix Studio...")
    finally:
        sistema_ativo.clear()
        _grbl_global.parar_grbl()


if __name__ == "__main__":
    main()
