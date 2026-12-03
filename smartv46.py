#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# SmartV46: X logico negativo, X nativo GRBL positivo. Home nativo preservado.
"""
SMART MATRIX STUDIO V45 - Home XY pelas chaves e plotagem em grade cartesiana.
Origem G54 (0,0) = primeiro pino. Area Z X[-211.6,-124], Y[44.7,177.7], passo de 3 mm.
Envelope XY conservador da origem ate a area Z. Nenhuma mudanca automatica na EEPROM real.
Home preserva busca/recuos do V43 e nao percorre perimetro. Z fisico exige
Home XY concluido e coordenadas validas antes da plotagem automatica. GRBL reporta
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
import signal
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
# Prensa de reset dos pinos: Arduino Mega separado, firmware proprio a 9600.
PORTA_PRENSA = os.environ.get("SMART_MATRIX_PORTA_PRENSA", "/dev/ttyUSB0")
BAUD_PRENSA = 9600
PRENSA_ESPERA_INICIO_S = 4.0    # abrir a USB reinicia o Mega; espera "Sistema pronto"
PRENSA_PRAZO_CICLO_S = 300.0    # ciclo completo; acima disso o abortar e enviado
PRENSA_PRAZO_ABORTO_S = 60.0    # apos abortar: subir a chapa e voltar ao Home da prensa
PRENSA_ESPERA_ENCERRAMENTO_S = 20.0  # ao fechar o programa em ciclo: espera o recolhimento
BAUD = 115200
FEED_RATE = 900.0
FEED_MAX_MM_MIN = 20000.0
FEED_MIN_GCODE_MM_MIN = 1.0  # menor F aceito em G-code importado

# Prazo de tolerancia a atraso de resposta, nao intervalo entre consultas.
# Chaves, alarmes e Abortar continuam tratados assim que detectados.
PRAZO_RESPOSTA_GRBL_S = 60.0
# Tolerancias distintas: estabilidade na recuperacao nao define precisao da grade.
TOL_RECUPERACAO_SERIAL_MM = 1.0
TOL_COERENCIA_REPORT_MM = 0.01
TOL_WCO_HOME_MM = 0.02
LIMITE_BUFFER_RX_BYTES = 64 * 1024

# Unica configuracao nominal de Home XY da bancada (nativo GRBL).
HOME_AUTO_CURSO_MAX_MM = 300.0
HOME_AUTO_FEED = 300.0  # mesma velocidade de busca e recuo; sem alterar bancada
HOME_AUTO_TRECHO_MM = 100.0  # um unico trecho por vez; supervisao de chaves mantida
HOME_MAX_TRECHO_MM = 100.0
HOME_AUTO_RECUO_X_MM = 14.0
HOME_AUTO_RECUO_Y_MM = 7.3
HOME_TIMEOUT_ACK_S = PRAZO_RESPOSTA_GRBL_S
HOME_TIMEOUT_ACK_JOG_S = PRAZO_RESPOSTA_GRBL_S  # ACK apenas; prazo de status independente
HOME_TIMEOUT_SEM_PROGRESSO_S = PRAZO_RESPOSTA_GRBL_S
HOME_MARGEM_BUSCA_S = PRAZO_RESPOSTA_GRBL_S
HOME_FATOR_PRAZO_BUSCA = 3.0
HOME_INTERVALO_LOG_S = 1.5
HOME_RESOLUCAO_COMANDO_MM = 0.001
HOME_MARGEM_CURSO_MM = 1.0  # margem somada ao curso real de trecho cancelado no contato
HOME_AMOSTRAS_CHAVE_PRESA = 3  # amostras Idle seguidas com chave acionada apos o recuo
HOME_FRACAO_MIN_TRECHO = 0.5
HOME_FRACAO_TOL_RECUO = 0.25
HOME_TIMEOUT_TRANSICAO_S = PRAZO_RESPOSTA_GRBL_S
HOME_TIMEOUT_LIBERACAO_S = PRAZO_RESPOSTA_GRBL_S
HOME_TIMEOUT_ORIGEM_S = PRAZO_RESPOSTA_GRBL_S
HOME_TOL_CURSO_MM = 0.06
HOME_TOL_RECUO_MM = 0.35
HOME_TOL_G54_MM = 0.15
HOME_FILA_SEGMENTOS = 1.5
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

MODELO_CALIBRACAO = "grade_home_0_0_3mm_X_negativo_Y_positivo"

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
# Janela inicial de testes informada pelo operador; editavel nos dois modos.
PLOT_X_MIN, PLOT_X_MAX = -211.6, -124.0
PLOT_Y_MIN, PLOT_Y_MAX = 44.7, 177.7
# Envelope de transito anterior preservado; nao autoriza curso de 297 mm.
XY_X_MIN, XY_X_MAX = -211.6, 0.0
XY_Y_MIN, XY_Y_MAX = 0.0, 177.7
# A janela ativa determina onde Z pode atuar; o envelope limita sua edicao.
AREA_Z_MAXIMA = (XY_X_MIN, XY_X_MAX, XY_Y_MIN, XY_Y_MAX)
# Margem apenas no planejamento automatico, nunca expande a area real Z.
TOL_POSICAO_XY_MM = 1.0
# Alinhamento do atuador e janela sao independentes da chegada XY.
TOL_ALVO_Z_MM = 0.20
IDADE_MAX_STATUS_EXECUCAO_S = 3.0
TOL_ENVELOPE_ATUAL_XY_MM = 0.20  # tolerancia da posicao inicial, nao amplia o alvo
MAX_DIVERGENCIAS_IDLE_XY = 3
TIMEOUT_TRANSICAO_HOLD_XY_S = PRAZO_RESPOSTA_GRBL_S  # transicao de pausa/retomada, com reports atuais
MAX_REVALIDACOES_XY = 1
TOL_CENTRO_PINO_MM = 0.35
MARGEM_PLOTAGEM_MM = TOL_ALVO_Z_MM + 0.05

TIMEOUT_OK_GRBL = PRAZO_RESPOSTA_GRBL_S
TIMEOUT_IDLE_GRBL = PRAZO_RESPOSTA_GRBL_S
FATOR_TIMEOUT_MOV = 1.5
MARGEM_TIMEOUT_MOV_S = PRAZO_RESPOSTA_GRBL_S
VELOCIDADE_FALLBACK_GRBL_MM_MIN = 900.0  # estimativa sem EEPROM, nao altera feed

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


TIMEOUT_LEITURA_SERIAL_S = 0.05
STATUS_INTERVALO_MIN_S = 0.20  # no maximo cinco consultas ? por segundo
TIMEOUT_STATUS_PARADO_S = PRAZO_RESPOSTA_GRBL_S  # diagnostico, nunca monitoramento em movimento
TIMEOUT_STATUS_HOME_IDLE_S = PRAZO_RESPOSTA_GRBL_S  # somente Home com ultimo Idle e sem jog pendente
TENTATIVAS_STATUS_PARADO = 5
TIMEOUT_STATUS_XY_MOV_S = PRAZO_RESPOSTA_GRBL_S  # prazo apos envio de consulta em movimento XY
TIMEOUT_STATUS_HOME_MOV_S = PRAZO_RESPOSTA_GRBL_S  # prazo de resposta no Home; sem novo Jog enquanto aguarda
JANELA_STATUS_ATRASADO_S = 0.25
JANELA_RESET_DUPLICADO_S = 1.0  # Abortar repetido antes do banner nao reenvia Ctrl+X
ESPERA_FRENAGEM_MAX_S = 2.0  # Abortar: espera maxima de desaceleracao entre '!' e Ctrl+X
JANELA_DRENAGEM_BANNER_S = 0.25  # descarta banner/ACK atrasado logo apos um banner
# Janela de tentativa, nao prazo de cancelamento do Home.
JANELA_TENTATIVA_STATUS_HOME_S = 0.50
JANELA_TENTATIVA_STATUS_Z_S = 0.50
JANELA_TENTATIVA_STATUS_XY_S = 0.50  # janela por consulta; prazo total permanece separado
DETALHE_DIAGNOSTICO_XY = "diagnostico fisico XY"  # detalhe da reserva do diagnostico
MSG_JOG_CANCELADO_ANTES_ENVIO = "Jog cancelado por Pausar antes do envio; nenhum movimento."
TIMEOUT_BOOT_GRBL_S = PRAZO_RESPOSTA_GRBL_S
# Apenas janela passiva inicial, antes de sondar uma placa ja ligada.
# Nao e timeout de movimento nem limite para receber respostas GRBL.
JANELA_BANNER_INICIAL_S = 0.20


class ComandoXYNaoEnviado(str):
    """Falha confirmada antes da escrita do G1, sem ACK incerto."""


class ComandoXYRevalidar(ComandoXYNaoEnviado):
    """A leitura precisa ser refeita antes de qualquer escrita de G1."""


class ComandoXYFalhaProtocolo(str):
    """Transacao incerta ou estado inseguro; exige parada, nunca reenvio."""


class ComandoXYRecusado(str):
    """Resposta error explicita do GRBL; politica conservadora de parada."""


@dataclass(frozen=True)
class EstadoPausaXY:
    geracao: int = -1
    ciclo: int = 0
    inicio: object = None
    retomada: object = None
    acumulado: float = 0.0

    def tempo_pausado(self, agora):
        return self.acumulado + (max(0.0, agora-self.inicio) if self.inicio is not None else 0.0)

    def iniciar(self, agora):
        return replace(self, ciclo=self.ciclo+1, inicio=agora, retomada=None)

    def retomar(self, agora):
        return replace(self, acumulado=self.tempo_pausado(agora), inicio=None, retomada=agora)


class HomeChaveYAmbigua(RuntimeError):
    """Y inicialmente ativo, sem identificacao da extremidade; nenhum Jog enviado."""


class HomeStatusRecuperado(RuntimeError):
    """Jog cancelado e repouso confirmado pelo diagnostico; Home nao concluido."""


VOLTAR_ORIGEM = True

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

MODAIS_GRBL_XY = "G21 G90 G54"
CONSULTAS_GRBL_LEITURA = ("$$", "$G", "$#", "$I", "$N")
RE_AJUSTE_GRBL = re.compile(r"\$(\d+)[ \t]*=[ \t]*(.*)", re.DOTALL)
PARAMETROS_CALIBRACAO_GRBL = frozenset(str(n) for base in (100, 110, 120) for n in range(base, base + 4))
PARAMETROS_SEM_NOVO_HOME_GRBL = frozenset(str(n) for base in (110, 120) for n in range(base, base + 4))
MODAIS_GRBL_XY_INDIVIDUAIS = tuple(MODAIS_GRBL_XY.split())

DICA_FIM_DE_CURSO = (
    "Fim de curso ativo: confira a posicao e a leitura Pn no diagnostico. "
    "Verifique a fiacao e a configuracao $5 com a bancada desenergizada. "
    "Nao mova o carro manualmente; siga o procedimento de Home XY."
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
    # O pixel inferior direito (99,99) e o primeiro pino: G54 X0 Y0.
    hx, hy = ponto_home_xy()
    return (hx - (TAMANHO_MATRIZ[1]-1)*PASSO_NOMINAL_MALHA_MM,
            hy + (TAMANHO_MATRIZ[0]-1)*PASSO_NOMINAL_MALHA_MM)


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
    # Margem nos limites da janela; as linhas dos eixos do Home sao centros
    # calibrados, nao uma borda externa da grade.
    xmax = PLOT_X_MAX if PLOT_X_MAX == 0.0 else PLOT_X_MAX-m
    ymin = PLOT_Y_MIN if PLOT_Y_MIN == 0.0 else PLOT_Y_MIN+m
    cols = [c for c in range(TAMANHO_MATRIZ[1])
            if PLOT_X_MIN + m - 1e-9 <= x0+p*c <= xmax+1e-9]
    rows = [r for r in range(TAMANHO_MATRIZ[0])
            if ymin - 1e-9 <= y0-p*r <= PLOT_Y_MAX-m+1e-9]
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
        "envelope_xy": [XY_X_MIN, XY_X_MAX, XY_Y_MIN, XY_Y_MAX],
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
            "completo": "Z fisico habilitado para a operacao atual.",
            "desconectado": "GRBL desconectado; Z fisico bloqueado.",
            "inconsistente": "Modo de simulacao e conexao fisica inconsistentes; Z bloqueado.",
        }[modo],
    }


MSG_FALHA_DESLIGAR_Z = "FALHA AO DESLIGAR RELE Z: CORTE A ALIMENTACAO DOS ATUADORES."


def _desligar_e_liberar_reles_z():
    """Chamado apenas com trava_gpio_z adquirida. Retorna False se algum
    rele nao confirmou o desligamento (off() falhou duas vezes)."""
    todos_desligados = True
    for rele in tuple(reles_z):
        desligado = False
        for tentativa in (1, 2):
            try:
                rele.off()
                desligado = True
                break
            except Exception as exc:
                registrar_log(f"Nao foi possivel desligar rele Z (tentativa {tentativa}/2): {exc}", "erro")
        if not desligado:
            todos_desligados = False
        try:
            rele.close()
        except Exception as exc:
            registrar_log(f"Nao foi possivel liberar GPIO Z: {exc}", "erro")
    reles_z.clear()
    return todos_desligados


def desligar_z_no_encerramento(timeout_s=5.0):
    """Encerramento: sistema_ativo ja foi limpo, o que interrompe pulsos em
    curso. Aguarda no maximo timeout_s pela trava para nao travar a saida."""
    global MODO_Z_FISICO_HABILITADO
    if not trava_gpio_z.acquire(timeout=timeout_s):
        registrar_log("Encerramento: trava GPIO Z ocupada; " + MSG_FALHA_DESLIGAR_Z, "erro")
        return False
    try:
        MODO_Z_FISICO_HABILITADO = False
        ok = _desligar_e_liberar_reles_z()
    finally:
        trava_gpio_z.release()
    if not ok:
        registrar_log("Encerramento: " + MSG_FALHA_DESLIGAR_Z, "erro")
    return ok


def bloquear_z_fisico(motivo="Modo Teste fisico XY: Z bloqueado"):
    """Desarma e libera objetos fisicos; seguro mesmo se GRBL mudar para simulacao.
    Retorna False se algum rele nao confirmou o desligamento."""
    global MODO_Z_FISICO_HABILITADO
    with trava_gpio_z:
        MODO_Z_FISICO_HABILITADO = False
        ok = _desligar_e_liberar_reles_z()
    if not ok:
        registrar_log(f"{MSG_FALHA_DESLIGAR_Z} ({motivo})", "erro")
        return False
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


def habilitar_z_fisico(*, manual=False):
    """Arma Z em Idle; Home e obrigatorio para plotagem, nao para teste manual."""
    global MODO_Z_FISICO_HABILITADO
    with trava_gpio_z:
        grbl = globals().get("_grbl_global")
        if (grbl is None or getattr(grbl, "ser", None) is None
                or not getattr(grbl, "conexao_real", False)
                or getattr(grbl, "modo_simulacao", False)
                or str(getattr(grbl, "porta_atual", "")).upper() == "SIMULADO"
                or SIMULADO):
            return False, "Z fisico proibido sem conexao GRBL fisica nao simulada."
        if not manual and not grbl.capturar_posicao().home_xy_referenciado:
            return False, "Execute Home XY por chaves antes da plotagem com Z."
        if not GPIO_DISPONIVEL or OutputDevice is None:
            return False, "Biblioteca/controlador GPIO indisponivel na Raspberry Pi."
        if abortar_job_evento.is_set():
            return False, "Operacao abortada: Z fisico nao habilitado."
        status, leitura = obter_status_xy_para_z(grbl)
        if not status:
            return False, "Z nao habilitado: GRBL sem resposta completa ao '?'; ausencia de Pn em status valido e normal."
        if not leitura_idle_z(grbl, status, leitura) or (not manual and not grbl.posicao_trabalho_confirmada(leitura)):
            return False, f"GRBL precisa confirmar Idle para habilitar Z ({status})."
        if any(p in pinos_ativos(status) for p in "XY"):
            return False, "Chaves X/Y acionadas: Z fisico nao habilitado."
        MODO_Z_FISICO_HABILITADO = True
        if not inicializar_gpio_z():
            MODO_Z_FISICO_HABILITADO = False
            _desligar_e_liberar_reles_z()
            return False, "Nao foi possivel inicializar fisicamente os reles Z."
        return True, "Z armado em repouso."

def teste_xy_em_reposo_confirmado(grbl):
    """Somente o teste XY, sem movimento pendente ou estado inseguro."""
    if (_tipo_operacao != "job" or _job_progresso.get("origem") != "teste_xy"
            or operacao_cancelada() or _paradas_em_curso or z_em_execucao.is_set()
            or not grbl.ser or not getattr(grbl.ser, "is_open", True)
            or not grbl._serial_sincronizada or grbl._comando_pendente is not None):
        return False
    leitura = grbl.capturar_posicao()
    # O ultimo Idle autoriza somente aguardar telemetria, nunca mover.
    return (leitura.home_xy_referenciado and leitura.sessao == grbl._serial_epoch
            and leitura.ultimo_status_raw.startswith(("<Idle|", "<Idle>"))
            and not any(p in pinos_ativos(leitura.ultimo_status_raw) for p in "XY"))


def ler_status_com_retentativa(grbl, tentativas=3, timeout=None):
    timeout = TIMEOUT_STATUS_PARADO_S if timeout is None else timeout
    if _tipo_operacao == "job" or (_tipo_operacao in ("manual_xy", "prensa") and grbl._serial_sincronizada):
        # Mesmo prazo total para teste XY, plotagem e movimento manual;
        # nunca espera 60 s antes de renovar a primeira consulta perdida.
        return grbl.consultar_status_xy_job(timeout)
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
    if _tipo_operacao in (None, "manual"):
        return consultar_repouso_z_manual(grbl)
    if _tipo_operacao == "job":
        status = grbl.consultar_status_xy_job(TIMEOUT_STATUS_PARADO_S)
        return status, grbl.capturar_posicao()
    with grbl.lock:
        if grbl.capturar_posicao().ultimo_status_raw.startswith("<Idle|") and grbl._comando_pendente is None:
            # Se a leitura anterior expirou, atualiza com XY parado,
            # sem iniciar sondagem modal no job.
            status = grbl._ler_status_nolock(
                timeout=TIMEOUT_STATUS_PARADO_S, diagnostico_parado=True)
        else:
            status = grbl._ler_status_nolock(timeout=TIMEOUT_STATUS_PARADO_S, prazo_apos_envio=True)
        return status, grbl.capturar_posicao()


def consultar_repouso_z_manual(grbl):
    """Recupera telemetria em janelas curtas, sem autorizar pulso sem Idle.
    Nunca envia movimento, desbloqueio ou reset. Job conserva seu caminho.
    """
    prazo = time.monotonic()+TIMEOUT_STATUS_PARADO_S
    with grbl.lock:
        epoch = grbl._serial_epoch
        recuperando = grbl._status_pendente
        idle_confirmado = False
        status = ""
        aviso = False
        while time.monotonic() < prazo:
            if (operacao_cancelada() or _paradas_em_curso or _job_pausado
                    or epoch != grbl._serial_epoch or not grbl._serial_sincronizada
                    or grbl._comando_pendente is not None or not grbl.ser):
                return "", grbl.capturar_posicao()
            timeout = min(JANELA_TENTATIVA_STATUS_Z_S, prazo-time.monotonic())
            if timeout <= 0:
                break
            status = grbl._renovar_consulta_status_nolock(epoch,prazo) if grbl._status_pendente else ""
            if not status:
                status = grbl._ler_status_nolock(timeout=timeout, prazo_apos_envio=True,
                                                prazo_absoluto=prazo, diagnostico_parado=True)
            leitura = grbl.capturar_posicao()
            if epoch != grbl._serial_epoch or not grbl._serial_sincronizada or operacao_cancelada():
                return "", leitura
            if (status.startswith(("ALARM:", "<Alarm", "<Door", "<Sleep"))
                    or any(p in pinos_ativos(status) for p in "XY")):
                return status, leitura
            if leitura_idle_z(grbl,status,leitura):
                if not recuperando or idle_confirmado:
                    return status, leitura
                idle_confirmado = True
                continue
            idle_confirmado = False
            if status and leitura.estado not in ("IDLE","JOG","RUN"):
                return status, leitura
            recuperando = True
            if not aviso:
                registrar_log("Teste Z: aguardando Idle atual; nenhum pulso enviado.", "info")
                aviso = True
            abortar_job_evento.wait(min(0.05,max(0.0,prazo-time.monotonic())))
        return "", grbl.capturar_posicao()


def leitura_idle_z(grbl, status, leitura):
    return (status.startswith("<Idle") and leitura.estado == "IDLE"
            and leitura.ultimo_status_raw == status and leitura.recente()
            and leitura.sessao == grbl._serial_epoch and grbl._serial_sincronizada
            and leitura.mpos_valido and not grbl._status_pendente
            and grbl._comando_pendente is None)


def obter_status_xy_para_z(grbl):
    """Reutiliza a publicacao Idle ja confirmada, se ainda valida.
    So consulta USB quando a leitura nao permite confirmar a posicao.
    A reserva exclusiva impede outro movimento durante a fase Z.
    """
    with grbl.lock:
        leitura = grbl.capturar_posicao()
        if leitura_idle_z(grbl, leitura.ultimo_status_raw, leitura):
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
    plotagem = (_tipo_operacao == "job") or alvo_xy is not None
    if plotagem and not grbl.capturar_posicao().home_xy_referenciado:
        return False, "Home XY nao referenciado: Z bloqueado para plotagem."
    status, leitura = obter_status_xy_para_z(grbl)
    if not status:
        return False, "Z bloqueado: GRBL sem resposta completa ao '?'; nao e necessario existir campo Pn."
    if not leitura_idle_z(grbl, status, leitura):
        return False, f"Bloqueado: GRBL nao confirmou Idle ({status})."
    if any(p in pinos_ativos(status) for p in "XY"):
        return False, "Fim de curso X/Y acionado; Z bloqueado."
    # Sem Home, o teste manual depende de bancada livre; nunca autoriza plotagem.
    if not plotagem and not leitura.home_xy_referenciado:
        if abortar_job_evento.is_set():
            return False, "Z bloqueado: operacao abortada."
        return True, ""
    if not grbl.posicao_trabalho_confirmada(leitura):
        return False, "Z bloqueado: posicao de trabalho nao confirmada."
    x,y = leitura.wpos[:2]
    if alvo_xy is not None and math.hypot(x-alvo_xy[0], y-alvo_xy[1]) > TOL_ALVO_Z_MM:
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
            ok, motivo = habilitar_z_fisico(manual=True)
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
                    # Nao perder pulsos: aguardar retomada e revalidar. Uma
                    # nova pausa durante a revalidacao volta a aguardar.
                    interrompido = False
                    while True:
                        if not aguardar_liberacao_z():
                            interrompido = True
                            break
                        pronto, motivo = validar_conexao_fisica_z(alvo_xy, teste_eletrico=teste_eletrico)
                        if not pronto or abortar_job_evento.is_set():
                            info["erro"] = motivo or "Z interrompido antes do pulso."
                            interrompido = True
                            break
                        if not _job_pausado:
                            break
                    if interrompido:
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
# ==============================================================================
# PRENSA DE RESET DOS PINOS (ARDUINO MEGA SEPARADO, SERIAL 9600)
# ==============================================================================
# O firmware da prensa ja esta gravado no Arduino e nao e alterado aqui:
#   "I\n" inicia o ciclo; qualquer caractere visivel durante o ciclo aborta
#   (sobe a chapa e leva o carro ao Home). '\r' e '\n' sao ignorados.
#   Mensagens usadas: "Sistema pronto...", "--- A iniciar o ciclo ---",
#   "Ciclo k de N", "Descendo...", "Subindo...", "A regressar ate a chave...",
#   "Regresso finalizado!", "[ABORTADO] ...", "[FALHA NO HOME] ...",
#   "[ERRO] ...", "--- Fim. Escreva I para repetir ---" (sempre no fim).
# Durante o ciclo o programa so escuta: qualquer byte visivel abortaria.

_FASES_PRENSA_EM_CICLO = ("iniciando", "ciclo", "abortando")


class PortaSimuladaPrensa:
    """Arduino da prensa virtual, com a mesma sequencia de mensagens do
    firmware real em tempo acelerado. Nunca aciona hardware."""

    def __init__(self, ciclos=3, etapa_s=0.05):
        self.is_open = True
        self.ciclos = ciclos
        self.etapa_s = etapa_s
        self.escritas = []
        self._linhas = deque(["Sistema pronto. Escreva I e prima Enter para iniciar.",
                              "Durante o ciclo, qualquer tecla = ABORTAR E IR PARA HOME."])
        self._cond = threading.Condition()
        self._em_ciclo = False
        self._abortar = threading.Event()

    def _emitir(self, texto):
        with self._cond:
            self._linhas.append(texto)
            self._cond.notify_all()

    def _ciclo(self):
        self._emitir("--- A iniciar o ciclo ---")
        abortado = False
        for i in range(1, self.ciclos+1):
            self._emitir(f"Ciclo {i} de {self.ciclos}")
            for etapa in ("  Descendo...", "  Subindo..."):
                if self._abortar.wait(self.etapa_s):
                    abortado = True
                    break
                self._emitir(etapa)
            if abortado:
                break
        if abortado:
            self._emitir("[ABORTADO] Interrompendo ciclo e recolhendo para Home...")
            self._emitir("A regressar ate a chave (Home)...")
            time.sleep(self.etapa_s)
            self._emitir("[ABORTADO] Prensa recolhida e carro em Home!")
        else:
            self._emitir("A regressar ate a chave (Home)...")
            time.sleep(self.etapa_s)
            self._emitir("Regresso finalizado!")
        self._em_ciclo = False
        self._emitir("--- Fim. Escreva I para repetir ---")

    def write(self, dados):
        self.escritas.append(bytes(dados))
        texto = bytes(dados).decode("ascii", errors="ignore")
        if self._em_ciclo:
            if any(c not in "\r\n" for c in texto):
                self._abortar.set()
        elif texto.strip().upper() == "I":
            self._em_ciclo = True
            self._abortar.clear()
            threading.Thread(target=self._ciclo, daemon=True, name="prensa-simulada").start()
        return len(dados)

    def readline(self):
        with self._cond:
            if not self._linhas and self.is_open:
                self._cond.wait(0.2)
            if self._linhas:
                return (self._linhas.popleft() + "\r\n").encode()
        return b""

    def close(self):
        with self._cond:
            self.is_open = False
            self._cond.notify_all()


class ControladorPrensa:
    """Conexao serial com o Arduino da prensa. Uma leitura continua em
    thread propria atualiza o estado a partir das mensagens do firmware."""

    def __init__(self):
        self.ser = None
        self._lock = threading.Lock()
        self._fim_ciclo = threading.Event()
        self._pronta_evento = threading.Event()
        self._estado = {"porta": "", "simulada": False, "conectada": False, "pronta": False,
                        "fase": "desconectada", "etapa": "", "ciclo": 0, "total": 0,
                        "resultado": "", "erro": "", "ultima_linha": "", "inicio_ts": None}

    def estado(self):
        with self._lock:
            estado = dict(self._estado)
        estado["em_ciclo"] = estado["fase"] in _FASES_PRENSA_EM_CICLO
        estado["tempo_s"] = (round(time.monotonic()-estado["inicio_ts"], 1)
                             if estado["inicio_ts"] is not None and estado["em_ciclo"] else None)
        estado.pop("inicio_ts", None)
        return estado

    def _atualizar(self, **campos):
        with self._lock:
            self._estado.update(campos)

    def conectar(self, porta, porta_grbl=None):
        """Abre a porta da prensa. Abrir a USB reinicia o Mega (DTR): espera
        a mensagem de inicio por ate PRENSA_ESPERA_INICIO_S."""
        self.fechar()
        porta = (porta or "").strip()
        simulada = porta.upper() == "SIMULADO"
        if not simulada and porta_grbl and porta == porta_grbl:
            self._atualizar(porta=porta, fase="desconectada",
                            erro="A porta da prensa e a mesma do GRBL; confira as portas USB.")
            return False
        try:
            if simulada:
                ser = PortaSimuladaPrensa()
            elif serial is None:
                raise RuntimeError("pyserial ausente")
            else:
                try:
                    ser = serial.Serial(porta, BAUD_PRENSA, timeout=0.2, write_timeout=1.0, exclusive=True)
                except TypeError:
                    ser = serial.Serial(porta, BAUD_PRENSA, timeout=0.2, write_timeout=1.0)
        except Exception as exc:
            self._atualizar(porta=porta, simulada=simulada, conectada=False, pronta=False,
                            fase="desconectada", erro=f"Nao foi possivel abrir {porta}: {exc}")
            registrar_log(f"Prensa: porta {porta} indisponivel ({exc}).", "aviso")
            return False
        self._pronta_evento.clear()
        with self._lock:
            self.ser = ser
            self._estado.update(porta=porta, simulada=simulada, conectada=True, pronta=False,
                                fase="aguardando inicio", etapa="", ciclo=0, total=0,
                                resultado="", erro="", ultima_linha="", inicio_ts=None)
        threading.Thread(target=self._ler, args=(ser,), daemon=True, name="prensa-serial").start()
        if not self._pronta_evento.wait(PRENSA_ESPERA_INICIO_S):
            with self._lock:
                if self.ser is ser and self._estado["fase"] == "aguardando inicio":
                    # Placa que nao reinicia ao abrir a USB nao reimprime a
                    # mensagem de inicio; '\n' e ignorado pelo firmware.
                    self._estado.update(pronta=True, fase="pronta",
                                        erro="Sem mensagem de inicio do Arduino; confira a porta se o ciclo nao iniciar.")
        with self._lock:
            ok = self.ser is ser and self._estado["pronta"]
        registrar_log(f"Prensa conectada em {porta}." if ok else f"Prensa em {porta}: {self.estado()['erro']}",
                      "ok" if ok else "aviso")
        return ok

    def encerrar(self):
        """Fim do programa. Fechar a USB reinicia o Mega (DTR) e cortaria o
        recolhimento: em ciclo, aborta e espera o firmware terminar antes."""
        if self.abortar():
            self._fim_ciclo.wait(PRENSA_ESPERA_ENCERRAMENTO_S)
        self.fechar()

    def fechar(self):
        with self._lock:
            ser, self.ser = self.ser, None
            self._estado.update(conectada=False, pronta=False, fase="desconectada")
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def _ler(self, ser):
        # readline com timeout pode devolver linha parcial: junta ate '\n'.
        buffer = bytearray()
        while True:
            with self._lock:
                if self.ser is not ser:
                    return
            try:
                dados = ser.readline()
            except Exception as exc:
                with self._lock:
                    if self.ser is ser:
                        self.ser = None
                        self._estado.update(conectada=False, pronta=False, fase="desconectada",
                                            erro=f"USB da prensa desconectada: {exc}")
                        self._fim_ciclo.set()
                registrar_log(f"Prensa: leitura serial falhou ({exc}).", "erro")
                return
            if not dados:
                if not getattr(ser, "is_open", True):
                    return
                continue
            buffer.extend(dados)
            if len(buffer) > 4096:
                buffer.clear()  # ruido sem quebra de linha
            while b"\n" in buffer:
                bruto, _, resto = bytes(buffer).partition(b"\n")
                buffer[:] = resto
                linha = bruto.decode("utf-8", errors="replace").strip()
                if linha:
                    self._interpretar(linha)

    def _interpretar(self, linha):
        campos = {"ultima_linha": linha}
        log = None
        if linha.startswith("Grbl "):
            campos.update(pronta=False, fase="desconectada",
                          erro="A porta da prensa respondeu como GRBL; as portas USB estao trocadas.")
            log = ("Prensa: a porta configurada e do GRBL. Confira as portas USB.", "erro")
            self._pronta_evento.set()
        elif linha.startswith("Sistema pronto"):
            campos.update(pronta=True, fase="pronta", erro="")
            self._pronta_evento.set()
        elif linha.startswith("--- A iniciar"):
            campos.update(fase="ciclo", etapa="iniciando", resultado="")
        elif m_ciclo := re.match(r"Ciclo (\d+) de (\d+)", linha):
            campos.update(ciclo=int(m_ciclo[1]), total=int(m_ciclo[2]), etapa="andando para o lado")
        elif linha.startswith("Descendo"):
            campos.update(etapa="descendo")
        elif linha.startswith("Subindo"):
            campos.update(etapa="subindo")
        elif linha.startswith("A regressar"):
            campos.update(etapa="voltando ao Home da prensa")
        elif linha.startswith("Regresso finalizado"):
            campos.update(resultado="concluido")
            log = ("Prensa: ciclo concluido, carro no Home.", "ok")
        elif linha.startswith("[ABORTADO] Interrompendo"):
            campos.update(fase="abortando", etapa="subindo a chapa e voltando ao Home")
        elif linha.startswith("[ABORTADO] Prensa recolhida"):
            campos.update(resultado="abortado")
            log = ("Prensa: ciclo abortado; chapa recolhida e carro no Home.", "aviso")
        elif linha.startswith(("[FALHA NO HOME]", "[ERRO]")):
            campos.update(resultado="falha", erro=linha)
            log = ("Prensa: " + linha, "erro")
        elif linha.startswith("--- Fim"):
            with self._lock:
                resultado = self._estado["resultado"] or "falha"
            campos.update(fase="pronta", pronta=True, etapa="", resultado=resultado, inicio_ts=None)
            self._fim_ciclo.set()
        self._atualizar(**campos)
        if log:
            registrar_log(*log)

    def _escrever(self, dados):
        with self._lock:
            ser = self.ser
        if ser is None:
            raise RuntimeError("Prensa desconectada.")
        n = ser.write(dados)
        if n is not None and n != len(dados):
            raise RuntimeError("Escrita parcial na serial da prensa.")

    def abortar(self):
        """Envia um caractere visivel: o firmware sobe a chapa e vai ao Home.
        Fora do ciclo o firmware ignora a linha (so 'I' inicia)."""
        if not self.estado()["em_ciclo"]:
            return False
        try:
            self._escrever(b"A\n")
        except Exception as exc:
            registrar_log(f"Prensa: nao foi possivel enviar o abortar ({exc}). Use a parada fisica.", "erro")
            return False
        self._atualizar(fase="abortando")
        registrar_log("Prensa: abortar enviado ao Arduino.", "aviso")
        return True

    def executar_ciclo(self, cancelado, prazo_s=None):
        """Bloqueia ate o fim do ciclo ('--- Fim'). cancelado() verdadeiro
        envia o abortar uma vez e continua aguardando o recolhimento."""
        prazo_s = PRENSA_PRAZO_CICLO_S if prazo_s is None else prazo_s
        estado = self.estado()
        if not estado["pronta"] or estado["em_ciclo"]:
            return False, "Prensa nao esta pronta: " + (estado["erro"] or estado["fase"])
        self._fim_ciclo.clear()
        self._atualizar(fase="iniciando", etapa="", ciclo=0, total=0, resultado="", erro="",
                        inicio_ts=time.monotonic())
        try:
            self._escrever(b"I\n")
        except Exception as exc:
            self._atualizar(fase="pronta", inicio_ts=None, erro=str(exc))
            return False, f"Nao foi possivel iniciar a prensa: {exc}"
        registrar_log("Prensa: ciclo iniciado.", "info")
        limite = time.monotonic() + prazo_s
        abortado_aqui = False
        while not self._fim_ciclo.wait(0.2):
            if not abortado_aqui and (cancelado() or time.monotonic() > limite):
                expirou = time.monotonic() > limite
                abortado_aqui = True
                self.abortar()
                if expirou:
                    self._atualizar(erro=f"Ciclo da prensa passou de {prazo_s:g} s; abortar enviado.")
                    registrar_log(f"Prensa: ciclo passou de {prazo_s:g} s; abortar enviado.", "erro")
                limite = time.monotonic() + PRENSA_PRAZO_ABORTO_S
            elif abortado_aqui and time.monotonic() > limite:
                self._atualizar(fase="pronta", pronta=False, inicio_ts=None, resultado="falha",
                                erro="Prensa sem resposta apos abortar. Confira a chapa e use a parada fisica.")
                registrar_log("Prensa sem resposta apos abortar. Confira a chapa e use a parada fisica.", "erro")
                return False, "Prensa sem resposta apos abortar."
        estado = self.estado()
        if estado["resultado"] == "concluido":
            return True, "Prensa concluida: pinos nivelados e carro no Home."
        if estado["resultado"] == "abortado":
            return False, "Prensa abortada: chapa recolhida e carro no Home."
        return False, "Prensa terminou com falha: " + (estado["erro"] or estado["ultima_linha"])


def iniciar_prensa_em_background(grbl, prensa):
    """Leva o cabecote XY ao Home (origem) e entao executa o ciclo da prensa,
    com a maquina reservada do inicio ao fim. Exige Home valido: depois de
    um Abortar, o operador refaz o Home XY, que termina na origem."""
    if prensa is None:
        return False, "Prensa nao configurada."
    estado = prensa.estado()
    if not estado["conectada"] or not estado["pronta"]:
        return False, "Prensa nao conectada/pronta: " + (estado["erro"] or estado["fase"])
    if estado["em_ciclo"]:
        return False, "Prensa ja esta em ciclo."
    if not grbl.ser or grbl.conexao_real == grbl.modo_simulacao:
        return False, "Conecte o GRBL antes de acionar a prensa (o cabecote precisa ir ao Home)."
    if not grbl.capturar_posicao().home_xy_referenciado:
        return False, ("Cabecote sem referencia (por exemplo, depois de Abortar). Clique em Home XY: "
                       "o Home termina com o cabecote na origem. Depois acione a prensa.")
    if not reservar_operacao("prensa", detalhe="reset dos pinos"):
        return False, motivo_maquina_ocupada()

    def _worker():
        try:
            bloquear_z_fisico("Prensa: Z desligado durante o reset dos pinos")
            prensa._atualizar(etapa="levando o cabecote ao Home", erro="")
            ok, detalhe = grbl.voltar_origem()
            if not ok:
                prensa._atualizar(erro="Cabecote nao chegou ao Home: " + str(detalhe))
                registrar_log("Prensa nao iniciada: cabecote nao chegou ao Home (" + str(detalhe) + ").", "erro")
                return
            if operacao_cancelada():
                registrar_log("Prensa nao iniciada: operacao abortada.", "aviso")
                return
            ok, mensagem = prensa.executar_ciclo(operacao_cancelada)
            registrar_log(mensagem, "ok" if ok else "aviso")
        except Exception as exc:
            prensa._atualizar(erro=str(exc))
            registrar_log(f"Prensa interrompida: {exc}", "erro")
            prensa.abortar()
        finally:
            liberar_operacao()

    try:
        threading.Thread(target=_worker, daemon=True, name="prensa-reset").start()
    except Exception as exc:
        liberar_operacao()
        return False, f"Nao foi possivel iniciar a prensa: {exc}"
    return True, "Levando o cabecote ao Home e iniciando a prensa."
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
    if fins_xy:
        return False, f"fim de curso {fins_xy} acionado com a maquina parada"
    return True, ""


def fora_dos_limites(x_mm, y_mm):
    return not (math.isfinite(x_mm) and math.isfinite(y_mm) and
                XY_X_MIN-0.000001 <= x_mm <= XY_X_MAX+0.000001 and
                XY_Y_MIN-0.000001 <= y_mm <= XY_Y_MAX+0.000001)





class PortaSimulada:
    """Simulador fiel ao GRBL 1.1h + todos os comandos e registradores do UGS."""
    TEMPO_MOVIMENTO_S = 0.05

    def __init__(self, papel="grbl", *, escala_tempo_jog=12.0):
        if not math.isfinite(escala_tempo_jog) or escala_tempo_jog <= 0:
            raise ValueError("Escala temporal de Jog invalida.")
        self.escala_tempo_jog = escala_tempo_jog  # 1.0 = tempo teorico real
        self.atraso_proximo_ack_jog_s = 0.0
        self.papel = papel
        self.fila = deque([("Grbl 1.1h ['$' for help]", 0.0)])
        self.is_open = True
        self.ocupado_ate = 0.0
        self._jogs = deque()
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
        # formato_real: report como GRBL 1.1 com $10=1 (so MPos) e WCO apenas
        # a cada 10 reports em movimento ou 30 parado. Desligado por padrao.
        self.formato_real = False
        self._reports_ate_wco = 0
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

    def _atualizar_jogs(self, agora):
        """Interpolacao acelerada para testes, nao modelo de dinamica/encoder."""
        while self._jogs:
            inicio, fim, origem, destino = self._jogs[0]
            if agora >= fim:
                self.mpos[:] = destino
                self._jogs.popleft()
            else:
                fracao = max(0.0, min(1.0, (agora-inicio)/(fim-inicio)))
                self.mpos[:] = [a+(b-a)*fracao for a,b in zip(origem,destino)]
                break

    def write(self, dados):
        agora = time.perf_counter()
        self._atualizar_jogs(agora)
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
            estado_report = "Hold:0" if self.estado == "Hold" else self.estado
            if self.formato_real:
                incluir_wco = self._reports_ate_wco <= 0
                self._reports_ate_wco = ((10 if self.estado in ("Run", "Jog", "Hold") else 30) - 1
                                         if incluir_wco else self._reports_ate_wco - 1)
                campo_wco = f"|WCO:{self.wco[0]:.3f},{self.wco[1]:.3f},{self.wco[2]:.3f}" if incluir_wco else ""
                status = (f"<{estado_report}|MPos:{self.mpos[0]:.3f},{self.mpos[1]:.3f},{self.mpos[2]:.3f}"
                          f"|FS:{fs},0{campo_wco}{campo_pn}>")
            else:
                status = (
                    f"<{estado_report}|MPos:{self.mpos[0]:.3f},{self.mpos[1]:.3f},{self.mpos[2]:.3f}|"
                    f"WPos:{wx:.3f},{wy:.3f},{wz:.3f}|WCO:{self.wco[0]:.3f},{self.wco[1]:.3f},{self.wco[2]:.3f}|"
                    f"FS:{fs},0|Ov:{self.override_pct},{self.rapid_override_pct},{self.spindle_override_pct}{campo_pn}>"
                )
            with self._diag_lock:
                atraso = self.atraso_proximo_status_s
                self.atraso_proximo_status_s = 0.0
            if atraso:
                self._diag_registrar("SIM", f"Resposta ? atrasada em {atraso:g} s")
            report = (status, agora+atraso if atraso else 0.0)
            # Realtime pode responder antes do ACK de linha atrasado.
            if self.fila and self.fila[0][0] == "ok" and self.fila[0][1] > agora and not atraso:
                self.fila.appendleft(report)
            else:
                self.fila.append(report)
            return
        if dados == b"!":
            # GRBL 1.1: Feed Hold durante $J cancela o Jog (vai a Idle, sem
            # Hold); nos demais estados entra em Hold.
            em_jog = bool(self._jogs) and self.tipo_movimento == "Jog" and agora < self.ocupado_ate
            self._jogs.clear()
            self.estado = "Idle" if em_jog else "Hold"
            self.ocupado_ate = 0.0
            return
        if dados == b"~":
            self.estado = "Check" if self.check_mode else "Idle"
            return
        if dados == b"\x85":
            self._jogs.clear()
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
            self._jogs.clear()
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
                self._reports_ate_wco = 0  # GRBL envia WCO no report seguinte a mudanca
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

            # Modais de preparacao podem compartilhar uma unica linha.
            # Selecionar o WCS tambem quando G21/G90 acompanham G54.
            modais = up.split()
            if all(m in ("G20", "G21", "G90", "G91", "G54", "G55", "G56", "G57", "G58", "G59") for m in modais):
                for modal in modais:
                    if modal in self.wcs_offsets:
                        self.wcs_ativo = modal
                        self.wco = list(self.wcs_offsets[modal])
                        self._reports_ate_wco = 0  # GRBL envia WCO no report seguinte a mudanca
                    elif modal in ("G20", "G21"):
                        self.unidades = modal
                    else:
                        self.modo_distancia = modal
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
                self._reports_ate_wco = 0  # GRBL envia WCO no report seguinte a mudanca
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
                origem = tuple(self._jogs[-1][3]) if self._jogs else tuple(self.mpos)
                destino = list(origem)
                for indice, match in enumerate((mx,my,mz)):
                    if match:
                        v = float(match.group(1))
                        destino[indice] = origem[indice]+v if inc else v+self.wco[indice]
                inicio = max(agora, self._jogs[-1][1]) if self._jogs else agora
                # Duracao acelerada, proporcional ao deslocamento; permite testar cancelamento parcial.
                duracao = max(self.TEMPO_MOVIMENTO_S, math.dist(origem,destino)*60.0/max(self.feed_atual, 1.0)/self.escala_tempo_jog)
                self.ocupado_ate = inicio+duracao
                self._jogs.append((inicio,self.ocupado_ate,origem,tuple(destino)))
                self.estado = "Jog"
                atraso = self.atraso_proximo_ack_jog_s
                self.atraso_proximo_ack_jog_s = 0.0
                self.fila.append(("ok", agora+atraso if atraso else 0.0))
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
    ultima_wpos_conhecida: object = None
    ultima_wpos_ts: object = None
    ultima_wpos_sessao: object = None

    def recente(self, max_idade=None, agora=None):
        max_idade = IDADE_MAX_STATUS_EXECUCAO_S if max_idade is None else max_idade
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
        self._assinatura_home_xy = None
        self._home_epoch = None
        self._home_movimento_pendente = False
        # Jog manual/diagnostico ($J) em andamento: Pausar envia 0x85 (Jog
        # Cancel) em vez de '!'; GRBL nao pausa um $J, apenas o cancela.
        self._jog_limitado_ativo = False
        self._jog_cancelado = False
        # G1 de mover_xy_e_aguardar em andamento (preparacao a confirmacao).
        self._movimento_xy_ativo = False
        # Portas de outros dispositivos (Arduino da prensa): o GRBL nunca as abre.
        self.portas_reservadas = set()
        # Abortar: frenagem com '!' antes do Ctrl+X (parar_grbl).
        self._frenagem_em_curso = False
        self._frenagem_concluida = threading.Event()
        self._frenagem_concluida.set()
        self._ultimo_reset_ts = None  # ultimo Ctrl+X escrito por parar_grbl
        self._pausa_xy = EstadoPausaXY()
        self.porta_atual = PORTA_GRBL
        self.conexao_real = False
        self.modo_simulacao = False
        # Referencia XY eh valida somente ate reset, alarme ou reconexao da USB.
        self.home_xy_estado = {
            "ativo": False, "concluido": False, "fase": "Nao referenciado",
            "eixo": "", "erro": "", "chaves_encontradas": [],
        }
        self.config_eeprom = {}
        self._config_epoch = None
        self._modais_xy_epoch = None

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

    def conectar(self, porta=None, baud=None, procurar_alternativas=False):
        """Abre somente a porta pedida. procurar_alternativas apenas na
        inicializacao sem porta definida: abrir outra porta reseta o Arduino
        ligado a ela (DTR), inclusive o Arduino de reset independente."""
        global SIMULADO
        self._assinatura_home_xy = None
        porta = (porta or PORTA_GRBL).strip()
        baud = baud or BAUD
        bloquear_z_fisico("Troca/reconexao da porta GRBL")
        self.invalidar_home_xy("Conexao USB reiniciada")
        self._atualizar_posicao(estado="SEM REFERENCIA", ultimo_status_raw="", pinos_pn="")
        with self.lock:
            with self._write_lock:
                # Nao perder a informacao de uma transacao incerta ao reconectar.
                incerto = (self._exige_banner_reset
                    or self._comando_pendente is not None or self._status_pendente)
                self._nova_sessao_serial_nolock(
                    sincronizada=False, aguarda_banner=True,
                    exige_banner=incerto, inicio_sem_banner=not incerto)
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
                if porta in self.portas_reservadas:
                    self.ser = None
                    self.porta_atual = "DESCONECTADO"
                    registrar_log(f"{porta} e a porta da prensa; escolha a porta do GRBL.", "erro")
                    return False
                candidatas = [porta]
                if procurar_alternativas:
                    for p_alt in ("/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyACM2", "/dev/ttyUSB0", "/dev/ttyUSB1"):
                        if p_alt not in candidatas and p_alt not in self.portas_reservadas and os.path.exists(p_alt):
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
            # Uma placa ja ligada pode nao emitir banner ao abrir USB.
            # Escuta breve, depois sonda sem movimento; o prazo longo de
            # banner permanece se ha transacao anterior incerta.
            janela = (min(JANELA_BANNER_INICIAL_S, TIMEOUT_BOOT_GRBL_S)
                      if self._inicio_sem_banner_permitido else TIMEOUT_BOOT_GRBL_S)
            sincronizou = self._aguardar_grbl_pronto_nolock(janela, interromper_se_abortado=True)
            if not sincronizou and self._inicio_sem_banner_permitido and not operacao_cancelada():
                # Nao interrompe uma linha de inicializacao ja em recepcao.
                if self._rx_buffer:
                    sincronizou = self._aguardar_grbl_pronto_nolock(
                        TIMEOUT_BOOT_GRBL_S, interromper_se_abortado=True)
                if not sincronizou and self._inicio_sem_banner_permitido and not operacao_cancelada():
                    registrar_log("Sem banner imediato; consultando GRBL ja inicializado (? e $G).", "info")
                    sincronizou = self._sincronizar_inicio_sem_banner_nolock()
                    # Banner pode chegar durante a sondagem. Ele delimita
                    # nova sessao; preparar_grbl ainda exige status fresco.
                    sincronizou = sincronizou or (self._serial_sincronizada and not operacao_cancelada())
            elif (not sincronizou and self._aguarda_banner and self._exige_banner_reset
                  and janela < TIMEOUT_BOOT_GRBL_S and not operacao_cancelada()):
                sincronizou = self._aguardar_grbl_pronto_nolock(
                    TIMEOUT_BOOT_GRBL_S-janela, interromper_se_abortado=True)
            self._inicio_sem_banner_permitido = False
            if not sincronizou:
                if self._aguarda_banner:
                    self.erro_serial = "Comunicacao GRBL nao confirmada. Confira alimentacao/USB; use Reiniciar GRBL."
                registrar_log(self.erro_serial, "aviso")
                return False
            registrar_log(f"GRBL sincronizado em {time.perf_counter() - t0:.2f}s.", "ok")

        # Sondagem ja confirmou Alarm: nao ha motivo para outra consulta
        # de preparacao modal antes do desbloqueio explicito do operador.
        leitura = self.capturar_posicao()
        if leitura.recente() and leitura.estado == "ALARM":
            registrar_log("GRBL conectado em Alarm; use Desbloquear alarme apos verificar a causa.", "aviso")
            return False
        status_grbl = self.preparar_grbl()
        registrar_log(f"Status do GRBL: {status_grbl or 'sem resposta'}{explicar_pinos(status_grbl)}", "info")
        if not status_grbl:
            registrar_log("GRBL nao preparado; consulte o motivo acima.", "aviso")
        return bool(status_grbl)

    def _ler_linha_nolock(self, limite, interromper_se_abortado=False):
        """Preserva bytes parciais e separa todas as linhas LF/CRLF."""
        while sistema_ativo.is_set() and time.perf_counter() < limite:
            if interromper_se_abortado and operacao_cancelada():
                return ""
            separador = self._rx_buffer.find(b"\n")
            if separador >= 0:
                dados = bytes(self._rx_buffer[:separador])
                del self._rx_buffer[:separador+1]
                linha = dados.decode("utf-8", errors="replace").strip()
                if "\ufffd" in linha or "\x00" in linha:
                    if self._aguarda_banner and not self._serial_sincronizada:
                        # Ruido de abertura/reset da USB (CH340, DTR) antes do
                        # banner: descarta bytes invalidos e conserva a espera.
                        limpa = linha.replace("\ufffd", "").replace("\x00", "").strip()
                        registrar_terminal("RX", f"Ruido serial antes do banner descartado ({len(dados)} bytes).", "aviso")
                        if not limpa:
                            continue
                        linha = limpa
                    else:
                        # Em sessao sincronizada, linha corrompida continua
                        # sendo falha de protocolo, como antes.
                        raise ValueError(f"Linha serial com bytes invalidos: {dados[:40]!r}")
                if linha:
                    return linha
                continue
            try:
                dados = self.ser.readline()
            except (InterruptedError, BlockingIOError):
                # Leitura interrompida/temporariamente indisponivel nao
                # equivale a desconexao. Preserva bytes e transacao.
                if not self.ser or not getattr(self.ser, "is_open", True):
                    raise
                time.sleep(min(TIMEOUT_LEITURA_SERIAL_S, max(0.0, limite-time.perf_counter())))
                continue
            if dados:
                self._rx_buffer.extend(dados)
                if len(self._rx_buffer) > LIMITE_BUFFER_RX_BYTES:
                    self._rx_buffer.clear()
                    raise ValueError("Buffer serial excedeu o limite configurado sem delimitador.")
        return ""

    def _receber_linha_classificada_nolock(self, limite, interromper_se_abortado=False):
        """Ponto comum de recepcao; cada transacao conserva sua politica de ACK."""
        linha = self._ler_linha_nolock(limite, interromper_se_abortado=interromper_se_abortado)
        return (self._tipo_linha_grbl(linha), linha) if linha else ("sem_linha", "")

    def _nova_sessao_serial_nolock(self, *, sincronizada, aguarda_banner=False,
                                    exige_banner=False, inicio_sem_banner=False):
        """Redefine os campos comuns de uma nova sessao, sob _write_lock.

        Cada chamador conserva seu tratamento de banner, buffers e Home.
        """
        self._serial_epoch += 1
        self._config_epoch = None
        self._modais_xy_epoch = None
        self._pausa_xy = EstadoPausaXY()
        self._serial_sincronizada = sincronizada
        self._aguarda_banner = aguarda_banner
        self._exige_banner_reset = exige_banner
        self._inicio_sem_banner_permitido = inicio_sem_banner
        self._reset_sem_banner_permitido = False
        self._comando_pendente = None
        self._status_pendente = False
        self._faltas_status = 0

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
        registrar_log(self.erro_serial + " Verifique USB/alimentacao e restabeleca a comunicacao. Home apenas para plotagem.", "erro")

    def _registrar_banner_nolock(self, linha, epoch):
        with self._write_lock:
            if epoch != self._serial_epoch or not (self._aguarda_banner or self._serial_sincronizada):
                return False
            self._nova_sessao_serial_nolock(sincronizada=True)
            self.config_eeprom = {}
            self.erro_serial = ""
            self.invalidar_home_xy("GRBL inicializado/reiniciado; Home apenas para plotagem.", estado_grbl="RESET")
            epoch_novo = self._serial_epoch
        registrar_terminal("RX", linha, "ok")
        self._drenar_apos_banner_nolock(epoch_novo)
        return True

    def _drenar_apos_banner_nolock(self, epoch):
        """Descarta por ate 250 ms o que chegar logo apos um banner (banner
        de reset repetido, ACK ou report atrasado). Nenhum comando foi enviado
        na nova sessao, entao nada disso pertence a ela. Para imediatamente
        se outra parada abrir nova sessao."""
        limite = time.perf_counter() + JANELA_DRENAGEM_BANNER_S
        while self.ser and epoch == self._serial_epoch and time.perf_counter() < limite:
            try:
                extra = self._ler_linha_nolock(limite)
            except ValueError as exc:
                registrar_terminal("RX", f"Apos banner (descartado): {exc}", "aviso")
                continue
            if not extra:
                break
            registrar_terminal("RX", "Apos banner (descartado): " + extra, "aviso")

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
                tipo, linha = self._receber_linha_classificada_nolock(limite, interromper_se_abortado=interromper_se_abortado)
                if not linha:
                    break
                if tipo == "banner":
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

    def _sondar_sessao_nolock(self, epoch, origem, timeout=None, cancelar_jog=False):
        """Uma rotina para inicio, reset sem ACK incerto e perda de report.

        Nenhum report intermediario publica posicao. $G tem resposta
        identificavel seguida de ok; status intercalado nao e ACK.
        Dois reports parados na recuperacao, um na abertura inicial.
        Nunca reenvia comandos de movimento.
        """
        timeout = PRAZO_RESPOSTA_GRBL_S if timeout is None else timeout
        inicio = origem == "inicio"
        reset = origem == "reset"
        if self._exige_banner_reset or self._comando_pendente is not None:
            return False
        # A recuperacao de telemetria sem reset pode conservar uma origem
        # previamente confirmada. Nenhuma coordenada antiga autoriza movimento.
        referencia_anterior = self.capturar_posicao()
        home_anterior = dict(self.home_xy_estado)
        pode_preservar_home = (
            origem == "status" and not cancelar_jog
            and referencia_anterior.sessao == epoch
            and referencia_anterior.home_xy_referenciado
            and referencia_anterior.wco_home_xy is not None
            and referencia_anterior.ultimo_status_raw.startswith("<Idle|")
        )
        self._serial_sincronizada = False
        self._invalidar_leitura_posicao(estado="RECUPERANDO SERIAL")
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
                elif dados == b"$#\n":
                    self._comando_pendente = "$#"
                n = self.ser.write(dados)
                if n is not None and n != len(dados):
                    raise OSError("Escrita parcial no diagnostico.")
            registrar_terminal("TX", repr(dados) + " (diagnostico)", "cmd")
        def receber(limite):
            verificar()
            tipo, linha = self._receber_linha_classificada_nolock(limite, interromper_se_abortado=True)
            verificar()
            if not linha:
                raise TimeoutError("Sem resposta completa na fase " + fase)
            registrar_terminal("RX", "Diagnostico: " + linha, "info")
            if tipo == "banner":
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
            estado, mp, wp, _ = self._interpretar_report_grbl(linha)
            if mp is None and wp is None:
                raise ValueError("Status sem coordenadas.")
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
                        if self._tipo_linha_grbl(linha) == "informacao" and not linha.startswith(("[GC:", "$")):
                            registrar_terminal("RX", "Informacao durante consulta: " + linha, "info")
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
                        tipo, linha = self._receber_linha_classificada_nolock(fim,interromper_se_abortado=True)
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
        def consultar_offsets():
            """$# somente leitura: retorna WCO XYZ = G54 + G92, ou None se a
            resposta nao trouxer os dois registros validos."""
            nonlocal fase
            fase = "offsets"
            enviar(b"$#\n")
            limite = time.perf_counter()+timeout
            registros = {}
            while True:
                linha = receber(limite)
                if linha.startswith("<") or linha.startswith(("ALARM:","[MSG:")):
                    continue
                m_off = re.fullmatch(r"\[(G5[4-9]|G28|G30|G92|TLO|PRB):([^\]]*)\]", linha)
                if m_off:
                    registros[m_off.group(1)] = m_off.group(2)
                    continue
                if linha == "ok":
                    with self._write_lock:
                        verificar()
                        if self._comando_pendente != "$#":
                            raise RuntimeError("Consulta $# interrompida.")
                        self._comando_pendente = None
                    break
                raise RuntimeError("Resposta $# inesperada: " + linha)
            try:
                g54 = [float(v) for v in registros["G54"].split(",")[:3]]
                g92 = [float(v) for v in registros["G92"].split(",")[:3]]
            except (KeyError, ValueError):
                return None
            if len(g54) < 3 or len(g92) < 3 or not all(math.isfinite(v) for v in g54+g92):
                return None
            return tuple(a+b for a, b in zip(g54, g92))
        try:
            if cancelar_jog:
                enviar(b"\x85")
                registrar_log("Home: leitura perdida; Jog Cancel enviado. Busca interrompida.", "aviso")
            if not inicio:
                # Drenagem limitada, apenas de reports/mensagens. Um ACK
                # inesperado nesta fronteira continua sendo falha de protocolo.
                fim = time.perf_counter()+PRAZO_RESPOSTA_GRBL_S
                silencio = time.perf_counter()+0.25
                while time.perf_counter()<silencio:
                    verificar()
                    if time.perf_counter()>=fim:
                        raise TimeoutError("Sem silencio serial.")
                    tipo, linha = self._receber_linha_classificada_nolock(min(fim,silencio), interromper_se_abortado=True)
                    if not linha:
                        continue
                    registrar_terminal("RX","Diagnostico: descartado " + linha,"aviso")
                    if linha.startswith("Grbl ") and self._registrar_banner_nolock(linha,epoch):
                        # Banner confirma reinicio, nao confirma repouso apos Jog.
                        return not cancelar_jog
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
                    tipo, linha = self._receber_linha_classificada_nolock(fim,interromper_se_abortado=True)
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
                if a[0]!=b[0] or not pares or any(abs(x[k]-y[k])>TOL_RECUPERACAO_SERIAL_MM for x,y in pares for k in (0,1)):
                    raise ValueError("Estado/posicao mudou na recuperacao.")
                amostra = b
            # GRBL real envia WCO so a cada 10 (movimento) ou 30 (parado)
            # reports. Sem WCO no report final, le G54+G92 por $# (resposta
            # identificavel seguida de ok) para confirmar a origem do Home.
            wco_offsets = None
            if (not inicio and pode_preservar_home and amostra[0] == "IDLE"
                    and self._interpretar_report_grbl(ultimo)[3] is None):
                wco_offsets = consultar_offsets()
            with self._write_lock:
                verificar()
                self._nova_sessao_serial_nolock(sincronizada=True)
                self.erro_serial = ""
                # A fronteira de recuperacao nao e necessariamente um reset.
                # Exige WCO do report final ou de $# (G54+G92) desta mesma
                # recuperacao; nao restaura a referencia por coincidencia de Idle.
                _, _, _, wco_novo = self._interpretar_report_grbl(ultimo)
                wco_confirmado = wco_novo if wco_novo is not None else wco_offsets
                preservar_home = (
                    pode_preservar_home and amostra[0] == "IDLE"
                    and not any(p in pinos_ativos(ultimo) for p in "XY")
                    and "G54" in modal.split() and "G21" in modal.split()
                    and wco_confirmado is not None
                    and all(abs(wco_confirmado[i]-referencia_anterior.wco_home_xy[i]) <= TOL_WCO_HOME_MM for i in (0,1))
                )
                if preservar_home:
                    # WCO lido por $# vale como cache desta sessao ate o
                    # proximo report com WCO; sem ele, o report final so
                    # com MPos nao confirmaria a posicao de trabalho.
                    self._atualizar_posicao(home_xy_referenciado=True,
                        wco_home_xy=referencia_anterior.wco_home_xy,
                        **({"wco": tuple(wco_offsets), "wco_valido": True}
                           if wco_novo is None else {"wco_valido": False}))
                else:
                    self.invalidar_home_xy("Comunicacao confirmada; testes manuais sem Home.",estado_grbl=amostra[0])
                if not self._parse_status(ultimo):
                    self._serial_sincronizada = False
                    self._exige_banner_reset = True
                    self.invalidar_home_xy("Report final invalido.")
                    return False
                if preservar_home and self.posicao_trabalho_confirmada():
                    self.home_xy_estado.update(home_anterior)
            registrar_log("GRBL identificado por ? e $G sem banner de partida." if inicio else
                          f"Status recuperado: $G e dois {amostra[0]} estaveis. " +
                          ("Referencia Home preservada." if preservar_home and self.posicao_trabalho_confirmada()
                           else "Home apenas para plotagem e coordenadas absolutas."), "ok")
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
                        self.invalidar_home_xy("Diagnostico sem report; verifique comunicacao.")
                registrar_log(str(exc) + "; consulte novamente com a maquina parada.","aviso")
                return False
            self._falha_protocolo_nolock(str(exc),epoch)
            return False
        except Exception as exc:
            self._falha_protocolo_nolock("Diagnostico serial falhou: " + str(exc),epoch)
            return False

    def _sincronizar_inicio_sem_banner_nolock(self, timeout=None):
        if (not self._inicio_sem_banner_permitido or self._exige_banner_reset
                or self._serial_sincronizada or not self._aguarda_banner or not self.ser
                or operacao_cancelada()):
            return False
        self._inicio_sem_banner_permitido = False
        return self._sondar_sessao_nolock(self._serial_epoch,"inicio",timeout)

    def _garantir_sessao_nolock(self, timeout=None):
        timeout = PRAZO_RESPOSTA_GRBL_S if timeout is None else timeout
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

    def ler_status_grbl(self, timeout=None, prazo_apos_envio=False, *, prazo_absoluto=None):
        if not self.ser:
            self._invalidar_leitura_posicao()
            return ""
        with self.lock:
            return self._ler_status_nolock(timeout, prazo_apos_envio=prazo_apos_envio, prazo_absoluto=prazo_absoluto)

    def _consultar_status_nolock(self, limite, epoch):
        """Um unico limitador para todos os '?' normais (inclusive Home)."""
        if self._ultimo_envio_status is not None:
            espera = STATUS_INTERVALO_MIN_S - (time.perf_counter()-self._ultimo_envio_status)
            if espera > 0:
                if time.perf_counter()+espera >= limite:
                    return False
                # Nao espera segurando o lock de escrita; parada continua prioritária.
                time.sleep(espera)
        return self._enviar_status_nolock(limite, epoch)

    def _enviar_status_nolock(self, limite, epoch, *, durante_ack=False):
        """Escreve um unico '?' sem sobrepor consulta ou transacao de linha."""
        with self._write_lock:
            comando = self._comando_pendente
            if (epoch != self._serial_epoch or not self._serial_sincronizada
                    or operacao_cancelada() or _paradas_em_curso or self._status_pendente
                    or (durante_ack and not (comando and comando.upper().startswith("$J=")))
                    or (not durante_ack and comando is not None)
                    or time.perf_counter() >= limite):
                return False
            self._status_pendente = True
            self._ultimo_envio_status = time.perf_counter()
            self._status_seq += 1
            n = self.ser.write(b"?")
            if n is not None and n != 1:
                raise OSError("Escrita parcial de consulta '?'")
        return True

    @staticmethod
    def _tipo_linha_grbl(linha):
        """Classificacao unica, sem confundir telemetria com ACK de linha."""
        if linha.startswith("Grbl "):
            return "banner"
        if linha.startswith("ALARM:"):
            return "alarme"
        if linha.startswith("<") and linha.endswith(">"):
            return "status"
        if linha == "ok":
            return "ack"
        if linha.startswith("error:"):
            return "erro"
        return "informacao"

    def _receber_status_nolock(self, limite, epoch, publicar, diagnostico_parado=False):
        """Report atrasado e drenado sem publicar coordenadas."""
        while sistema_ativo.is_set() and time.perf_counter() < limite:
            if epoch != self._serial_epoch:
                return ""
            tipo, linha = self._receber_linha_classificada_nolock(limite)
            if not linha:
                break
            if tipo == "banner":
                self._registrar_banner_nolock(linha, epoch)
                return "<Alarm:Reset>"
            if epoch != self._serial_epoch:
                return ""
            if tipo == "alarme":
                self.invalidar_home_xy(f"GRBL informou {linha}", estado_grbl="ALARM")
                registrar_terminal("RX", explicar_alarme(linha), "erro")
                return linha
            if tipo == "ack" and self._comando_pendente is None:
                # Nao confirma nenhum comando: ACK extra em uma consulta de
                # status sincronizada pode ser registrado e descartado.
                registrar_terminal("RX", "ACK sem comando pendente descartado: " + linha, "aviso")
                continue
            if tipo in ("ack", "erro"):
                self._falha_protocolo_nolock("Resposta de comando sem transacao pendente: " + linha, epoch)
                return ""
            if tipo == "status":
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

    def _ler_status_nolock(self, timeout=None, diagnostico_parado=False,
                            prazo_apos_envio=False, prazo_absoluto=None, prazo_pendente_s=None):
        timeout = PRAZO_RESPOSTA_GRBL_S if timeout is None else timeout
        # O ultimo report nao desaparece ao iniciar outra consulta.
        # Falha efetiva invalida a leitura para execucao; a ultima WPos
        # conhecida permanece armazenada separadamente.
        # Converte o prazo monotonic uma vez; nao soma cadencia ao limite global.
        teto = (math.inf if prazo_absoluto is None else
                time.perf_counter()+max(0.0,prazo_absoluto-time.monotonic()))
        limite = min(teto, time.perf_counter() + timeout)
        if time.perf_counter() >= limite:
            return ""
        if not self._serial_sincronizada:
            if prazo_absoluto is not None:
                return ""
            if not self._garantir_sessao_nolock(max(0.0, limite-time.perf_counter())):
                return ""
            limite = min(teto, time.perf_counter() + timeout)
        epoch = self._serial_epoch
        # Somente consulta nova: a cadencia nao desconta o prazo de resposta.
        # Nunca amplia a espera de um report pendente em movimento.
        prazo_novo = prazo_apos_envio and not self._status_pendente
        try:
            if self._status_pendente:
                # Em diagnostico parado, um report pendente pode estar apenas
                # atrasado. Aproveita o prazo completo antes de sondar $G,
                # exceto quando o chamador limita essa espera (terminal '?').
                prazo_anterior = (limite if prazo_pendente_s is None
                                  else min(limite, time.perf_counter()+prazo_pendente_s))
                anterior = self._receber_status_nolock(prazo_anterior, epoch, publicar=False, diagnostico_parado=diagnostico_parado)
                if not anterior or (anterior.startswith(("ALARM", "<Alarm")) and
                        not (diagnostico_parado and anterior.startswith("<Alarm|"))):
                    return self._status_sem_resposta_nolock(epoch, anterior)
            if diagnostico_parado:
                # A espera da resposta anterior e a cadencia nao consomem
                # o prazo de resposta da nova consulta.
                limite = min(teto, time.perf_counter()+timeout+STATUS_INTERVALO_MIN_S)
            if prazo_novo and not diagnostico_parado:
                limite = min(teto, time.perf_counter()+timeout+STATUS_INTERVALO_MIN_S)
            if not self._consultar_status_nolock(limite, epoch):
                return ""
            if diagnostico_parado or prazo_novo:
                limite = min(teto, time.perf_counter()+timeout)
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

    def recuperar_status_movimento_xy(self, epoch, prazo=None):
        """Recupera uma consulta perdida apos ACK sem repetir movimento.
        Reports nao tem ID: drena eventual resposta atrasada e confirma
        com nova amostra. Nao usado na busca de chaves do Home.
        prazo (monotonic) limita toda a recuperacao ao que resta do
        movimento, com no minimo 1 s para confirmar uma chegada; sem ele,
        cada leitura podia esperar 60 s (ate ~180 s alem do prazo).
        """
        fim = None if prazo is None else max(prazo, time.monotonic()+2*JANELA_TENTATIVA_STATUS_XY_S)
        def ler():
            return self._ler_status_nolock(TIMEOUT_STATUS_XY_MOV_S, prazo_apos_envio=True, prazo_absoluto=fim)
        def valido():
            return (self.ser and self._serial_sincronizada
                    and self._serial_epoch == epoch and not operacao_cancelada()
                    and not _paradas_em_curso and not _job_pausado
                    and self._comando_pendente is None)
        def evento(st):
            return st.startswith(("ALARM:", "<Alarm", "<Door", "<Sleep")) or any(p in pinos_ativos(st) for p in "XY")
        with self.lock:
            if not valido():
                return ""
            try:
                if self._status_pendente:
                    antigo = self._receber_status_nolock(
                        time.perf_counter()+JANELA_STATUS_ATRASADO_S, epoch, publicar=False)
                    if evento(antigo):
                        return antigo
                    if not valido():
                        return ""
                    if self._status_pendente:
                        # Nao descarta bytes parciais nem sobrepoe um report incompleto.
                        if self._rx_buffer:
                            return ler()
                        with self._write_lock:
                            if not valido():
                                return ""
                            self._status_pendente = False
                registrar_log("XY: recuperando telemetria sem repetir movimento.", "aviso")
                st = ler()
                if not st or evento(st) or not valido():
                    return st
                # Um report antigo pode chegar apos renovar '?'. Solicita
                # outra amostra antes de liberar a confirmacao do monitor.
                return ler()
            except Exception as exc:
                self._falha_protocolo_nolock("Falha recuperando telemetria XY: " + str(exc), epoch)
                return ""

    def renovar_consulta_status_home(self, epoch, prazo):
        """Entrada para Home, que ainda nao possui a trava serial."""
        with self.lock:
            return self._renovar_consulta_status_nolock(epoch, prazo)

    def _renovar_consulta_status_nolock(self, epoch, prazo, *, permitir_pausa=False):
        """Chamador ja possui self.lock; nunca tenta adquiri-la novamente.
        Preserva fragmentos e entrega contatos/estados inseguros.
        """
        try:
            def valido():
                return (self.ser and self._serial_sincronizada
                        and epoch == self._serial_epoch and not operacao_cancelada()
                        and (permitir_pausa or not _job_pausado) and not _paradas_em_curso
                        and self._comando_pendente is None and time.monotonic() < prazo)
            if not valido() or not self._status_pendente:
                return ""
            limite = time.perf_counter()+min(JANELA_STATUS_ATRASADO_S,
                                            max(0.0,prazo-time.monotonic()))
            antigo = self._receber_status_nolock(limite, epoch, publicar=True)
            if antigo.startswith(("ALARM:", "<Alarm", "<Door", "<Sleep")) or any(p in pinos_ativos(antigo) for p in "XY"):
                return antigo
            # Report atrasado sem contato nao basta para autorizar novo
            # trecho. O proximo ciclo solicita uma amostra atual.
            if self._status_pendente and not self._rx_buffer:
                with self._write_lock:
                    if valido():
                        self._status_pendente = False
            return ""
        except Exception as exc:
            self._falha_protocolo_nolock("Falha recuperando status Home/Z: " + str(exc), epoch)
            return ""

    def consultar_status_xy_job(self, timeout=None, *, epoch=None):
        """Uma espera total, varias janelas de telemetria; nunca repete G1.
        O chamador ainda valida Home, envelope, destino e pausa.
        """
        timeout = TIMEOUT_STATUS_XY_MOV_S if timeout is None else timeout
        prazo = time.monotonic()+timeout
        with self.lock:
            return self._consultar_status_xy_nolock(prazo, epoch=epoch)

    def _consultar_status_xy_nolock(self, prazo, *, epoch=None):
        """Chamador possui self.lock. Recupera telemetria sem reenviar linhas."""
        epoch = self._serial_epoch if epoch is None else epoch
        recuperando = self._status_pendente
        idle_confirmado = False
        avisou = False
        while time.monotonic() < prazo:
            if (not self.ser or not self._serial_sincronizada
                    or epoch != self._serial_epoch or operacao_cancelada()
                    or _paradas_em_curso or self._comando_pendente is not None):
                return ""
            if self._status_pendente:
                recuperando = True
                antigo = self._renovar_consulta_status_nolock(epoch,prazo,permitir_pausa=True)
                if antigo.startswith(("ALARM:", "<Alarm", "<Door", "<Sleep")) or any(p in pinos_ativos(antigo) for p in "XY"):
                    return antigo
            janela = min(JANELA_TENTATIVA_STATUS_XY_S, prazo-time.monotonic())
            if janela <= 0:
                break
            status = self._ler_status_nolock(janela, prazo_apos_envio=True,
                                            prazo_absoluto=prazo)
            if epoch != self._serial_epoch or not self._serial_sincronizada or operacao_cancelada():
                return ""
            if status.startswith(("ALARM:", "<Alarm", "<Door", "<Sleep")) or any(p in pinos_ativos(status) for p in "XY"):
                return status
            leitura = self.capturar_posicao()
            if (status and leitura.ultimo_status_raw == status and leitura.sessao == epoch
                    and leitura.recente() and (leitura.mpos_valido or leitura.wpos_valido)
                    and not self._status_pendente):
                # Uma resposta antiga pode chegar apos renovar '?'. Idle
                # recuperado requer segunda amostra antes de liberar XY/Z.
                if leitura.estado != "IDLE" or not recuperando or idle_confirmado:
                    return status
                idle_confirmado = True
                continue
            recuperando = True
            idle_confirmado = False
            if not avisou:
                registrar_log("GRBL: recuperando telemetria sem repetir comando.", "aviso")
                avisou = True
            abortar_job_evento.wait(min(0.05,max(0.0,prazo-time.monotonic())))
        return ""

    def _status_sem_resposta_nolock(self, epoch, resposta=""):
        if epoch == self._serial_epoch and self._serial_sincronizada:
            self._faltas_status += 1
            # Contador exclusivamente diagnostico. Perder reports nao prova
            # reset, ACK incerto ou perda da referencia geometrica.
            # A leitura continua invalida ate receber report novo.
            self._invalidar_leitura_posicao()
            registrar_log(
                f"Status ?#{self._status_seq} sem leitura atualizada "
                f"(espera {self._faltas_status}; pendente={self._status_pendente}; "
                f"buffer={len(self._rx_buffer)} bytes; "
                f"tempo desde envio de ?={time.perf_counter()-self._ultimo_envio_status:.3f}s). "
                f"Ultimo: {self.capturar_posicao().ultimo_status_raw or 'nenhum'}"
                if self._ultimo_envio_status is not None else
                f"Status sem resposta atualizada; nenhum '?' enviado nesta sessao. Ultimo: {self.capturar_posicao().ultimo_status_raw or 'nenhum'}",
                "aviso")
            # Sem limite artificial de contagem; o chamador usa o prazo
            # da operacao e confirma o estado antes de emitir novo movimento.
        return resposta

    def _pode_recuperar_status_parado(self, pre_home=False):
        # pre_home so e usado antes do primeiro comando de movimento da busca.
        contexto = (_tipo_operacao == "home" or _tipo_operacao is None) if pre_home else (
            _tipo_operacao in (None, "manual", "manual_xy") and not self.home_xy_estado.get("ativo"))
        return (_tipo_operacao != "job" and not _paradas_em_curso
                and contexto and self.capturar_posicao().ultimo_status_raw.startswith(("<Idle", "<Alarm")))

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

    def _status_parado_nolock(self, pre_home=False, prazo_pendente_s=None):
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
                   if pre_home and self.capturar_posicao().ultimo_status_raw.startswith("<Idle|")
                   and not self._status_pendente and self._comando_pendente is None
                   else TIMEOUT_STATUS_PARADO_S)
        st = self._ler_status_nolock(timeout, diagnostico_parado=True, prazo_pendente_s=prazo_pendente_s)
        if st and not self._status_pendente and not st.startswith("<Alarm:"):
            return st
        if (self._serial_sincronizada and self._status_pendente
                and self._pode_recuperar_status_parado(pre_home=pre_home)):
            if self._recuperar_status_parado_nolock(self._serial_epoch, pre_home=pre_home):
                return self.capturar_posicao().ultimo_status_raw
        return ""

    def status_pre_home(self, prazo=None):
        """Antes de cada busca: recupera '?' em janelas curtas, sem mover.
        O prazo de 60 s e total, nao uma espera por tentativa.
        """
        prazo = min(prazo if prazo is not None else math.inf,
                    time.monotonic()+TIMEOUT_STATUS_HOME_IDLE_S)
        with self.lock:
            if not self.ser or operacao_cancelada():
                return ""
            if not self._serial_sincronizada:
                if not self._garantir_sessao_nolock(max(0.0,prazo-time.monotonic())):
                    return ""
            epoch = self._serial_epoch
            recuperando = self._status_pendente
            idle_confirmado = False
            while time.monotonic() < prazo:
                if (operacao_cancelada() or _job_pausado or _paradas_em_curso
                        or epoch != self._serial_epoch or not self._serial_sincronizada
                        or self._comando_pendente is not None):
                    return ""
                if self._status_pendente:
                    recuperando = True
                    antigo = self._renovar_consulta_status_nolock(epoch,prazo)
                    if antigo.startswith(("ALARM:", "<Alarm", "<Door", "<Sleep")):
                        return antigo
                timeout = min(JANELA_TENTATIVA_STATUS_HOME_S, prazo-time.monotonic())
                if timeout <= 0:
                    break
                status = self._ler_status_nolock(timeout, diagnostico_parado=True,
                                                prazo_absoluto=prazo)
                if epoch != self._serial_epoch or not self._serial_sincronizada or operacao_cancelada():
                    return ""
                if status.startswith(("ALARM:", "<Alarm", "<Door", "<Sleep")):
                    return status
                leitura = self.capturar_posicao()
                if (status and leitura.ultimo_status_raw == status and leitura.recente()
                        and leitura.mpos_valido and not self._status_pendente):
                    if leitura.estado != "IDLE" or not recuperando or idle_confirmado:
                        return status
                    idle_confirmado = True
                    continue
                recuperando = True
                idle_confirmado = False
                abortar_job_evento.wait(min(0.05,max(0.0,prazo-time.monotonic())))
        return ""

    def consultar_status_diagnostico(self):
        """Consulta explicita do terminal. Nunca revalida Home por report bruto."""
        if not self.ser:
            return False, "Porta GRBL desconectada."
        with self.lock:
            if _tipo_operacao not in (None,"manual") or _paradas_em_curso or not sistema_ativo.is_set():
                return False, "Diagnostico indisponivel durante movimento/parada."
            abortado = abortar_job_evento.is_set()
            # Depois do abortamento, apenas leitura realtime bruta. Nao limpa
            # o evento, nao inicia sondagem $G e nao publica posicao utilizavel.
            if not abortado and (self._serial_sincronizada or self._aguarda_banner):
                # Report deixado pendente pelo painel: espera no maximo 250 ms
                # por ele e segue para a recuperacao parada ($G + reports),
                # sem segurar a porta por 60 s.
                st = self._status_parado_nolock(prazo_pendente_s=JANELA_STATUS_ATRASADO_S)
                if st:
                    return True, st
            if self._serial_sincronizada and not abortado:
                return False, "Sem status confirmado: " + (self.erro_serial or "consulta pendente; aguarde ou reinicie GRBL.")
            # Se houver ACK incerto, nao envia comandos com LF. '?' e byte
            # realtime, nao movimenta e nao completa uma linha anterior.
            epoch = self._serial_epoch
            geracao = _geracao_operacao
            banner_recebido = False
            try:
                if self._ultimo_envio_status is not None:
                    time.sleep(max(0.0, STATUS_INTERVALO_MIN_S-(time.perf_counter()-self._ultimo_envio_status)))
                with self._write_lock:
                    if (epoch != self._serial_epoch or geracao != _geracao_operacao
                            or _paradas_em_curso or not sistema_ativo.is_set()
                            or (not abortado and operacao_cancelada()) or _tipo_operacao not in (None,"manual")):
                        return False, "Diagnostico cancelado."
                    # Nao sobrepor uma consulta ja pendente. Report bruto nao
                    # confirma repouso nem libera a referencia.
                    if not self._status_pendente:
                        self._ultimo_envio_status = time.perf_counter()
                        self._status_seq += 1
                        self._status_pendente = True
                        n = self.ser.write(b"?")
                        if n is not None and n != 1:
                            raise OSError("Escrita parcial de consulta '?'")
                limite = time.perf_counter()+PRAZO_RESPOSTA_GRBL_S
                while (epoch == self._serial_epoch and sistema_ativo.is_set() and not _paradas_em_curso
                       and (abortado or not operacao_cancelada())):
                    tipo, linha = self._receber_linha_classificada_nolock(limite, interromper_se_abortado=not abortado)
                    if epoch != self._serial_epoch or geracao != _geracao_operacao or _paradas_em_curso:
                        return False, "Diagnostico cancelado."
                    if not linha:
                        break
                    registrar_terminal("RX", "Diagnostico bruto: " + linha, "info")
                    if tipo == "banner" and self._aguarda_banner:
                        if not self._registrar_banner_nolock(linha,epoch):
                            return False, "Banner nao confirmado."
                        # A consulta enviada antes do banner ainda pode responder.
                        # Drena sem publicar e conserva pendencia se faltar report.
                        with self._write_lock:
                            if self._serial_epoch != epoch+1 or _paradas_em_curso:
                                return False, "Diagnostico cancelado."
                            epoch = self._serial_epoch
                            self._status_pendente = True
                        banner_recebido = True
                        continue
                    if tipo == "status":
                        with self._write_lock:
                            if epoch != self._serial_epoch or geracao != _geracao_operacao or _paradas_em_curso:
                                return False, "Diagnostico cancelado."
                            self._status_pendente = False
                            self._invalidar_leitura_posicao()
                        sufixo = ("abortamento mantido; nao autoriza movimento. Home apenas para plotagem."
                                   if abortado else "serial nao sincronizada; nao autoriza movimento. Reinicie GRBL.")
                        return True, linha + " [diagnostico bruto; " + sufixo + "]"
                if banner_recebido:
                    return True, "Banner recebido; status ainda pendente. Home apenas para plotagem."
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
                # O painel nao deve monopolizar o lock serial por 60 s.
                # Se nao receber resposta, entrega a consulta pendente ao
                # preflight da proxima operacao, sem cancelar movimento.
                self._ler_status_nolock(JANELA_TENTATIVA_STATUS_HOME_S, diagnostico_parado=True)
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

    def _invalidar_leitura_posicao(self, descartar_wco=False, estado=None):
        campos = dict(status_valido=False, mpos_valido=False, wpos_valido=False,
                      pinos_pn="")
        if descartar_wco:
            campos.update(wco_valido=False, wco_home_xy=None,
                          home_xy_referenciado=False, wco=(0.0,0.0,0.0))
        if estado is not None:
            campos["estado"] = estado
        return self._atualizar_posicao(**campos)

    def posicao_trabalho_confirmada(self, leitura=None):
        atual = self.capturar_posicao()
        leitura = atual if leitura is None else leitura
        return (leitura is atual and self._serial_sincronizada
                and not self._status_pendente and self._comando_pendente is None
                and leitura.sessao == self._serial_epoch and leitura.trabalho_confirmado())

    def _leitura_home_valida(self, leitura, status, mpos_home):
        """Valida G54 sem enviar comandos nem publicar nova posicao."""
        return (leitura.ultimo_status_raw == status
                and leitura.sessao == self._serial_epoch and self._serial_sincronizada
                and leitura.recente() and leitura.wco_valido
                and leitura.mpos_valido and leitura.wpos_valido
                and leitura.estado == "IDLE" and not any(p in leitura.pinos_pn for p in "XY")
                and all(abs(leitura.mpos[i]-mpos_home[i]) <= HOME_TOL_G54_MM for i in (0,1))
                and all(abs(leitura.wco[i]-mpos_home[i]) <= HOME_TOL_G54_MM for i in (0,1))
                and all(abs(v) <= HOME_TOL_G54_MM for v in leitura.wpos[:2]))

    def _confirmar_home_posicao(self, leitura, status, mpos_home):
        """Revalida a mesma leitura sob lock antes de confirmar G54."""
        with self._estado_lock:
            if (leitura is not self._posicao or operacao_cancelada()
                    or not self._leitura_home_valida(leitura, status, mpos_home)):
                return False
            self._atualizar_posicao(home_xy_referenciado=True, wco_home_xy=leitura.wco[:2],
                                    ultima_wpos_conhecida=leitura.wpos,
                                    ultima_wpos_ts=leitura.ultimo_status_ts,
                                    ultima_wpos_sessao=leitura.sessao)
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

    def _interpretar_report_grbl(self, linha):
        """Interpreta um report sem consultar USB, cache ou estado do controlador."""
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
            if wc is not None and any(abs(a-b)>TOL_COERENCIA_REPORT_MM for a,b in zip(derivado,wc)):
                raise ValueError("MPos/WPos/WCO incoerentes")
            wc = derivado
        return estado, mp, wp, wc

    def _parse_status(self, linha):
        """Calcula localmente; publica uma unica vez ao terminar o report."""
        with self._estado_lock:
            anterior = self._posicao
            try:
                estado, mp, wp, wc = self._interpretar_report_grbl(linha)
                # WCO periodico so pode vir da mesma sessao.
                cache = anterior.wco if anterior.wco_valido and anterior.sessao == self._serial_epoch else None
                wco = wc if wc is not None else cache
                home = anterior.home_xy_referenciado and anterior.sessao == self._serial_epoch
                wco_home = anterior.wco_home_xy if home else None
                motivo = None
                if estado in ("ALARM", "SLEEP"):
                    motivo = f"GRBL informou {linha[1:-1].split('|',1)[0]}"
                elif home and (wco_home is None or (wc is not None and any(abs(wc[i]-wco_home[i])>TOL_WCO_HOME_MM for i in (0,1)))):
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
                ts = time.monotonic()
                historico = {}
                if home and wp is not None and wco is not None:
                    historico = dict(ultima_wpos_conhecida=logico,
                                     ultima_wpos_ts=ts, ultima_wpos_sessao=self._serial_epoch)
                self._atualizar_posicao(
                    estado=estado, ultimo_status_raw=linha, pinos_pn=pinos_ativos(linha),
                    mpos=mp if mp is not None else (0.0,0.0,0.0),
                    wpos=logico, wco=wco if wco is not None else (0.0,0.0,0.0),
                    mpos_valido=mp is not None, wpos_valido=wp is not None,
                    wco_valido=wco is not None, status_valido=True,
                    ultimo_status_ts=ts, home_xy_referenciado=home,
                    wco_home_xy=wco_home, **historico)
            except (ValueError, OverflowError):
                self._invalidar_leitura_posicao()
                return False
            return True

    def preparar_grbl(self):
        """Nunca desbloqueia alarmes, ativa modo Check ou simula movimento silenciosamente."""
        if not self.ser or (self.conexao_real == self.modo_simulacao) or (SIMULADO and self.conexao_real):
            registrar_log("Conexao GRBL ausente ou estados fisico/simulado inconsistentes.", "erro")
            return ""

        def validar_status(etapa):
            status = ler_status_com_retentativa(self)
            pronto, motivo = avaliar_status_para_mover(status)
            if pronto:
                return status
            registrar_log(f"GRBL nao esta pronto {etapa}: {motivo}", "erro")
            if "fim de curso" in motivo:
                registrar_log(DICA_FIM_DE_CURSO, "aviso")
            return ""

        if not validar_status("antes da preparacao"):
            return ""
        if self._modais_xy_epoch == self._serial_epoch and self._serial_sincronizada:
            return self.capturar_posicao().ultimo_status_raw
        ok, msg = self.enviar_comando(MODAIS_GRBL_XY, logar=False)
        if not ok:
            registrar_log(f"GRBL recusou {MODAIS_GRBL_XY}: {msg}", "erro")
            return ""
        return validar_status("apos preparacao")

    def _cancelar_jog_home(self, descricao):
        """Cancela somente $J do Home; nao substitui a parada geral."""
        if not self.ser:
            return False
        try:
            with self._write_lock:
                # Jog Cancel permanece permitido em falha serial.
                if operacao_cancelada():
                    return False
                enviados = self.ser.write(b"\x85")
                if enviados is not None and enviados != 1:
                    raise OSError("Escrita parcial realtime")
            registrar_log(descricao, "info")
            registrar_terminal("RT", descricao, "info")
            return True
        except Exception:
            return False

    def controlar_pausa(self, pausar):
        global _job_pausado
        with _job_lock:
            tipo = _tipo_operacao
            geracao = _geracao_operacao
        if pausar and tipo == "home":
            ok = self.parar_grbl()
            return ok, "Home interrompido; refaca Home." if ok else "Falha na parada; use E-stop fisico."
        if tipo in ("manual", "manual_xy") and self._jog_limitado_ativo:
            # Jog manual ou diagnostico ($J). GRBL nao pausa um $J: '!' cancela
            # o Jog no firmware real e, antes do envio, deixaria o GRBL parado
            # em Hold sem operacao para retomar. 0x85 desacelera e cancela sem
            # reset, preservando posicao; antes do envio, o $J e recusado.
            if not pausar:
                return False, "Jog nao tem retomada: Pausar cancela o jog. Envie um novo jog."
            try:
                with self._write_lock:
                    with _job_lock:
                        if (operacao_cancelada() or _paradas_em_curso or _geracao_operacao != geracao
                                or not self._jog_limitado_ativo):
                            return False, "Jog ja encerrado."
                    if not self.ser:
                        raise RuntimeError("GRBL desconectado")
                    self._jog_cancelado = True
                    enviados = self.ser.write(b"\x85")
                    if enviados is not None and enviados != 1:
                        raise RuntimeError("Escrita parcial")
                registrar_terminal("RT", "Jog Cancel (0x85) enviado.", "info")
                return True, "Jog cancelado (0x85), sem reset."
            except Exception as exc:
                self.parar_grbl()
                return False, f"Falha ao cancelar Jog: {exc}; confira parada fisica."
        if not pausar and tipo in ("job", "manual_xy"):
            leitura = self.capturar_posicao()
            if leitura.recente(max_idade=1.0) and leitura.ultimo_status_raw.startswith("<Hold:1"):
                # GRBL descarta '~' enquanto ainda desacelera (Hold:1).
                return False, "A maquina ainda esta desacelerando (Hold:1); aguarde parar e clique Retomar novamente."
        if tipo not in ("job", "manual_xy"):
            return False, "Nenhum movimento XY ou job ativo para pausar/retomar."
        def operacao_interrompida():
            # Chamado somente sob _job_lock, antes e depois da escrita.
            return (operacao_cancelada() or _paradas_em_curso
                    or _geracao_operacao != geracao or _tipo_operacao != tipo)

        try:
            with self._write_lock:
                with _job_lock:
                    if operacao_interrompida():
                        return False, "Operacao interrompida; retomada bloqueada."
                    if not pausar and not _job_pausado:
                        return False, "Operacao nao esta pausada."
                    if pausar and tipo == "job" and _job_progresso.get("concluido"):
                        return False, "Plotagem ja concluida; nada a pausar."
                    if pausar and tipo == "manual_xy" and not self._movimento_xy_ativo:
                        # Sem G1 em andamento, '!' deixaria o GRBL em Hold sem
                        # operacao para retomar (mesma trava de _encerrar_movimento_xy).
                        return False, "Nenhum movimento XY em andamento para pausar."
                    if pausar and _job_pausado:
                        return True, "Pausa ja solicitada."
                    if self._pausa_xy.geracao != geracao:
                        self._pausa_xy = EstadoPausaXY(geracao=geracao)
                    if pausar:
                        self._pausa_xy = self._pausa_xy.iniciar(time.monotonic())
                        _job_pausado = True
                if not self.ser:
                    raise RuntimeError("GRBL desconectado")
                dado = b"!" if pausar else b"~"
                enviados = self.ser.write(dado)
                if enviados is not None and enviados != len(dado):
                    raise RuntimeError("Escrita parcial")
                with _job_lock:
                    if operacao_interrompida():
                        return False, "Operacao interrompida durante a solicitacao."
                    if not pausar:
                        self._pausa_xy = self._pausa_xy.retomar(time.monotonic())
                        _job_pausado = False
            msg = "Feed Hold (!) enviado." if pausar else "Cycle Start (~) enviado."
            registrar_terminal("RT", msg, "info")
            return True, msg
        except Exception as exc:
            self.parar_grbl()
            return False, f"Falha de pausa/retomada: {exc}; confira parada fisica."

    def _tempo_frenagem_s(self, leitura):
        """Tempo para desacelerar ate parar: v/a com margem, limitado a
        ESPERA_FRENAGEM_MAX_S. Usa o F do ultimo report e min($120,$121);
        sem aceleracao conhecida, espera o maximo."""
        raw = leitura.ultimo_status_raw or ""
        parado = leitura.estado in ("IDLE", "ALARM", "SLEEP", "DOOR", "CHECK") or raw.startswith("<Hold:0")
        if leitura.recente() and parado and self._comando_pendente is None:
            return 0.0
        m_feed = re.search(r"\|FS?:([0-9.]+)", raw)
        feed = float(m_feed.group(1)) if m_feed and leitura.recente() else 0.0
        if not math.isfinite(feed) or feed <= 0:
            feed = max(FEED_RATE, HOME_AUTO_FEED)
        try:
            acel = min(float(self.config_eeprom[k]) for k in ("$120", "$121"))
        except (KeyError, TypeError, ValueError):
            return ESPERA_FRENAGEM_MAX_S
        if not math.isfinite(acel) or acel <= 0:
            return ESPERA_FRENAGEM_MAX_S
        return min(ESPERA_FRENAGEM_MAX_S, (feed/60.0)/acel*1.25 + 0.1)

    def _frear_antes_do_reset(self):
        """Envia '!' e aguarda a desaceleracao estimada, sem o lock de
        leitura. Um segundo Abortar durante a frenagem espera esta terminar
        (o reset do primeiro cobre os dois); nao ha frenagem se um reset ja
        foi escrito e aguarda banner.
        Retorna None (nenhum '!' enviado aqui), "enviado" ou o texto da falha
        de escrita do '!'; parar_grbl so repete o '!' quando retorna None."""
        leitura = self.capturar_posicao()
        with self._write_lock:
            if self._frenagem_em_curso:
                aguardar_outra = True
            else:
                aguardar_outra = False
                reset_pendente = (self._aguarda_banner and self._ultimo_reset_ts is not None
                                  and time.perf_counter()-self._ultimo_reset_ts < JANELA_RESET_DUPLICADO_S)
                espera = 0.0 if (reset_pendente or not self.ser) else self._tempo_frenagem_s(leitura)
                if espera <= 0:
                    return None
                try:
                    enviados = self.ser.write(b"!")
                    if enviados is not None and enviados != 1:
                        return "escrita parcial"
                except Exception as exc:
                    return str(exc) or "falha ao enviar Feed Hold"
                self._frenagem_em_curso = True
                self._frenagem_concluida.clear()
        if aguardar_outra:
            self._frenagem_concluida.wait(ESPERA_FRENAGEM_MAX_S + 0.5)
            return None
        registrar_terminal("RT", f"Abortar: Feed Hold (!) e espera de {espera:.2f} s para desacelerar antes do Ctrl+X.", "aviso")
        try:
            time.sleep(espera)
        finally:
            with self._write_lock:
                self._frenagem_em_curso = False
                self._frenagem_concluida.set()
        return "enviado"

    def parar_grbl(self):
        """Sinaliza cancelamento antes da escrita, sem esperar lock de leitura.

        Um comando ja em escrita termina antes de Hold/Reset. Nao confirma
        parada mecanica nem interrompe o Arduino de reset independente.
        """
        iniciar_solicitacao_parada()
        try:
            # Frenagem antes do reset: '!' desacelera e so depois Ctrl+X.
            # Evita parada seca, perda de passos e ALARM:3.
            hold = self._frear_antes_do_reset()
            self.invalidar_home_xy("Abortar/Reset GRBL por comando em tempo real")
            falhas = [] if hold in (None, "enviado") else [hold]
            # '!' ja tentado na frenagem (com ou sem sucesso): so falta o reset.
            dados_parada = (b"!", b"\x18") if hold is None else (b"\x18",)
            with self._write_lock:
                # Diferencia reset apos report perdido de reset com ACK
                # de linha incerto. Neste ultimo caso banner continua obrigatorio.
                incerto = self._exige_banner_reset or self._comando_pendente is not None
                # Segundo Abortar (clique duplo) antes do banner do primeiro:
                # o reset ja foi escrito; outro Ctrl+X geraria um banner extra
                # e desalinharia os ACKs dos comandos seguintes.
                reset_recente = (self._aguarda_banner and self._ultimo_reset_ts is not None
                                 and time.perf_counter()-self._ultimo_reset_ts < JANELA_RESET_DUPLICADO_S)
                sem_banner_anterior = self._reset_sem_banner_permitido
                self._nova_sessao_serial_nolock(sincronizada=False, exige_banner=incerto)
                self.erro_serial = "Parada solicitada; aguardando novo banner GRBL."
                self.invalidar_home_xy("Abortar/Reset GRBL: nova sessao serial")
                porta = self.ser
                if porta is None:
                    falhas.append("GRBL desconectado")
                elif reset_recente:
                    try:
                        enviados = porta.write(b"!")
                        if enviados is not None and enviados != 1:
                            falhas.append("escrita parcial")
                    except Exception as exc:
                        falhas.append(str(exc))
                    # Continua aguardando o banner do reset ja enviado.
                    self._aguarda_banner = True
                    self._reset_sem_banner_permitido = sem_banner_anterior and not incerto
                    registrar_terminal("RT", "Abortar repetido: reset anterior ainda sem banner; Ctrl+X nao reenviado.", "aviso")
                else:
                    for dado in dados_parada:
                        try:
                            enviados = porta.write(dado)
                            if enviados is not None and enviados != len(dado):
                                falhas.append("escrita parcial")
                            elif dado == b"\x18":
                                self._aguarda_banner = True
                                self._reset_sem_banner_permitido = not incerto
                                self._ultimo_reset_ts = time.perf_counter()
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

    def enviar_comando(self, comando, timeout=None, logar=True, *, leitura_xy=None, home_epoch=None, leitura_home=None, contato_home=None, jog_manual=False):
        def falha(msg, tipo=ComandoXYFalhaProtocolo):
            return False, tipo(msg) if leitura_xy is not None or jog_manual else msg

        if not self.ser:
            return falha("Desconectado")
        cmd_limpo = comando.strip()
        if not cmd_limpo:
            return True, ""
        cmd_upper = cmd_limpo.upper()
        if cmd_upper == "$H":
            return falha("Homing $H exige eixo Z nesse firmware. Use Home XY por chaves no SmartV46.", ComandoXYNaoEnviado)
        # Todas as entradas GRBL (inclusive terminal e jog) obedecem a separacao do Z GPIO.
        if re.search(r"Z\s*[+-]?(?:\d|\.)", cmd_upper):
            return falha("GRBL bloqueou coordenada cartesiana Z; use comandos discretos Z1..Z8.", ComandoXYNaoEnviado)

        consulta_somente_leitura = cmd_upper in CONSULTAS_GRBL_LEITURA
        consulta_eeprom = cmd_upper == "$$"
        ajuste_grbl = RE_AJUSTE_GRBL.fullmatch(cmd_limpo)
        if ajuste_grbl:
            codigo = ajuste_grbl[1].lstrip("0") or "0"
            valor = ajuste_grbl[2]
            if not re.fullmatch(r"-?\d+(?:\.\d+)?", valor) or not math.isfinite(float(valor)):
                return falha("Parametro GRBL deve ter valor numerico finito.", ComandoXYNaoEnviado)
            if codigo in PARAMETROS_CALIBRACAO_GRBL and float(valor) <= 0:
                return falha("Parametro de calibracao deve ser positivo e finito.", ComandoXYNaoEnviado)
        prazo_padrao = timeout is None
        timeout = TIMEOUT_OK_GRBL if prazo_padrao else timeout

        linhas_resposta = []
        with self.lock:
            if home_epoch is not None and (home_epoch != self._serial_epoch or not self._serial_sincronizada):
                return falha("Sessao serial do Home mudou antes do comando.")
            if z_em_execucao.is_set() and not consulta_somente_leitura:
                msg = "Comando GRBL bloqueado enquanto Z esta em acionamento."
                return falha(msg, ComandoXYNaoEnviado)
            if operacao_cancelada():
                return falha("Comando cancelado antes do envio.", ComandoXYNaoEnviado)
            if not self._serial_sincronizada:
                if home_epoch is not None or not self._garantir_sessao_nolock(PRAZO_RESPOSTA_GRBL_S):
                    return falha(self.erro_serial or "Serial dessincronizada. Restabeleca comunicacao GRBL; Home apenas para plotagem.")
            if ajuste_grbl:
                if _tipo_operacao not in (None, "manual") or _paradas_em_curso:
                    return falha("Ajuste GRBL indisponivel durante movimento, Home ou job.", ComandoXYNaoEnviado)
                status = self._consultar_status_xy_nolock(time.monotonic()+TIMEOUT_STATUS_PARADO_S)
                leitura_ajuste = self.capturar_posicao()
                if (not status or not status.startswith(("<Idle|", "<Idle>"))
                        or leitura_ajuste.ultimo_status_raw != status
                        or not leitura_ajuste.recente()
                        or not leitura_ajuste.mpos_valido
                        or any(p in pinos_ativos(status) for p in "XY")
                        or not self._serial_sincronizada or self._status_pendente
                        or self._comando_pendente is not None or operacao_cancelada()):
                    return falha("Aguarde GRBL em Idle para alterar parametros.")
            if self._status_pendente:
                if home_epoch is not None:
                    return falha("Status pendente antes do comando Home; sem nova escrita.")
                consulta_parado = consulta_somente_leitura or cmd_upper == "$X"
                if _tipo_operacao == "manual" and consulta_parado:
                    status = self._consultar_status_xy_nolock(time.monotonic()+TIMEOUT_STATUS_PARADO_S)
                else:
                    status = self._status_parado_nolock() if consulta_parado else self._ler_status_nolock(TIMEOUT_STATUS_PARADO_S)
                if not status or not self._serial_sincronizada or self._status_pendente:
                    return falha("Status pendente sem confirmacao; comando nao enviado. " + self.erro_serial)
            epoch = self._serial_epoch
            # Apenas o bloco modal nao movimenta e pode aguardar ACK sem
            # prazo total no teste XY parado. G1 e Jog conservam watchdogs.
            aguardar_ack_parado = (prazo_padrao and cmd_upper == MODAIS_GRBL_XY
                                   and teste_xy_em_reposo_confirmado(self))
            enviado = False
            jog_home = home_epoch is not None and cmd_upper.startswith("$J=")
            cfg_nova = {}
            if consulta_eeprom:
                self.config_eeprom = {}
                self._config_epoch = None
            if not consulta_somente_leitura and not cmd_upper.startswith("$J="):
                self._modais_xy_epoch = None
            try:
                while True:
                    with self._write_lock:
                        if operacao_cancelada() or epoch != self._serial_epoch or not self._serial_sincronizada:
                            return falha("Comando cancelado ou sessao serial alterada.")
                        # Recusas abaixo ocorrem antes de qualquer escrita:
                        # ComandoXYNaoEnviado evita reset/perda de Home no jog.
                        if cmd_upper.startswith("$J=") and self._jog_limitado_ativo and self._jog_cancelado:
                            # Mesma trava de controlar_pausa: Pausar chega antes
                            # desta checagem (recusa) ou depois da escrita (0x85).
                            return falha(MSG_JOG_CANCELADO_ANTES_ENVIO, ComandoXYNaoEnviado)
                        if home_epoch is not None and (home_epoch != self._serial_epoch or _job_pausado):
                            return falha("Sessao do Home alterada ou operacao interrompida.", ComandoXYNaoEnviado)
                        if leitura_home is not None and (leitura_home is not self.capturar_posicao()
                                or leitura_home.sessao != epoch or not leitura_home.recente()
                                or not (leitura_home.mpos_valido or (jog_manual and leitura_home.wpos_valido))
                                or (jog_manual and (leitura_home.estado != "IDLE" or any(p in leitura_home.pinos_pn for p in "XY")))):
                            return falha("Leitura inicial do Home mudou antes do Jog.", ComandoXYNaoEnviado)
                        if self._comando_pendente is not None:
                            return falha("Ja existe comando serial pendente.")
                        if leitura_xy is not None and _job_pausado:
                            return falha("Pausa antes do envio; releia a posicao apos retomar.", ComandoXYRevalidar)
                        if not _job_pausado:
                            # Revalida o snapshot sob o lock de escrita; nenhum G1 foi enviado.
                            if leitura_xy is not None and (not self.posicao_trabalho_confirmada(leitura_xy)
                                    or leitura_xy.estado != "IDLE" or any(p in leitura_xy.pinos_pn for p in "XY")):
                                return falha("Posicao inicial mudou antes do envio; releia a posicao.", ComandoXYRevalidar)
                            dados = (cmd_limpo + "\n").encode()
                            self._comando_pendente = cmd_limpo
                            enviado = True
                            if jog_home:
                                # Antes da escrita: uma excecao pode deixar movimento aceito.
                                self._home_movimento_pendente = True
                            n = self.ser.write(dados)
                            if n is not None and n != len(dados):
                                raise OSError("Escrita serial parcial")
                            registrar_terminal("TX", f">>> {cmd_limpo}", "cmd")
                            if (cmd_upper.startswith("$J=")
                                    or re.search(r"\bG0?[01](?![\d.])", cmd_upper)):
                                self._invalidar_leitura_posicao()
                            break
                    abortar_job_evento.wait(0.05)
                inicio_ack = time.perf_counter()
                limite_ack = inicio_ack + (min(timeout, HOME_TIMEOUT_ACK_JOG_S) if jog_home else timeout)
                ack_confirmado = False
                # Um unico prazo adicional para ACK de movimento normal.
                # Nao e reenvio e nao se aplica a busca de chaves.
                recuperar_ack = leitura_xy is not None or jog_manual
                limite_status = None
                while not operacao_cancelada() and epoch == self._serial_epoch:
                    agora = time.perf_counter()
                    # O ACK e a telemetria possuem prazos e estados independentes.
                    if jog_home and self._status_pendente and limite_status is not None and agora >= limite_status:
                        self._status_sem_resposta_nolock(epoch)
                        if jog_manual:
                            if ack_confirmado:
                                registrar_log("Jog aceito; telemetria pendente sera recuperada pelo monitor.", "aviso")
                                return True, "\n".join(linhas_resposta)
                            # Sem ACK, conserva a transacao original e a
                            # consulta pendente; nao cancela por telemetria.
                            limite_status = limite_ack
                            if agora < limite_ack:
                                continue
                        else:
                            cancelado = self._cancelar_jog_home("Home: status perdido durante confirmacao; cancelar Jog.")
                            motivo = ("ACK recebido; status perdido durante Jog." if ack_confirmado
                                      else "Status perdido durante Jog; ACK ainda nao confirmado.")
                            return falha(motivo + (" Jog Cancel enviado." if cancelado else
                                                   " Falha de parada USB; acione a parada eletrica."))
                    if not ack_confirmado and agora >= limite_ack:
                        if recuperar_ack and self.ser and getattr(self.ser, "is_open", True):
                            recuperar_ack = False
                            limite_ack = agora + timeout
                            if self._status_pendente:
                                limite_status = limite_ack
                            registrar_log("ACK atrasado; aguardando confirmacao original sem repetir movimento.", "aviso")
                            continue
                        if jog_home:
                            cancelado = self._cancelar_jog_home("Home: prazo de ACK expirado; cancelar Jog.")
                            return falha("Prazo de ACK expirado durante Jog; ACK ainda nao confirmado." +
                                         (" Jog Cancel enviado." if cancelado else
                                          " Falha de parada USB; acione a parada eletrica."))
                        if aguardar_ack_parado and self.ser and getattr(self.ser, "is_open", True):
                            registrar_log(f"Teste XY em repouso: aguardando ACK de {cmd_limpo}; comando nao sera repetido. Use Abortar para cancelar.", "aviso")
                            limite_ack = agora + timeout
                        else:
                            break
                    if jog_home and not self._status_pendente and not ack_confirmado:
                        # Primeiro oferece uma janela curta para um ACK imediato.
                        # Nao adia a proxima consulta alem da cadencia normal.
                        proxima = max(inicio_ack + TIMEOUT_LEITURA_SERIAL_S,
                                     (self._ultimo_envio_status if self._ultimo_envio_status is not None
                                      else inicio_ack-STATUS_INTERVALO_MIN_S) + STATUS_INTERVALO_MIN_S)
                        if agora >= proxima:
                            if not self._enviar_status_nolock(limite_ack, epoch, durante_ack=True):
                                return falha("Home interrompido durante ACK.")
                            limite_status = self._ultimo_envio_status + TIMEOUT_STATUS_HOME_MOV_S
                    limite = limite_status if ack_confirmado else limite_ack
                    if limite_status is not None and self._status_pendente:
                        limite = min(limite, limite_status)
                    fatia = min(limite, time.perf_counter()+TIMEOUT_LEITURA_SERIAL_S) if jog_home else limite
                    tipo_linha, linha = self._receber_linha_classificada_nolock(fatia, interromper_se_abortado=True)
                    if operacao_cancelada() or epoch != self._serial_epoch:
                        return falha("Comando interrompido; confirmacao descartada.")
                    if not linha:
                        if jog_home or recuperar_ack or aguardar_ack_parado and self.ser and getattr(self.ser, "is_open", True):
                            continue
                        break
                    if tipo_linha == "banner":
                        if enviado:
                            # A linha ja foi escrita: o banner pode ser de um
                            # reset anterior ainda no buffer, e o GRBL pode
                            # executar e confirmar esta linha depois. Sessao
                            # incerta; exige novo reset em vez de atribuir o
                            # proximo ACK ao comando errado.
                            enviado = False
                            self._falha_protocolo_nolock(
                                f"Banner GRBL recebido apos enviar '{cmd_limpo}'; resultado incerto. "
                                "Clique em Reiniciar GRBL antes de continuar.", epoch)
                            return falha("GRBL reiniciou durante comando; resultado incerto. Clique em Reiniciar GRBL. Home apenas para plotagem.")
                        self._registrar_banner_nolock(linha, epoch)
                        return falha("GRBL reiniciou durante comando; restabeleca a comunicacao. Home apenas para plotagem.")
                    if tipo_linha == "status":
                        if leitura_xy is not None and any(p in pinos_ativos(linha) for p in "XY"):
                            self._falha_protocolo_nolock("Fim de curso XY durante ACK de movimento: " + linha, epoch)
                            return falha(linha)
                        if linha.startswith(("<Alarm", "<Door", "<Sleep")):
                            if consulta_somente_leitura and linha.startswith("<Alarm"):
                                self.invalidar_home_xy("Alarme durante consulta somente leitura.", estado_grbl="ALARM")
                            else:
                                self._falha_protocolo_nolock("Estado inseguro durante comando: " + linha, epoch)
                                return falha(linha)
                        if jog_home:
                            estado_report, mp, wp, wc = self._interpretar_report_grbl(linha)
                            if estado_report not in ("IDLE", "JOG") or (mp is None and not (jog_manual and wp is not None)):
                                raise RuntimeError("Report invalido/incompativel durante ACK de Home: " + linha)
                            if contato_home is not None:
                                contato_home(linha)
                            with self._write_lock:
                                if epoch != self._serial_epoch or operacao_cancelada():
                                    return falha("Sessao alterada durante status do ACK.")
                                self._status_pendente = False
                            registrar_terminal("RX", "Status supervisionado durante ACK: " + linha, "info")
                            limite_status = None
                            if ack_confirmado:
                                return True, "\n".join(linhas_resposta)
                            continue
                        else:
                            registrar_terminal("RX", "Status nao solicitado (ignorado): " + linha, "aviso")
                            continue
                    if jog_home and ack_confirmado and tipo_linha == "ack":
                        registrar_terminal("RX", "ACK duplicado descartado; aguardando status.", "aviso")
                        continue
                    if jog_home and ack_confirmado and tipo_linha == "erro":
                        self._falha_protocolo_nolock("Erro inesperado apos ACK de Jog.", epoch)
                        return falha(linha)
                    ack_ok = tipo_linha == "ack"
                    if ack_ok or tipo_linha == "erro":
                        with self._write_lock:
                            if (epoch != self._serial_epoch or operacao_cancelada()
                                    or not self._serial_sincronizada or self._comando_pendente != cmd_limpo):
                                return falha("Confirmacao de sessao anterior descartada.")
                            self._comando_pendente = None
                            enviado = False
                            if ack_ok:
                                if consulta_eeprom:
                                    self.config_eeprom = cfg_nova
                                    self._config_epoch = epoch
                                if cmd_upper == MODAIS_GRBL_XY or cmd_upper.startswith(MODAIS_GRBL_XY + " G1 "):
                                    self._modais_xy_epoch = epoch
                                if ajuste_grbl:
                                    self.config_eeprom["$" + codigo] = valor
                                    if codigo not in PARAMETROS_SEM_NOVO_HOME_GRBL:
                                        self.invalidar_home_xy("Configuracao GRBL alterada; Home apenas para plotagem e coordenadas absolutas.")
                                if not ajuste_grbl and re.match(r"^(?:G10\b|G92\b|\$X\b)", cmd_limpo, re.I):
                                    self.invalidar_home_xy("Referencia alterada por comando GRBL externo")
                        if ack_ok:
                            registrar_terminal("RX", "ok", "ok")
                            if logar:
                                registrar_log(f"Comando {cmd_limpo} aceito (ok).", "ok")
                            if jog_home and self._status_pendente:
                                # O fluxo Home supervisionado ja tem monitor
                                # de contato apos ACK; nao aguarda 60 s aqui.
                                if contato_home is not None and not jog_manual and _tipo_operacao == "home":
                                    return True, "\n".join(linhas_resposta)
                                ack_confirmado = True
                                continue
                            return True, "\n".join(linhas_resposta)
                        msg = explicar_erro_grbl(linha)
                        registrar_log(f"GRBL retornou '{msg}' ({cmd_limpo})", "erro")
                        registrar_terminal("RX", msg, "erro")
                        return falha(msg, ComandoXYRecusado)
                    if tipo_linha == "alarme":
                        msg = explicar_alarme(linha)
                        self._falha_protocolo_nolock(msg, epoch)
                        return falha(msg)
                    linhas_resposta.append(linha)
                    registrar_terminal("RX", linha, "info")
                    if consulta_eeprom:
                        m_cfg = re.match(r"^\$(\d+)=([+-]?\d+(?:\.\d+)?)\s*(?:\(.*\))?$", linha)
                        if m_cfg:
                            cfg_nova["$" + m_cfg.group(1)] = m_cfg.group(2)
                if ack_confirmado:
                    return falha("ACK recebido; supervisao de status interrompida. Nao reenviar Jog.")
                return falha(f"Sem confirmacao de '{cmd_limpo}'; nao reenviar automaticamente.")
            except Exception as exc:
                registrar_terminal("RX", f"Erro serial: {exc}", "erro")
                return falha(str(exc))
            finally:
                if enviado and epoch == self._serial_epoch and self._serial_sincronizada:
                    self._falha_protocolo_nolock(
                        f"Confirmacao de '{cmd_limpo}' ausente/incerta; comando nao sera repetido.", epoch)

    def consultar_configuracoes_grbl(self, *, home_epoch=None, reutilizar=False, obrigatorios=()):
        # Consultas explicitas continuam lendo EEPROM; operacoes internas
        # podem reutilizar apenas o perfil completo da mesma sessao.
        with self.lock:
            if (reutilizar and self._serial_sincronizada
                    and self._config_epoch == self._serial_epoch
                    and (home_epoch is None or home_epoch == self._serial_epoch)
                    and not self._status_pendente and self._comando_pendente is None
                    and self.config_eeprom and all(k in self.config_eeprom for k in obrigatorios)):
                return True, "Configuracoes confirmadas nesta sessao.", dict(self.config_eeprom)
        ok, resp = self.enviar_comando("$$", timeout=TIMEOUT_OK_GRBL, logar=True, home_epoch=home_epoch)
        if not ok:
            return False, resp, {}
        if not self.config_eeprom:
            return False, "GRBL nao retornou parametros $$ validos.", {}
        return True, resp, dict(self.config_eeprom)


    def diagnosticar_movimento_xy(self, direcao, distancia, feed, seguranca_confirmada=False):
        """Um unico Jog nativo limitado, sem origem de trabalho nem repeticao.
        MPos confirma passos comandados, nao movimento mecanico. O operador
        deve verificar folga fisica e parada eletrica antes de cada teste.
        """
        sentidos = {"X-": (-1, 0), "X+": (1, 0), "Y-": (0, -1), "Y+": (0, 1),
                    "XY-": (-1, -1), "XY+": (1, 1)}
        if (seguranca_confirmada is not True or not isinstance(direcao, str)
                or direcao not in sentidos or isinstance(distancia, bool) or isinstance(feed, bool)
                or distancia not in (0.5, 1.0, 2.0, 10.0) or feed not in (30, 60, 120)):
            return False, "Confirme a bancada e selecione deslocamento e velocidade permitidos.", None
        if distancia == 10.0 and (direcao.startswith("XY") or feed > 60):
            return False, "Teste de 10 mm: selecione apenas um eixo e velocidade de 30 ou 60 mm/min.", None
        delta = tuple(v * distancia for v in sentidos[direcao])
        return self._jog_nativo_limitado(delta, feed, diagnostico=True)

    def _jog_nativo_limitado(self, delta, feed, *, diagnostico=False):
        """Jog relativo em MPos; nunca cria origem de trabalho."""
        reserva_propria = diagnostico or _tipo_operacao is None
        if reserva_propria and not (reservar_operacao("manual", detalhe=DETALHE_DIAGNOSTICO_XY) if diagnostico
                                    else reservar_operacao("manual_xy")):
            return False, "Maquina ocupada.", None
        if not reserva_propria and _tipo_operacao != "manual_xy":
            return False, "Maquina ocupada.", None
        tentou = False
        with self._write_lock:
            self._jog_cancelado = False
            self._jog_limitado_ativo = True
        try:
            if (not self.ser or not getattr(self.ser, "is_open", False)
                    or (diagnostico and (SIMULADO or self.modo_simulacao or not self.conexao_real))
                    or (not diagnostico and (self.conexao_real == self.modo_simulacao or (SIMULADO and self.conexao_real)))):
                raise RuntimeError("Conexao GRBL indisponivel ou inconsistente.")
            bloquear_z_fisico("Diagnostico fisico XY" if diagnostico else "Jog manual XY")
            if z_em_execucao.is_set():
                raise RuntimeError("Z em acionamento; teste bloqueado.")
            if diagnostico:
                self.invalidar_home_xy("Diagnostico fisico XY; Home necessario apenas para plotagem.")
            def consultar_repouso():
                # Consulta apenas; nunca repete um comando de movimento.
                with self.lock:
                    def ler_repouso():
                        # Sessao sincronizada: report deixado pendente pelo
                        # painel e renovado em janelas de 500 ms, sem segurar
                        # o Jog por 60 s. Apos reset, o caminho de repouso
                        # ressincroniza a sessao antes de consultar.
                        if diagnostico or not self._serial_sincronizada:
                            return self._status_parado_nolock()
                        return self._consultar_status_xy_nolock(time.monotonic()+TIMEOUT_STATUS_PARADO_S)
                    status = ler_repouso()
                    if (not status and not diagnostico and not operacao_cancelada()
                            and self._serial_sincronizada):
                        registrar_log("Jog manual: aguardando nova leitura GRBL.", "aviso")
                        status = ler_repouso()
                leitura = self.capturar_posicao()
                if not status or not leitura.recente() or leitura.ultimo_status_raw != status:
                    raise RuntimeError("GRBL sem resposta atual; nenhum Jog enviado. Confira a comunicacao.")
                if leitura.estado != "IDLE":
                    raise RuntimeError("GRBL nao esta em Idle: " + status)
                if any(p in leitura.pinos_pn for p in "XY"):
                    raise RuntimeError("Fim de curso XY acionado: " + leitura.pinos_pn)
                if diagnostico and not leitura.mpos_valido:
                    raise RuntimeError("Diagnostico de calibracao exige MPos atual.")
                if not (leitura.mpos_valido or leitura.wpos_valido):
                    raise RuntimeError("Report GRBL sem coordenadas utilizaveis.")
                return status, leitura

            status, leitura = consultar_repouso()
            epoch = self._serial_epoch
            cfg = self.config_eeprom if self._config_epoch == epoch else {}
            if diagnostico or not all(k in cfg for k in ("$13", "$100", "$101")):
                ok, detalhe, cfg = self.consultar_configuracoes_grbl(home_epoch=epoch)
                if not ok:
                    raise RuntimeError("Nao foi possivel consultar configuracoes GRBL: " + str(detalhe))
                status, leitura = consultar_repouso()
            if float(cfg.get("$13", "nan")) != 0:
                raise RuntimeError("Reports GRBL devem estar em mm ($13=0).")
            passos = [float(cfg.get(k, "nan")) for k in ("$100", "$101")]
            if any(not math.isfinite(v) or v <= 0 or v * max(abs(d) for d in delta) < 5 for v in passos):
                raise RuntimeError("Resolucao de passos/mm insuficiente ou invalida.")
            tol = tuple(max(0.002, 1.5/v + 0.001) for v in passos)
            if (not self._serial_sincronizada or epoch != self._serial_epoch
                    or leitura.sessao != epoch or self._status_pendente
                    or self._comando_pendente is not None or operacao_cancelada()):
                raise RuntimeError("Sessao ou estado alterado; nenhum Jog enviado.")
            # Com referencia disponivel conserva o envelope original.
            # Sem Home, conserva os limites de passo/feed do jog de bancada.
            if not diagnostico and leitura.home_xy_referenciado:
                if not self.posicao_trabalho_confirmada(leitura) or not self._posicao_xy_no_envelope(leitura):
                    raise RuntimeError("Jog: posicao inicial fora do envelope ou sem confirmacao.")
                dx, dy = xy_logico_grbl(*delta)
                if fora_dos_limites(leitura.wpos[0]+dx, leitura.wpos[1]+dy):
                    raise RuntimeError("Jog: destino fora do envelope XY.")
            elif not diagnostico and (max(abs(v) for v in delta) > 25 or feed > 120.0):
                raise RuntimeError("Jog sem Home: passo maximo 25 mm/eixo e feed ate 120 mm/min.")
            _, mp_inicial, wp_inicial, _ = self._interpretar_report_grbl(status)
            usar_mpos = mp_inicial is not None
            inicio = mp_inicial if usar_mpos else wp_inicial
            if inicio is None or (diagnostico and not usar_mpos):
                raise RuntimeError("Report sem coordenadas para medir deslocamento relativo.")

            def supervisionar(report):
                estado, mp, wp, _ = self._interpretar_report_grbl(report)
                pos = mp if usar_mpos else wp
                if estado not in ("IDLE", "JOG") or pos is None or any(p in pinos_ativos(report) for p in "XY"):
                    raise RuntimeError("Chave acionada ou estado inseguro: " + report)
                atual = tuple(pos[i]-inicio[i] for i in (0,1))
                if (estado != "IDLE" or diagnostico) and any(not min(0,delta[i])-tol[i] <= atual[i] <= max(0,delta[i])+tol[i] for i in (0,1)):
                    raise RuntimeError("Deslocamento reportado fora do trecho comandado.")
                return estado, atual

            comando = "$J=G91 G21 " + " ".join(f"{e}{v:.3f}" for e,v in zip("XY",delta) if v) + f" F{feed:.1f}"
            if self._jog_cancelado:
                return False, MSG_JOG_CANCELADO_ANTES_ENVIO, None
            tentou = True
            ok, detalhe = self.enviar_comando(comando, timeout=HOME_TIMEOUT_ACK_JOG_S,
                                             home_epoch=epoch, leitura_home=leitura,
                                             contato_home=supervisionar, jog_manual=not diagnostico)
            if not ok:
                if str(detalhe) == MSG_JOG_CANCELADO_ANTES_ENVIO or isinstance(detalhe, ComandoXYNaoEnviado):
                    # Recusado antes da escrita: nada foi enviado ao GRBL,
                    # entao nao ha reset nem perda de Home.
                    tentou = False
                    self._home_movimento_pendente = False
                    return False, str(detalhe), None
                if isinstance(detalhe, ComandoXYRecusado) and not diagnostico:
                    self._home_movimento_pendente = False
                    return False, "Jog recusado pelo GRBL: " + str(detalhe), None
                raise RuntimeError("Jog sem confirmacao: " + str(detalhe))
            prazo = time.monotonic() + self.estimar_timeout_xy(*delta, feed)
            while time.monotonic() < prazo:
                if operacao_cancelada() or epoch != self._serial_epoch or not self._serial_sincronizada:
                    raise RuntimeError("Diagnostico interrompido; confirme parada fisica.")
                if diagnostico:
                    status = self.ler_status_grbl(timeout=TIMEOUT_STATUS_XY_MOV_S, prazo_apos_envio=True,
                                                  prazo_absoluto=prazo)
                else:
                    status = self.consultar_status_xy_job(max(0.0, prazo-time.monotonic()), epoch=epoch)
                if (not status and not diagnostico
                        and self._serial_sincronizada and epoch == self._serial_epoch
                        and not operacao_cancelada() and not _job_pausado):
                    status = self.recuperar_status_movimento_xy(epoch, prazo=prazo)
                leitura = self.capturar_posicao()
                if (not status or not self._serial_sincronizada or epoch != self._serial_epoch
                        or leitura.sessao != epoch or not leitura.recente()
                        or not (leitura.mpos_valido if diagnostico else (leitura.mpos_valido or leitura.wpos_valido))
                        or leitura.ultimo_status_raw != status or operacao_cancelada()):
                    raise RuntimeError("Status perdido durante diagnostico.")
                estado, atual = supervisionar(status)
                if estado == "IDLE":
                    erro = math.hypot(*(atual[i]-delta[i] for i in (0,1)))
                    completo = (all(abs(atual[i]-delta[i]) <= tol[i] for i in (0,1)) if diagnostico
                                else erro <= TOL_POSICAO_XY_MM)
                    if self._jog_cancelado and not completo:
                        # Jog cancelado pelo operador (0x85): parada controlada
                        # em Idle, sem reset. O GRBL conserva a posicao, entao o
                        # Home do jog manual continua valido.
                        self._home_movimento_pendente = False
                        if diagnostico:
                            self.invalidar_home_xy("Diagnostico XY cancelado; Home necessario apenas para plotagem.")
                        registrar_log("Jog cancelado por Pausar: deslocamento reportado " + str(atual), "aviso")
                        return False, "Jog cancelado por Pausar; parado em Idle, sem reset.", list(atual)
                    # Pausar depois de o jog terminar nao altera o resultado.
                    if diagnostico:
                        if any(abs(atual[i]-delta[i]) > tol[i] for i in (0,1)):
                            raise RuntimeError("Idle sem deslocamento MPos esperado.")
                    elif erro > TOL_POSICAO_XY_MM:
                        self._home_movimento_pendente = False
                        registrar_log(f"Jog em Idle: divergencia reportada de {erro:.3f} mm.", "aviso")
                        return False, f"Jog em Idle; divergencia de {erro:.3f} mm acima de {TOL_POSICAO_XY_MM:.2f} mm.", list(atual)
                    self._home_movimento_pendente = False
                    if diagnostico:
                        self.invalidar_home_xy("Diagnostico concluido; Home necessario apenas para plotagem.")
                    registrar_log("Jog XY: deslocamento reportado " + str(atual), "info")
                    return True, "Jog concluido. Home necessario apenas para plotagem.", list(atual)
            raise RuntimeError("Prazo de diagnostico esgotado.")
        except Exception as exc:
            detalhe = str(exc)
            if tentou and not operacao_cancelada():
                if not self.parar_grbl():
                    detalhe += " Falha de parada USB; ACIONE A PARADA ELETRICA."
                else:
                    detalhe += " Parada serial solicitada; confirme a parada fisica."
            if diagnostico or tentou:
                self.invalidar_home_xy("Jog XY interrompido; Home necessario apenas para plotagem.")
            return False, detalhe, None
        finally:
            with self._write_lock:
                self._jog_limitado_ativo = False
                self._jog_cancelado = False
            if reserva_propria:
                liberar_operacao()

    def executar_jog_ugs(self, dx=0.0, dy=0.0, feed=None):
        """Um unico Jog nativo relativo; Home muda apenas o envelope/limites."""
        try:
            dx, dy = float(dx), float(dy)
            vel = float(FEED_RATE if feed is None else feed)
        except (TypeError, ValueError, OverflowError):
            return False, "Jog: passo ou velocidade invalida."
        if not all(math.isfinite(v) for v in (dx,dy,vel)) or not 0 < vel <= FEED_MAX_MM_MIN:
            return False, "Jog: passo ou velocidade invalida."
        referenciado = self.capturar_posicao().home_xy_referenciado
        if not referenciado:
            if max(abs(dx),abs(dy)) > 25:
                return False, "Jog sem Home: passo maximo de 25 mm por eixo."
            vel = min(vel,120.0)
        delta = tuple(round(v,3) for v in xy_logico_grbl(dx,dy))
        if not any(delta) or round(vel,1) <= 0:
            return False, "Jog abaixo da resolucao de comando."
        ok, detalhe, _ = self._jog_nativo_limitado(delta, round(vel,1))
        return ok, detalhe

    def validar_sentido_home_plotagem(self):
        # Busca nativa negativa nos dois eixos para area nativa X+/Y+.
        if self._assinatura_home_xy != (-1, -1):
            return False, "Sentido Home incompativel com a area: X logico negativo = X GRBL positivo; Y positivo. Confira os sentidos nativos e a bancada antes de mover."
        return True, ""

    def estimar_timeout_xy(self, dx, dy, feed):
        """Prazo conservador: F solicitado nao implica velocidade fisica igual."""
        tempo_s = math.hypot(dx, dy) / feed * 60.0

        def parametro_positivo(codigo, fallback):
            try:
                valor = float(self.config_eeprom.get(codigo, fallback))
            except (TypeError, ValueError, OverflowError):
                return fallback
            return valor if math.isfinite(valor) and valor > 0 else fallback

        for desloc, codigo_v, codigo_a in ((abs(dx), "$110", "$120"), (abs(dy), "$111", "$121")):
            if desloc <= 0:
                continue
            vmax = parametro_positivo(codigo_v, VELOCIDADE_FALLBACK_GRBL_MM_MIN)
            acel = parametro_positivo(codigo_a, 0.0)
            tempo_s = max(tempo_s, desloc / vmax * 60.0)
            if acel > 0:
                tempo_s = max(tempo_s, desloc / vmax * 60.0 + vmax / 60.0 / acel,
                              2.0 * math.sqrt(desloc / acel))
        return max(TIMEOUT_IDLE_GRBL, tempo_s * FATOR_TIMEOUT_MOV + MARGEM_TIMEOUT_MOV_S)

    def _sessao_xy_valida(self, epoch):
        return self._serial_sincronizada and epoch == self._serial_epoch

    @staticmethod
    def _posicao_xy_no_envelope(leitura):
        wx, wy = leitura.wpos[:2]
        tol = TOL_ENVELOPE_ATUAL_XY_MM
        return XY_X_MIN-tol <= wx <= XY_X_MAX+tol and XY_Y_MIN-tol <= wy <= XY_Y_MAX+tol

    def _falha_movimento_xy(self, estado, detalhe):
        if not operacao_cancelada() and not self.parar_grbl():
            detalhe += " Falha ao enviar parada; acione a parada eletrica."
        return False, estado, detalhe

    def _capturar_pausa_xy(self):
        with _job_lock:
            pausa = self._pausa_xy
            if pausa.geracao != _geracao_operacao:
                pausa = EstadoPausaXY(geracao=_geracao_operacao)
            return _job_pausado, pausa

    @staticmethod
    def _repouso_xy_confirmado(leitura, status):
        # Hold:1 = desacelerando; Hold sem subestado nao confirma repouso.
        return leitura.estado == "IDLE" or (leitura.estado == "HOLD" and status[1:].split("|", 1)[0].rstrip(">") == "Hold:0")

    @staticmethod
    def _retomada_xy_recente(pausa, inicio):
        ts = pausa.retomada
        return ts is not None and ts >= inicio and time.monotonic()-ts <= TIMEOUT_TRANSICAO_HOLD_XY_S

    def _preparar_movimento_xy(self, x_mm, y_mm, vel, timeout, relativo, epoch, inicio):
        """Retorna plano com snapshot ou falha, sem enviar G1."""
        while True:
            if operacao_cancelada():
                return None, (False, "interrompido", "Movimento cancelado.")
            if not self._sessao_xy_valida(epoch):
                return None, (False, "sessao alterada", "Sessao serial alterada antes do envio; restabeleca a comunicacao e tente novamente.")
            leitura = self.capturar_posicao()
            # Somente o executor exclusivo reutiliza o Idle confirmado do
            # bloco anterior. A escrita revalida o snapshot sob lock.
            reutilizar = (_tipo_operacao == "job" and not relativo
                          and not _job_pausado and leitura.estado == "IDLE"
                          and self.posicao_trabalho_confirmada(leitura)
                          and not any(p in leitura.pinos_pn for p in "XY"))
            status = leitura.ultimo_status_raw if reutilizar else ler_status_com_retentativa(self)
            leitura = self.capturar_posicao()
            pausado, pausa = self._capturar_pausa_xy()
            if operacao_cancelada():
                return None, (False, "interrompido", "Movimento cancelado.")
            if not self._sessao_xy_valida(epoch) or leitura.sessao != epoch:
                return None, (False, "sessao alterada", "Sessao serial alterada antes do envio; restabeleca a comunicacao e tente novamente.")
            if (not status or leitura.ultimo_status_raw != status
                    or not self.posicao_trabalho_confirmada(leitura)):
                erro = "Sem coordenadas de trabalho confirmadas."
                return None, (self._falha_movimento_xy("GRBL nao pronto", erro) if pausado else (False, "GRBL nao pronto", erro))
            if any(p in pinos_ativos(status) for p in "XY") or not self._posicao_xy_no_envelope(leitura):
                erro = "Fim de curso ativo ou posicao atual fora dos limites."
                return None, (self._falha_movimento_xy("GRBL nao pronto", erro) if pausado else (False, "GRBL nao pronto", erro))
            if pausado:
                if leitura.estado not in ("IDLE", "HOLD"):
                    return None, self._falha_movimento_xy("movimento inesperado", status)
                if not self._repouso_xy_confirmado(leitura, status) and (pausa.inicio is None or time.monotonic()-pausa.inicio > TIMEOUT_TRANSICAO_HOLD_XY_S):
                    return None, self._falha_movimento_xy("pausa nao confirmada", status)
                continue
            if leitura.estado == "HOLD" and self._retomada_xy_recente(pausa, inicio):
                continue
            pronto, motivo = avaliar_status_para_mover(status)
            if not pronto:
                return None, (False, "GRBL nao pronto", motivo)
            break

        wx, wy = leitura.wpos[:2]
        alvo_x, alvo_y = (wx+x_mm, wy+y_mm) if relativo else (x_mm, y_mm)
        if fora_dos_limites(alvo_x, alvo_y):
            return None, (False, "alvo/feed invalido", f"Alvo X{alvo_x:.3f} Y{alvo_y:.3f} fora do envelope.")
        gx, gy = xy_logico_grbl(alvo_x, alvo_y)
        gx, gy = float(f"{gx:.3f}"), float(f"{gy:.3f}")
        alvo_x, alvo_y = xy_logico_grbl(gx, gy)
        if fora_dos_limites(alvo_x, alvo_y):
            return None, (False, "alvo/feed invalido", "Alvo fora do envelope apos arredondamento.")
        if relativo:
            bloquear_z_fisico("Jog manual XY")
        prazo = timeout if timeout is not None else self.estimar_timeout_xy(alvo_x-wx, alvo_y-wy, vel)
        if not math.isfinite(prazo) or prazo <= 0:
            return None, (False, "timeout invalido", "Prazo de deslocamento calculado nao e finito/positivo.")
        comando = f"{MODAIS_GRBL_XY} G1 X{gx:.3f} Y{gy:.3f} F{vel:.3f}"
        return (leitura, comando, alvo_x, alvo_y, prazo), None

    def mover_xy_e_aguardar(self, x_mm, y_mm, timeout=None, feed=None, *, relativo=False):
        """Orquestra preparacao, uma transmissao G1 e monitoramento."""
        if not self.capturar_posicao().home_xy_referenciado:
            return False, "sem referencia XY", "Home necessario para coordenadas absolutas e plotagem; jog relativo e testes Z nao exigem Home."
        sentido_ok, motivo = self.validar_sentido_home_plotagem()
        if not sentido_ok:
            return False, "sentido Home incompativel", motivo
        if not self.ser or self.conexao_real == self.modo_simulacao or (SIMULADO and self.conexao_real):
            return False, "Desconectado", "Conexao GRBL inconsistente."
        if operacao_cancelada():
            return False, "abortado", "Movimento bloqueado pelo abortamento."
        try:
            x_mm, y_mm = float(x_mm), float(y_mm)
            vel = float(FEED_RATE if feed is None else feed)
            if timeout is not None:
                timeout = float(timeout)
        except (TypeError, ValueError, OverflowError):
            return False, "alvo/feed invalido", "Coordenadas, feed ou prazo invalidos."
        if (not all(math.isfinite(v) for v in (x_mm, y_mm, vel))
                or not 0 < vel <= FEED_MAX_MM_MIN
                or (timeout is not None and (not math.isfinite(timeout) or timeout <= 0))
                or (not relativo and fora_dos_limites(x_mm, y_mm))):
            return False, "alvo/feed invalido", "Coordenadas fora do envelope, feed ou prazo invalido."
        vel = float(f"{vel:.3f}")
        if not 0 < vel <= FEED_MAX_MM_MIN:
            return False, "alvo/feed invalido", "Feed invalido apos arredondamento para o GRBL."

        epoch = self._serial_epoch
        inicio = time.monotonic()
        with self._write_lock:
            self._movimento_xy_ativo = True
        retorno_normal = False
        try:
            resultado = self._enviar_e_monitorar_xy(x_mm, y_mm, vel, timeout, relativo, epoch, inicio)
            retorno_normal = True
            return resultado
        finally:
            self._encerrar_movimento_xy(retorno_normal)

    def _encerrar_movimento_xy(self, retorno_normal):
        """Fim de G1 manual: um Pausar que chegou sem movimento a pausar
        (G1 ja concluido, ou antes do envio) deixaria o GRBL em Hold sem
        operacao para retomar. Em todo retorno normal a fila do GRBL esta
        vazia (chegada em Idle, recusa antes/no envio ou parada com reset),
        entao '~' apenas devolve o GRBL a Idle, sem movimento."""
        with self._write_lock:
            # Depois disto, Pausar em manual_xy e recusado (controlar_pausa).
            self._movimento_xy_ativo = False
        if retorno_normal:
            self.liberar_hold_apos_operacao("manual_xy")

    def liberar_hold_apos_operacao(self, tipo):
        """Chamado so quando a operacao terminou com a fila do GRBL vazia.
        Se um Pausar chegou sem movimento a pausar, envia '~' para o GRBL
        sair de Hold (sem movimento) antes de a reserva ser liberada."""
        global _job_pausado
        retomar = False
        with self._write_lock:
            with _job_lock:
                if (_tipo_operacao == tipo and _job_pausado
                        and not operacao_cancelada() and not _paradas_em_curso):
                    _job_pausado = False
                    self._pausa_xy = self._pausa_xy.retomar(time.monotonic())
                    retomar = True
            if retomar and self.ser:
                try:
                    self.ser.write(b"~")
                except Exception as exc:
                    registrar_log(f"Nao foi possivel liberar Hold apos a operacao: {exc}", "erro")
                    return False
        if retomar:
            registrar_terminal("RT", "Operacao ja concluida: Hold liberado com '~', sem movimento.", "aviso")
        return retomar

    def _enviar_e_monitorar_xy(self, x_mm, y_mm, vel, timeout, relativo, epoch, inicio):
        tentativa = 0
        while True:
            plano, erro = self._preparar_movimento_xy(x_mm, y_mm, vel, timeout, relativo, epoch, inicio)
            if erro is not None:
                return erro
            leitura, comando, alvo_x, alvo_y, prazo = plano
            ok, resp = self.enviar_comando(comando, timeout=TIMEOUT_OK_GRBL, logar=False,
                                           leitura_xy=leitura)
            if ok:
                return self._monitorar_movimento_xy(comando, alvo_x, alvo_y, prazo, epoch, inicio)
            if isinstance(resp, ComandoXYRevalidar) and (_job_pausado or tentativa < MAX_REVALIDACOES_XY):
                # Pausa antes do envio: a preparacao aguarda a retomada e
                # relê a posicao; pausas repetidas nao esgotam as tentativas.
                if not _job_pausado:
                    tentativa += 1
                continue
            if isinstance(resp, ComandoXYNaoEnviado):
                return False, "movimento nao enviado", str(resp)
            if isinstance(resp, ComandoXYRecusado):
                # error: e uma recusa explicita, nao um ACK perdido. O G1
                # partiu de Idle e nao foi aceito; nao repetir nem resetar.
                registrar_log("XY recusado pelo GRBL: " + str(resp), "aviso")
                return False, "movimento nao aceito", str(resp)
            # Transmissao/estado incerto ainda exige parada.
            return self._falha_movimento_xy("movimento nao aceito", resp)

    def _monitorar_movimento_xy(self, comando, alvo_x, alvo_y, prazo, epoch, inicio):
        inicio_monitor = time.monotonic()
        _, pausa = self._capturar_pausa_xy()
        base_pausa = pausa.tempo_pausado(inicio_monitor)
        divergencias_idle = 0
        ciclo_confirmado = None
        while not operacao_cancelada():
            if not self._sessao_xy_valida(epoch):
                return self._falha_movimento_xy("sessao alterada", "Sessao serial mudou durante movimento; confira a parada fisica e restabeleca a comunicacao.")
            agora = time.monotonic()
            pausado, pausa = self._capturar_pausa_xy()
            tempo_ativo = agora-inicio_monitor-max(0.0, pausa.tempo_pausado(agora)-base_pausa)
            if not pausado and tempo_ativo > prazo:
                return self._falha_movimento_xy("timeout", f"GRBL nao concluiu {comando}")
            # Job e movimento manual: janelas curtas de telemetria dentro do
            # prazo total; um report perdido nao segura a maquina por 60 s.
            restante = TIMEOUT_STATUS_XY_MOV_S if pausado else min(TIMEOUT_STATUS_XY_MOV_S,max(0.0,prazo-tempo_ativo))
            st = self.consultar_status_xy_job(restante,epoch=epoch)
            if operacao_cancelada():
                break
            if not self._sessao_xy_valida(epoch):
                return self._falha_movimento_xy("sessao alterada", "Sessao serial mudou durante movimento; confira a parada fisica e restabeleca a comunicacao.")
            if (_tipo_operacao != "job" and not st and not pausado and not _job_pausado
                    and self._sessao_xy_valida(epoch) and not operacao_cancelada()):
                # Recuperacao limitada ao que resta do prazo deste movimento.
                st = self.recuperar_status_movimento_xy(epoch, prazo=agora+max(0.0, prazo-tempo_ativo))
                if operacao_cancelada():
                    break
                if not self._sessao_xy_valida(epoch):
                    return self._falha_movimento_xy("sessao alterada", "Comunicacao alterada durante recuperacao de status.")
            if not st:
                return self._falha_movimento_xy("sem status", f"Status ausente durante movimento para X{alvo_x:.3f} Y{alvo_y:.3f}; parada solicitada. Confira a parada fisica e a comunicacao GRBL antes de tentar novamente.")
            leitura = self.capturar_posicao()
            if (st.startswith(("ALARM:", "<Alarm", "<Door", "<Sleep"))
                    or any(p in pinos_ativos(st) for p in "XY") or leitura.estado not in ("IDLE", "RUN", "HOLD")):
                return self._falha_movimento_xy("movimento interrompido", st)
            if (leitura.ultimo_status_raw != st or leitura.sessao != epoch
                    or not self.posicao_trabalho_confirmada(leitura)):
                return self._falha_movimento_xy("posicao invalida", "GRBL sem posicao de trabalho atual confirmada durante movimento; confira a parada fisica e a comunicacao.")
            if not self._posicao_xy_no_envelope(leitura):
                return self._falha_movimento_xy("fora do envelope", f"Posicao reportada fora do envelope: {leitura.wpos[:2]}.")
            pausado, pausa_atual = self._capturar_pausa_xy()
            if pausado:
                # Uma nova pausa apos a consulta exige report posterior a ela.
                if pausa_atual != pausa:
                    continue
                if self._repouso_xy_confirmado(leitura, st):
                    if ciclo_confirmado != pausa_atual.ciclo:
                        registrar_log("Pausa XY confirmada por status GRBL.", "info")
                    ciclo_confirmado = pausa_atual.ciclo
                elif (ciclo_confirmado == pausa_atual.ciclo or pausa_atual.inicio is None
                      or time.monotonic()-pausa_atual.inicio > TIMEOUT_TRANSICAO_HOLD_XY_S):
                    return self._falha_movimento_xy("pausa nao confirmada", "GRBL nao permaneceu em repouso apos Feed Hold.")
                divergencias_idle = 0
                continue
            if leitura.estado == "HOLD":
                if not self._retomada_xy_recente(pausa_atual, inicio):
                    return self._falha_movimento_xy("hold inesperado", "GRBL em Hold sem retomada recente; verifique a controladora.")
                divergencias_idle = 0
                continue
            if pausa_atual != pausa:
                # Nao concluir chegada com report que precede transicao de pausa.
                divergencias_idle = 0
                continue
            if leitura.estado == "IDLE":
                erro_xy = math.hypot(leitura.wpos[0]-alvo_x, leitura.wpos[1]-alvo_y)
                if erro_xy <= TOL_POSICAO_XY_MM:
                    with _job_lock:
                        if operacao_cancelada():
                            break
                        if _job_pausado or self._pausa_xy != pausa_atual and self._pausa_xy.geracao == _geracao_operacao:
                            continue
                        if self._sessao_xy_valida(epoch) and self.posicao_trabalho_confirmada(leitura):
                            return True, "ok", ""
                    return self._falha_movimento_xy("posicao invalida", "Posicao ou sessao alterada antes de confirmar chegada.")
                divergencias_idle += 1
                if divergencias_idle >= MAX_DIVERGENCIAS_IDLE_XY:
                    detalhe = (f"Alvo ({alvo_x:.3f},{alvo_y:.3f}); GRBL convertido para coordenadas logicas "
                               f"({leitura.wpos[0]:.3f},{leitura.wpos[1]:.3f}); erro={erro_xy:.3f} mm; "
                               f"limite={TOL_POSICAO_XY_MM:.2f} mm.")
                    # O report atual confirmou Idle, sessao e chaves livres.
                    # Encerra o trabalho, sem resetar uma maquina ja parada.
                    registrar_log("XY em Idle com posicao divergente: " + detalhe, "aviso")
                    return False, "posicao divergente", detalhe
            else:
                divergencias_idle = 0
        return False, "interrompido", "Movimento cancelado."

    def voltar_origem(self):
        alvo_x, alvo_y = ponto_home_xy()
        t0 = time.perf_counter()
        registrar_terminal("SYS", f"Ir a origem XY: X{alvo_x:.3f} Y{alvo_y:.3f}", "info")
        ok, status, detalhe = self.mover_xy_e_aguardar(alvo_x, alvo_y)
        if ok:
            registrar_log(f"Cabecote na origem ({alvo_x:.2f}, {alvo_y:.2f}) em {time.perf_counter() - t0:.2f}s.", "ok")
            return True, ""
        registrar_log(detalhe or status, "erro")
        return False, detalhe or status


    def invalidar_home_xy(self, motivo="Referencia XY invalidada", estado_grbl=None):
        """Publica posicao invalida na sessao atual e desarma a referencia.

        As duas chamadas em parar_grbl delimitam a troca de sessao;
        nenhuma escreve comandos ou espera resposta da porta serial.
        """
        with self._estado_lock:
            self._invalidar_leitura_posicao(descartar_wco=True, estado=estado_grbl)
            self._desarmar_referencia(motivo)

    def _desarmar_referencia(self, motivo):
        """Desarma Z/grade sem adquirir lock GPIO sob lock serial."""
        global MODO_Z_FISICO_HABILITADO
        MODO_Z_FISICO_HABILITADO = False
        estado = self.home_xy_estado
        estado.update({"concluido": False})
        if not estado.get("ativo"):
            estado.update({"fase": "Nao referenciado", "erro": motivo, "chaves_encontradas": []})

    def _estado_home_xy(self, fase, eixo=""):
        self.home_xy_estado.update({"fase": fase, "eixo": eixo})

    def _validar_sessao_home(self):
        if operacao_cancelada() or _job_pausado:
            raise RuntimeError("Home XY cancelado pelo operador/Hold.")
        if self._home_epoch is not None and (self._home_epoch != self._serial_epoch or not self._serial_sincronizada):
            raise RuntimeError("Home XY: sessao serial mudou durante operacao; busca interrompida.")

    def _leitura_atual_home(self, status, epoch, leitura=None):
        leitura = self.capturar_posicao() if leitura is None else leitura
        if (self._serial_sincronizada and leitura.sessao == epoch and leitura.mpos_valido
                and leitura.recente() and leitura.ultimo_status_raw == status):
            return leitura
        return None

    def _enviar_home(self, comando, **kwargs):
        self._validar_sessao_home()
        ok, resposta = self.enviar_comando(comando, timeout=HOME_TIMEOUT_ACK_S,
                                           logar=False, home_epoch=self._home_epoch, **kwargs)
        if not ok:
            raise RuntimeError(f"GRBL rejeitou {comando}: {resposta}")
        self._validar_sessao_home()
        return resposta

    def _aguardar_idle_home(self):
        """Aguarda transicao normal Jog/Run -> Idle, sem emitir movimento."""
        self._validar_sessao_home()
        if self._home_epoch is not None:
            raise RuntimeError("Diagnostico inicial nao permitido durante sessao de Home.")
        limite = time.monotonic() + HOME_TIMEOUT_TRANSICAO_S
        status = self.status_pre_home(prazo=limite)
        aviso = False
        while True:
            self._validar_sessao_home()
            if status.startswith(("<Alarm", "ALARM:")):
                raise RuntimeError("GRBL em Alarm. Identifique e corrija a causa; confirme parada fisica antes de novo Home.")
            if status.startswith("<Idle|") and self._leitura_atual_home(status, self._serial_epoch) is not None:
                return status
            if not status.startswith(("<Jog|", "<Run|")):
                raise RuntimeError("Home sem estado/posicao confirmados: "
                                   + (status or self.erro_serial or "sem resposta"))
            if time.monotonic() >= limite:
                raise RuntimeError("Movimento anterior nao terminou; Home nao enviou novo jog. Ultimo: " + status)
            if not aviso:
                registrar_log("Home: aguardando termino do movimento anterior, sem enviar novo jog.", "info")
                aviso = True
            status = self.status_pre_home(prazo=limite)

    def _status_home_xy(self, parado=False, *, prazo=None, repouso=False, recuperar_busca=False):
        """Report atual; busca pode recuperar somente apos cancelar e confirmar Idle."""
        self._validar_sessao_home()
        if parado:
            if self._home_epoch is None:
                return self._aguardar_idle_home()
            repouso = True
        epoch = self._serial_epoch
        if not self._serial_sincronizada:
            raise RuntimeError("Home XY: sessao serial nao sincronizada.")
        inicio = time.perf_counter()
        prazo = min(prazo if prazo is not None else math.inf,
                    time.monotonic()+TIMEOUT_STATUS_HOME_MOV_S)
        status = ""
        leitura = self.capturar_posicao()
        timeout = 0.0
        recuperando = self._status_pendente
        idle_apos_renovacao = False
        while time.monotonic() < prazo:
            self._validar_sessao_home()
            timeout = min(JANELA_TENTATIVA_STATUS_HOME_S, prazo-time.monotonic())
            if timeout <= 0:
                break
            # Report pendente pode ter chegado apos um ACK ou consulta
            # perdida. Nunca descarte um contato de chave durante Home.
            status = self.renovar_consulta_status_home(epoch,prazo) if self._status_pendente else ""
            if not status:
                status = self.ler_status_grbl(timeout=timeout, prazo_apos_envio=True,
                                              prazo_absoluto=prazo)
            leitura = self.capturar_posicao()
            if epoch != self._serial_epoch:
                raise RuntimeError("Home XY: sessao serial mudou durante movimento; busca interrompida.")
            self._validar_sessao_home()
            if status.startswith(("ALARM:", "<Alarm", "<Door", "<Sleep")):
                self._home_movimento_pendente = True
                raise RuntimeError("Home interrompido por alarme/estado inseguro: " + status)
            if status:
                if leitura.estado not in (("IDLE",) if repouso else ("IDLE", "JOG")):
                    self._home_movimento_pendente = True
                    raise RuntimeError(f"Estado GRBL nao permite Home XY: {status}")
                if self._leitura_atual_home(status, epoch, leitura) is not None:
                    # Na renovacao, confirme Idle por outra leitura antes de
                    # permitir outro Jog. Contato valido nao espera a segunda.
                    if (recuperando and leitura.estado == "IDLE"
                            and not any(p in pinos_ativos(status) for p in "XY")
                            and not idle_apos_renovacao):
                        idle_apos_renovacao = True
                        continue
                    return status
            if not self._serial_sincronizada:
                break
            recuperando = True
            idle_apos_renovacao = False
            # Leitura ausente/invalida nao e parada. Aguarda nova tentativa
            # dentro do prazo total, sem reenvio do movimento.
            abortar_job_evento.wait(min(0.05,max(0.0,prazo-time.monotonic())))
        ultimo = leitura.ultimo_status_raw or "nenhum"
        motivo = "sem report completo/aceito" if not status else "report sem MPos atual confirmada"
        detalhe = (f" Motivo: {motivo}; consulta={self._status_seq}; "
                   f"espera total={time.perf_counter()-inicio:.3f}s; "
                   f"prazo de resposta={timeout:.3f}s; "
                   f"pendente={self._status_pendente}; sessao={epoch}; "
                   f"sincronizada={self._serial_sincronizada}; "
                   f"buffer={len(self._rx_buffer)} bytes. Ultimo status: {ultimo}")
        if not repouso and not operacao_cancelada() and self.recuperar_perda_status_home():
            self._home_movimento_pendente = False
            if recuperar_busca:
                # Recuperacao cancela a fila e confirma Idle com duas amostras.
                # A busca contabiliza o trecho inteiro, mesmo se cancelado.
                self._home_epoch = self._serial_epoch
                self._validar_sessao_home()
                leitura = self.capturar_posicao()
                status = leitura.ultimo_status_raw
                if (leitura.estado == "IDLE" and self._leitura_atual_home(status, self._serial_epoch, leitura) is not None
                        and (prazo is None or time.monotonic() < prazo)):
                    registrar_log("Home: status recuperado em Idle; continuando busca pelas chaves.", "aviso")
                    return status
            raise HomeStatusRecuperado("Status perdido durante Home; Jog cancelado e comunicacao recuperada. Confira parada fisica e inicie novo Home." + detalhe)
        raise RuntimeError(("Status GRBL nao confirmado em repouso; Home nao concluido." if repouso else
                            "Status GRBL nao confirmado durante Home; busca interrompida. Confira USB/alimentacao e parada fisica.") + detalhe)

    def _confirmar_chaves_liberadas_home(self, eixos, estado_inicial=None):
        """Duas amostras consecutivas compartilhadas, sem diagnostico longo."""
        prazo = time.monotonic() + HOME_TIMEOUT_LIBERACAO_S
        amostras = []
        livres = 0
        presas = 0
        estado = estado_inicial
        revisao = None
        while time.monotonic() < prazo:
            self._validar_sessao_home()
            if estado is None or self._leitura_atual_home(estado, self._serial_epoch) is None:
                estado = self._status_home_xy(prazo=prazo, repouso=True)
            leitura = self._leitura_atual_home(estado, self._serial_epoch)
            if leitura is None or leitura.revisao == revisao:
                raise RuntimeError("Amostra de liberacao invalida/repetida.")
            revisao = leitura.revisao
            if not estado.startswith("<Idle"):
                raise RuntimeError("GRBL saiu de Idle durante confirmacao das chaves: " + estado)
            pn = set(pinos_ativos(estado)).intersection("XY")
            if pn.difference(eixos):
                raise RuntimeError("Outra chave XY acionada durante confirmacao: " + estado)
            amostras.append("".join(sorted(pn)) or "livre")
            livres = livres + 1 if not pn.intersection(eixos) else 0
            presas = presas + 1 if pn.intersection(eixos) else 0
            if livres >= 2:
                return estado, amostras
            if presas >= HOME_AMOSTRAS_CHAVE_PRESA:
                # Recuo ja terminou em Idle: nenhuma leitura futura libera a
                # chave sem novo movimento. Falha agora com o motivo real, em
                # vez de esperar o prazo e informar "status nao confirmado".
                raise RuntimeError("Chave(s) " + "/".join(sorted(pn.intersection(eixos)))
                                   + " continuam acionadas apos o recuo com a maquina parada (Idle); "
                                   "possivel sobrecurso na busca. Libere a chave manualmente e refaca o Home. Pn: "
                                   + " / ".join(amostras))
            estado = None
        raise RuntimeError("Chave(s) " + "/".join(eixos) + " nao liberaram no prazo; Pn: " + " / ".join(amostras))

    def _recuar_chaves_home(self, eixos, direcoes, feed, recuos, fase, estado):
        """Um unico recuo para X, Y ou XY; confirma repouso e liberacao das chaves."""
        eixos = tuple(e for e in ("X", "Y") if e in eixos)
        if not eixos:
            raise RuntimeError("Recuo Home sem eixo selecionado.")
        antes = self._leitura_atual_home(estado, self._serial_epoch)
        if antes is None or antes.estado != "IDLE":
            raise RuntimeError("Recuo sem leitura Idle atual.")
        if not set(eixos).issubset(pinos_ativos(estado)):
            raise RuntimeError("Chave de recuo deixou de estar acionada antes do Jog.")
        self._estado_home_xy(fase, "/".join(eixos))
        deslocamentos = {e: float(f"{-direcoes[e] * recuos[e]:.3f}") for e in eixos}
        comando = "$J=G91 G21 " + " ".join(f"{e}{deslocamentos[e]:.3f}" for e in eixos) + f" F{feed:.1f}"
        registrar_log("HOME XY RECUO: " + comando, "info")
        liberados = set()
        def verificar_pinos(report):
            ativos = set(pinos_ativos(report)).intersection("XY")
            if ativos.difference(eixos) or ativos.intersection(liberados):
                cancelado = self._cancelar_jog_home("Home: chave inesperada durante recuo")
                raise RuntimeError("Chave inesperada/reacionada durante recuo (possivel oscilacao): " + report
                                   + ("" if cancelado else "; falha ao enviar Jog Cancel."))
            liberados.update(set(eixos).difference(ativos))

        for e in eixos:
            passos_mm = float(self.config_eeprom["$100" if e == "X" else "$101"])
            if abs(deslocamentos[e]) < 1.0/passos_mm:
                raise RuntimeError("Recuo menor que um passo configurado: " + e)
        self._enviar_home(comando, leitura_home=antes, contato_home=verificar_pinos)
        prazo = time.monotonic() + max(HOME_TIMEOUT_ACK_S,
            self.estimar_timeout_xy(deslocamentos.get("X", 0), deslocamentos.get("Y", 0), feed))
        while time.monotonic() < prazo:
            estado = self._status_home_xy(prazo=prazo)
            verificar_pinos(estado)
            if estado.startswith("<Idle"):
                self._home_movimento_pendente = False
                break
        else:
            raise RuntimeError("Recuo nao terminou; verifique mecanica e chaves.")
        estado, amostras = self._confirmar_chaves_liberadas_home(eixos, estado)
        registrar_log("Home XY: chaves " + "/".join(eixos) + " liberadas; Pn: " + " / ".join(amostras), "ok")
        return estado

    def _buscar_xy_em_fluxo_home(self, pendentes, direcoes, cursos, percorrido, passo, feed, estado):
        """Busca por Pn em trechos finitos, sem fila nem comparacao de MPos."""
        saldos = {e: cursos[e] - percorrido[e] for e in pendentes}
        planejado = dict.fromkeys(pendentes, 0.0)
        prazo = time.monotonic() + HOME_FATOR_PRAZO_BUSCA * math.hypot(*saldos.values()) * 60.0 / feed + HOME_MARGEM_BUSCA_S
        contatos = set()
        cancelado = False
        limite_trecho = prazo
        trecho_aberto = None  # (MPos XY no envio, distancia comandada)

        def descontar_trecho_cancelado(estado_idle):
            """Trecho cancelado no contato: cobra dos eixos pendentes a
            distancia realmente andada (+margem), nunca mais que o comandado.
            So aceita o MPos se os dois eixos andaram o mesmo (>= 1 mm), como
            num $J diagonal; report travado ou incoerente cobra o trecho inteiro."""
            if trecho_aberto is None or len(pendentes) < 2:
                return
            final = self._leitura_atual_home(estado_idle, self._serial_epoch)
            if final is None:
                return
            origem, comandado = trecho_aberto
            andados = {e: abs(final.mpos[i]-origem[i]) for e, i in (("X", 0), ("Y", 1)) if e in pendentes}
            if min(andados.values()) < 1.0 or max(andados.values())-min(andados.values()) > 0.5:
                return
            for e in pendentes:
                planejado[e] -= comandado - min(comandado, andados[e] + HOME_MARGEM_CURSO_MM)

        def detectar_contato(report):
            nonlocal cancelado
            ativos = set(pinos_ativos(report)).intersection("XY")
            if ativos.difference(pendentes):
                self._cancelar_jog_home("Home: chave de eixo ja referenciado reacionada")
                raise RuntimeError("Chave de eixo ja encontrado acionada: " + report)
            if ativos:
                contatos.update(ativos)
                if not cancelado:
                    if not self._cancelar_jog_home("Home XY: contato detectado, cancelar Jog"):
                        raise RuntimeError("Falha ao cancelar Jog do Home no contato.")
                    cancelado = True

        while time.monotonic() < prazo:
            leitura = self._leitura_atual_home(estado, self._serial_epoch)
            if leitura is None:
                raise RuntimeError("Busca Home sem report atual.")
            detectar_contato(estado)
            if contatos:
                limite_parada = min(prazo, time.monotonic() + HOME_TIMEOUT_TRANSICAO_S)
                while not estado.startswith("<Idle"):
                    estado = self._status_home_xy(prazo=limite_parada, recuperar_busca=True)
                    detectar_contato(estado)
                self._home_movimento_pendente = False
                confirmados = set(pendentes).intersection(pinos_ativos(estado))
                if not contatos.issubset(confirmados):
                    raise RuntimeError("Contato nao persistiu apos cancelar Jog: " + "/".join(sorted(contatos)))
                descontar_trecho_cancelado(estado)
                return confirmados, estado, planejado
            if estado.startswith("<Idle"):
                self._home_movimento_pendente = False
                # Conta toda a distancia comandada; trechos concluidos nunca usam
                # a posicao reportada. So o trecho cancelado no contato de uma
                # chave e descontado (descontar_trecho_cancelado).
                final = min(saldos[e]-planejado[e] for e in pendentes)
                unidade = HOME_RESOLUCAO_COMANDO_MM
                trecho = math.floor(max(0.0, min(passo, final))/unidade + 1e-9)*unidade
                if trecho < unidade:
                    return set(), estado, planejado
                comando = "$J=G91 G21 " + " ".join(f"{e}{direcoes[e]*trecho:.3f}" for e in pendentes) + f" F{feed:.1f}"
                for e in pendentes:
                    planejado[e] += trecho
                trecho_aberto = (tuple(leitura.mpos[:2]), trecho)
                self._enviar_home(comando, leitura_home=leitura, contato_home=detectar_contato)
                # Um unico Jog por vez; nao enviar outro ate report Idle.
                limite_trecho = min(prazo, time.monotonic() + max(HOME_TIMEOUT_ACK_S,
                    self.estimar_timeout_xy(trecho if "X" in pendentes else 0,
                                            trecho if "Y" in pendentes else 0, feed)))
            estado = self._status_home_xy(prazo=limite_trecho, recuperar_busca=True)
        raise RuntimeError("Timeout no fluxo Home XY: busca nao concluida.")

    def _home_xy_busca_sincronizada(self, direcoes, cursos, passo, feed, recuos):
        estado = self._status_home_xy(parado=True)
        ativos = set(pinos_ativos(estado)).intersection("XY")
        registrar_log("Home XY simultaneo; chaves iniciais: " + ("".join(sorted(ativos)) or "livres"), "info")
        if "Y" in ativos:
            raise HomeChaveYAmbigua("Pn:Y ativo antes da busca. As duas extremidades compartilham a entrada Y; nao e seguro presumir o sentido de recuo. Identifique a chave e libere a condicao por procedimento seguro antes do Home.")
        if "X" in ativos:
            estado = self._recuar_chaves_home(("X",), direcoes, feed, recuos, "Liberando chave inicial X", estado)
        encontrados = set()
        percorrido = dict.fromkeys("XY", 0.0)
        while encontrados != {"X","Y"}:
            pendentes = tuple(e for e in "XY" if e not in encontrados)
            if any(e in pinos_ativos(estado) for e in "XY"):
                raise RuntimeError("Chave acionada antes da busca; confira sensores.")
            self._estado_home_xy("Buscando chave " + "/".join(pendentes), "/".join(pendentes))
            contatos, estado, progresso = self._buscar_xy_em_fluxo_home(pendentes, direcoes, cursos, percorrido, passo, feed, estado)
            for e, delta in progresso.items():
                registrar_log(f"Home {e}: curso comandado contabilizado {delta:.3f} mm", "info")
                percorrido[e] += delta
            if not contatos:
                raise RuntimeError("Busca Home encerrada sem Pn:" + "/".join(pendentes) + "; limite de curso atingido.")
            estado = self._recuar_chaves_home(contatos, direcoes, feed, recuos, "Recuando chaves apos contato", estado)
            encontrados.update(contatos)
            self.home_xy_estado["chaves_encontradas"] = sorted(encontrados)
            registrar_log("HOME: chaves encontradas e liberadas " + "/".join(sorted(encontrados)), "ok")
        return estado

    def _preparar_estado_home(self):
        """Uma unica preparacao, antes do worker ou da chamada direta."""
        bloquear_z_fisico("Home XY em andamento: Z fisico proibido")
        self.invalidar_home_xy("Iniciando nova referencia XY")
        self._home_epoch = None
        self._home_movimento_pendente = False
        self.home_xy_estado.update({
            "ativo": True, "concluido": False, "erro": "",
            "fase": "Validando configuracao GRBL", "eixo": "",
            "chaves_encontradas": [],
        })
    def executar_home_xy_chaves(self, **parametros):
        """Entrada direta validada; nunca executa $H nem move Z."""
        try:
            cfg = ConfiguracaoHomeXY.validar(**parametros)
        except (ValueError, TypeError) as exc:
            return False, str(exc)
        if not reservar_operacao("home"):
            return False, "Maquina ocupada com outra operacao."
        try:
            self._preparar_estado_home()
            return self._executar_home_configurado(cfg)
        finally:
            self._finalizar_operacao_home()

    def _finalizar_operacao_home(self):
        self._home_epoch = None
        self.home_xy_estado["ativo"] = False
        liberar_operacao()

    def _executar_home_configurado(self, cfg):
        try:
            direcao_x, direcao_y = cfg.direcao_x, cfg.direcao_y
            curso_x, curso_y = cfg.curso_x, cfg.curso_y
            passo, feed, recuo, recuo_y = cfg.passo, cfg.feed, cfg.recuo, cfg.recuo_y
            recuos = {"X": recuo, "Y": recuo_y}
            if not self.ser or (self.conexao_real == self.modo_simulacao) or (SIMULADO and self.conexao_real):
                raise RuntimeError("Conexao GRBL inconsistente: Home XY bloqueado.")
            if operacao_cancelada():
                raise RuntimeError("Home cancelado antes da busca.")
            # $ exige repouso no firmware. Aguarda a transicao em vez de
            # rejeitar um Jog/Run transitorio; nao emite movimento anterior.
            self._estado_home_xy("Confirmando repouso GRBL")
            registrar_log("Home: confirmando Idle antes da busca.", "info")
            self._aguardar_idle_home()
            self._home_epoch = self._serial_epoch
            self._estado_home_xy("Validando configuracao GRBL")
            registrar_log("Home: verificando perfil GRBL ($$ se necessario).", "info")
            ok_cfg, msg_cfg, parametros_grbl = self.consultar_configuracoes_grbl(
                home_epoch=self._home_epoch, reutilizar=True,
                obrigatorios=("$13","$20","$21","$22","$100","$101","$110","$111","$120","$121","$130","$131","$3","$5","$10"))
            self._validar_sessao_home()
            obrigatorios = ("$13", "$20", "$21", "$22")
            if not ok_cfg or any(k not in parametros_grbl for k in obrigatorios):
                raise RuntimeError(f"Nao foi possivel confirmar $13/$20/$21/$22: {msg_cfg}")
            for chave in obrigatorios:
                if float(parametros_grbl[chave]) != 0:
                    raise RuntimeError(f"Home XY por software requer {chave}=0. Revise a placa; EEPROM nao alterada.")
            # Confirma configuracao numerica e registra o perfil, sem escrever EEPROM.
            for chave in ("$100", "$101", "$110", "$111", "$120", "$121", "$130", "$131"):
                valor = float(parametros_grbl.get(chave, "nan"))
                if not math.isfinite(valor) or valor <= 0:
                    raise RuntimeError("Parametro GRBL ausente/invalido: " + chave)
            for chave, maximo in (("$3", 15), ("$5", 1), ("$10", 255)):
                valor = float(parametros_grbl.get(chave, "nan"))
                if not math.isfinite(valor) or not valor.is_integer() or not 0 <= valor <= maximo:
                    raise RuntimeError("Parametro GRBL ausente/invalido: " + chave)
            registrar_log("Home: perfil GRBL " + " ".join(f"{p}={parametros_grbl[p]}" for p in ("$3","$5","$10","$100","$101","$110","$111","$120","$121","$130","$131")), "info")
            registrar_log(
                f"Home XY CONFIG: X {'+' if direcao_x > 0 else '-'}, "
                f"Y {'+' if direcao_y > 0 else '-'}, "
                f"F{feed:.1f} mm/min, segmento={passo:.1f} mm por eixo, busca max "
                f"X={curso_x:.1f} mm Y={curso_y:.1f} mm, "
                f"recuo apos contato X={recuo:.1f}, Y={recuo_y:.1f} mm.", "info"
            )
            estado = self._home_xy_busca_sincronizada(
                {"X": direcao_x, "Y": direcao_y},
                {"X": curso_x, "Y": curso_y}, passo, feed, recuos
            )
            self._validar_sessao_home()
            final_recuo = self._leitura_atual_home(estado, self._home_epoch)
            if final_recuo is None or final_recuo.estado != "IDLE" or any(e in final_recuo.pinos_pn for e in "XY"):
                raise RuntimeError("Posicao final do recuo nao confirmada.")
            mpos_home = final_recuo.mpos[:2]
            self._estado_home_xy("Gravando origem G54 (sem G92)")
            for comando in (MODAIS_GRBL_XY, "G92.1"):
                self._enviar_home(comando)
            # G92.1 invalida o cache. Confirma MPos e chaves novamente antes
            # de escrever G54, comparando com a posicao do ultimo recuo.
            estado = self._status_home_xy(repouso=True, prazo=time.monotonic()+HOME_TIMEOUT_LIBERACAO_S)
            leitura = self._leitura_atual_home(estado, self._home_epoch)
            if (leitura is None or leitura.estado != "IDLE"
                    or any(e in leitura.pinos_pn for e in "XY")
                    or any(abs(leitura.mpos[i]-mpos_home[i]) > HOME_TOL_CURSO_MM for i in (0,1))):
                raise RuntimeError("MPos mudou ou chave reacionou antes de gravar G54.")
            self._enviar_home("G10 L20 P1 X0.000 Y0.000", leitura_home=leitura)
            self._estado_home_xy("Confirmando origem de trabalho")
            # G10 confirmado por ACK. Aguarda somente report valido de origem
            # antes de liberar movimentos absolutos; sem consultas $#/$G extras.
            prazo_origem = time.monotonic() + HOME_TIMEOUT_ORIGEM_S
            while True:
                estado = self._status_home_xy(prazo=prazo_origem, repouso=True)
                if not estado.startswith("<Idle") or any(e in pinos_ativos(estado) for e in "XY"):
                    raise RuntimeError("GRBL nao confirmou Idle e chaves livres apos gravar G54.")
                leitura = self.capturar_posicao()
                if self._leitura_home_valida(leitura, estado, mpos_home):
                    break
                if time.monotonic() >= prazo_origem:
                    raise RuntimeError("G54 nao confirmado por MPos/WCO/WPos novos. Refaca Home; movimento bloqueado.")
            with _job_lock:
                self._validar_sessao_home()
                if operacao_cancelada() or _paradas_em_curso:
                    raise RuntimeError("Home cancelado antes de confirmar G54.")
                if not self._confirmar_home_posicao(leitura, estado, mpos_home):
                    raise RuntimeError("Leitura G54 mudou antes de confirmar Home.")
                self._assinatura_home_xy = (direcao_x, direcao_y)
                self.home_xy_estado.update({"concluido": True, "fase": "Home XY concluido", "erro": "", "eixo": ""})
            msg = (f"Home XY realizado: chaves X/Y detectadas, recuo "
                   f"X={recuo:.1f} mm, Y={recuo_y:.1f} mm; "
                   "G54 definido em X0.000 Y0.000.")
            registrar_log(msg, "ok")
            return True, msg
        except Exception as exc:
            self.invalidar_home_xy("Home XY interrompido")
            erro = str(exc)
            # Sem Jog pendente e sem transacao incerta, nao reinicia a placa.
            # Um ACK perdido exige reset mesmo se o comando era administrativo.
            incerto = self._home_movimento_pendente or self._exige_banner_reset
            if incerto and not operacao_cancelada() and not isinstance(exc, HomeStatusRecuperado):
                if not self.parar_grbl():
                    erro += " Falha ao transmitir parada; acione a parada eletrica independente."
            self.home_xy_estado.update({"concluido": False, "fase": "Home XY interrompido", "erro": erro, "chaves_encontradas": []})
            registrar_log(f"HOME XY NAO CONCLUIDO: {erro}", "erro")
            return False, erro

def executar_comando_terminal_integrado(texto_cmd, ctrl_grbl):
    cmd = (texto_cmd or "").strip()
    if not cmd:
        return {"ok": True, "resposta": ""}

    up = cmd.upper()

    if up in ("HELP", "AJUDA", "?HELP"):
        ajuda = (
            "=== COMANDOS DO TERMINAL INTEGRADO (UGS + SMART MATRIX) ===\n"
            "  [GRBL / UGS]  $$ (Consultar EEPROM) | $# (Offsets) | $G (Modais) | $I (Info) | $N (Startup)\n"
            "                $X (Destravar; Home apenas para plotagem) | RESET / CTRL+X | ! (Pausar) | ~ (Retomar)\n"
            "  [PARAMETROS GRBL] $numero=valor: qualquer parametro numerico suportado pelo firmware.\n"
            "                    Ex.: $3=1, $101=38.632. Altere com a maquina parada. Refaca Home quando indicado.\n"
            "  [ORIGEM 0,0]  X logico negativo = X GRBL positivo; Y direto. Movimentos G1 X/Y usam coordenadas logicas.\n"
            "                ? e $# exibem dados NATIVOS GRBL; Home usa sentidos NATIVOS.\n"
            "  [PINOS Z]     PINOS (Mostra sequencia GPIO [5, 6, 16, 27, 23, 17, 24, 25] e pulsos)\n"
            "                Acionar Z: somente pelos botoes da secao Cabecote Z\n"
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

    if up in ("Z1", "Z2", "Z3", "Z4", "Z5", "Z6", "Z7", "Z8", "TESTE_Z", "T", "SEQ_Z"):
        # Acionamento fisico Z somente pelos botoes do painel, que exigem
        # Home ou confirmacao de seguranca. O terminal nunca aciona reles.
        registrar_terminal("TX", f">>> {up}", "cmd")
        msg = "Acionamento Z pelo terminal desativado; use os botoes da secao Cabecote Z."
        registrar_terminal("RX", msg, "erro")
        return {"ok": False, "resposta": msg}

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
        ok = ctrl_grbl.parar_grbl()
        return {"ok": ok, "resposta": "Parada e reset enviados; Home apenas para plotagem." if ok else "Falha de parada; use E-stop fisico."}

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
        ok,st,det=ctrl_grbl.mover_xy_e_aguardar(float(m[1]),float(m[2]),feed=float(m[3]) if m[3] else FEED_RATE)
        return {"ok":ok,"resposta":det or st}
    ajuste = RE_AJUSTE_GRBL.fullmatch(up)
    if ajuste:
        codigo, valor = ajuste[1].lstrip("0") or "0", ajuste[2].replace(",", ".")
        ok, resp = ctrl_grbl.enviar_comando(f"${codigo}={valor}", timeout=TIMEOUT_OK_GRBL, logar=True)
        if ok:
            msg = f"${codigo}={valor} gravado no GRBL."
            if codigo not in PARAMETROS_SEM_NOVO_HOME_GRBL:
                msg += " Execute novo Home XY."
            registrar_terminal("SYS", msg, "ok")
            return {"ok": True, "resposta": msg}
        return {"ok": False, "resposta": resp}
    if up not in (*CONSULTAS_GRBL_LEITURA, "$X", *MODAIS_GRBL_XY_INDIVIDUAIS, MODAIS_GRBL_XY):
        return {"ok":False,"resposta":"Comando nao permitido. Use HELP para consultas, movimentos XY e ajustes $numero=valor."}
    timeout_cmd = TIMEOUT_OK_GRBL
    ok, resp = ctrl_grbl.enviar_comando(cmd, timeout=timeout_cmd, logar=True)
    # Consultas de linha ja tem resposta propria; nao criar outro '?'.
    if up not in CONSULTAS_GRBL_LEITURA:
        ctrl_grbl.atualizar_status()
    return {"ok": ok, "resposta": resp}


@dataclass(frozen=True)
class ConfiguracaoHomeXY:
    direcao_x: int = HOME_DIRECOES_GRBL[0]
    direcao_y: int = HOME_DIRECOES_GRBL[1]
    curso_x: float = HOME_AUTO_CURSO_MAX_MM
    curso_y: float = HOME_AUTO_CURSO_MAX_MM
    passo: float = HOME_AUTO_TRECHO_MM
    feed: float = HOME_AUTO_FEED
    recuo: float = HOME_AUTO_RECUO_X_MM
    recuo_y: float = HOME_AUTO_RECUO_Y_MM
    seguranca_confirmada: bool = False

    @classmethod
    def validar(cls, **parametros):
        # Compatibilidade da entrada: origem fixa; nunca aceita offset arbitrario.
        for chave in ("coord_x", "coord_y"):
            if parametros.pop(chave, 0.0) != 0.0:
                raise ValueError("Home fisico e G54 (0,0); nao depende da grade.")
        cfg = cls(**parametros)
        if cfg.seguranca_confirmada is not True:
            raise ValueError("Confirme percurso livre, alimentacao dos drivers e parada eletrica independente.")
        if (cfg.direcao_x, cfg.direcao_y) != HOME_DIRECOES_GRBL or any(isinstance(d,bool) for d in (cfg.direcao_x,cfg.direcao_y)):
            raise ValueError("Home desta bancada exige busca nativa X- e Y-. Nenhum movimento enviado.")
        if not all(isinstance(v, (int,float)) and not isinstance(v,bool) and math.isfinite(v)
                   for v in (cfg.curso_x,cfg.curso_y,cfg.passo,cfg.feed,cfg.recuo,cfg.recuo_y)):
            raise ValueError("Parametros Home devem ser numeros finitos.")
        if not (1.0 <= cfg.curso_x <= HOME_AUTO_CURSO_MAX_MM and 1.0 <= cfg.curso_y <= HOME_AUTO_CURSO_MAX_MM):
            raise ValueError("Limite de busca X/Y deve estar entre 1 e 300 mm.")
        if not (0.1 <= cfg.passo <= HOME_MAX_TRECHO_MM and 20.0 <= cfg.feed <= 600.0):
            raise ValueError(f"Home requer segmento 0,1..{HOME_MAX_TRECHO_MM:g} mm e feed 20..600 mm/min.")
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
        motivo = motivo_maquina_ocupada()
        registrar_log("Home nao iniciado: " + motivo, "aviso")
        return False, motivo
    def _worker():
        try:
            if not operacao_cancelada():
                grbl._executar_home_configurado(cfg)
            else:
                grbl.home_xy_estado.update({"fase": "Home cancelado antes do inicio", "erro": "Abortado"})
        finally:
            grbl._finalizar_operacao_home()
    try:
        grbl._preparar_estado_home()
        threading.Thread(target=_worker, daemon=True, name="home-xy-chaves").start()
    except Exception as exc:
        grbl.home_xy_estado.update({"ativo": False, "concluido": False, "erro": str(exc),
                                    "fase": "Home nao iniciado"})
        grbl._finalizar_operacao_home()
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


def processar_imagem_cinza_para_matriz(caminho_ou_pil, niveis_max=NIVEIS_MAX, *, nivel_min=1):
    """Quantiza luminancia em Z0 e nos niveis fisicos de nivel_min a niveis_max."""
    if Image is None:
        raise RuntimeError("Biblioteca Pillow indisponivel.")
    if type(niveis_max) is not int or type(nivel_min) is not int or not 1 <= nivel_min <= niveis_max <= NIVEIS_MAX:
        raise ValueError("Faixa de niveis invalida.")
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
    # Quantiza toda a luminancia em 0..quantidade; Z0 continua sendo fundo.
    pixels = np.asarray(amostra, dtype=np.uint16)
    quantidade = niveis_max - nivel_min + 1
    tons = (pixels * quantidade + 127) // 255
    matriz = np.where(tons > 0, tons + nivel_min - 1, 0).astype(np.uint8)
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
    linhas_gcode = [
        "G21 ; unidades em mm",
        "G90 ; posicionamento absoluto",
        "G54 ; SMARTV46_HOME_PINO_0_0; X negativo = X GRBL positivo; nao enviar diretamente ao GRBL",
    ] if pontos else []

    trajetoria_ui = []
    for x_i, y_i, nivel in pontos:
        x_mm, y_mm = indice_para_mm_fisico(x_i, y_i)
        idx_pino = max(0, min(len(PINOS_GPIO_Z) - 1, int(nivel) - 1))
        pino_bcm = PINOS_GPIO_Z[idx_pino]
        qtd_pulsos = obter_pulsos_para_nivel(nivel)

        linhas_gcode.append(
            f"G1 X{x_mm:.3f} Y{y_mm:.3f} F{FEED_RATE:.3f} ; pino_img=({x_i},{y_i}) nivel={nivel}"
        )
        linhas_gcode.append(
            f"Z{nivel} ; pino_img=({x_i},{y_i})"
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
_detalhe_operacao = ""
_geracao_operacao = 0
_paradas_em_curso = 0
_job_pausado = False


def reservar_operacao(tipo, *, preservar_abortamento=False, detalhe=""):
    """Reserva unica; nao limpa abortamento durante outro worker/parada."""
    global _tipo_operacao, _geracao_operacao, _job_pausado, _detalhe_operacao
    with _job_lock:
        if tipo is None or _tipo_operacao is not None or _paradas_em_curso:
            return False
        _geracao_operacao += 1
        _tipo_operacao = tipo
        _detalhe_operacao = str(detalhe)
        _job_pausado = False
        if not preservar_abortamento:
            abortar_job_evento.clear()
        return True


def liberar_operacao():
    global _tipo_operacao, _job_pausado, _detalhe_operacao
    with _job_lock:
        _tipo_operacao = None
        _detalhe_operacao = ""
        _job_pausado = False


def obter_estado_reserva():
    with _job_lock:
        return {"operacao": _tipo_operacao, "detalhe": _detalhe_operacao if _tipo_operacao else "",
                "paradas": _paradas_em_curso}


def motivo_maquina_ocupada():
    estado = obter_estado_reserva()
    nomes = {"conexao_inicial": "conexao inicial GRBL", "job": "plotagem/teste XY",
             "home": "Home XY", "manual": "comando manual", "manual_xy": "movimento manual XY",
             "prensa": "prensa (reset dos pinos)"}
    if estado["paradas"]:
        return "Parada GRBL em andamento; aguarde a finalizacao."
    tipo = estado["operacao"]
    if tipo is None:
        return "Operacao anterior terminou; solicite o comando novamente."
    return "Maquina ocupada: " + nomes.get(tipo, str(tipo)) + (
        " (" + estado["detalhe"] + ")" if estado["detalhe"] else "") + " em andamento."


def iniciar_solicitacao_parada():
    global _job_pausado, _paradas_em_curso
    with _job_lock:
        _paradas_em_curso += 1
        # Cancelamento antes de desfazer a pausa: quem le esses sinais sem
        # _job_lock (ex.: escrita aguardando pausa) nunca ve "sem pausa e sem
        # abortamento" e nao envia a linha retida logo antes do reset.
        abortar_job_evento.set()
        _job_pausado = False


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
}


def validar_janela_calibrada():
    return (True, "") if obter_indices_janela_plotagem() else (False,"Area sem centros de pinos.")


def analisar_gcode_hibrido(texto):
    """Interpreta e valida TODO o arquivo, sem mover a maquina."""
    if not isinstance(texto, str) or not texto.strip():
        raise ValueError("Arquivo G-code vazio.")
    if len(texto.encode("utf-8")) > 3_000_000:
        raise ValueError("Arquivo G-code excede 3 MB.")
    if "coordenadas LOGICAS Smart Matrix:" in texto:
        raise ValueError("G-code gerado com origem antiga. Recompile a imagem usando Home = primeiro pino (0,0).")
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
        if corpo in (*MODAIS_GRBL_XY_INDIVIDUAIS, MODAIS_GRBL_XY):
            bloco.update(tipo="config", comando=corpo)
        elif re.fullmatch(r"G0?4\s*P0(?:\.0+)?", corpo) or corpo in ("M3 S1000", "M3S1000", "M5"):
            continue  # marcadores legados sem efeito
        elif re.fullmatch(r"Z[1-8]", corpo):
            bloco.update(tipo="z", nivel=int(corpo[1:]))
        elif re.fullmatch(r"M42\s*P1", corpo):
            nivel_info = re.search(r"\bZ_LEVEL\s*=\s*([1-8])\b", comentario, re.I)
            if not nivel_info:
                raise ValueError(f"Linha {indice}: M42 requer comentario Z_LEVEL=1..8.")
            nivel = int(nivel_info.group(1))
            bloco.update(tipo="z", nivel=nivel)
            for chave, destino in (
                ("GPIO", "gpio"),  # tempos e pulsos antigos sao apenas comentarios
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
            # Minimo de 1 mm/min: feeds menores eram aceitos aqui e recusados
            # apos o arredondamento do G1, interrompendo o job no meio.
            if "F" in parametros and not (FEED_MIN_GCODE_MM_MIN <= parametros["F"] <= FEED_MAX_MM_MIN):
                raise ValueError(f"Linha {indice}: Feed deve estar entre {FEED_MIN_GCODE_MM_MIN:g} e {FEED_MAX_MM_MIN:g} mm/min.")
            if "X" not in parametros and "Y" not in parametros:
                raise ValueError(f"Linha {indice}: movimento sem X/Y.")
            bloco.update(tipo="xy", x=parametros.get("X"),
                         y=parametros.get("Y"), feed=parametros.get("F"), movimento=int(mov.group(1)))
            houve_xy = True

        if bloco["tipo"] == "z" and not houve_xy:
            raise ValueError(f"Linha {indice}: Z exige movimento XY anterior.")
        programa.append(bloco)

    if not programa or not any(item["tipo"] == "xy" for item in programa):
        raise ValueError("Arquivo sem movimentos XY.")
    return programa



def primeiro_deslocamento_programa(programa, posicao_inicial=None):
    """Primeiro XY em mm logicos, partindo da posicao informada ou do Home."""
    x, y = ponto_home_xy() if posicao_inicial is None else posicao_inicial
    for bloco in programa:
        if bloco["tipo"] == "xy":
            return [[x, y], [x if bloco["x"] is None else bloco["x"],
                             y if bloco["y"] is None else bloco["y"]]]
    return None


def gerar_preview_gcode_malha(programa, max_trechos=5000, posicao_inicial=None):
    """Previa SOMENTE visual do G-code importado, sem alterar a execucao.

    Cada bloco Z1..Z8 define a altura do pino no ultimo XY explicito,
    com conversao fisica pelo mesmo modelo bilinear dos quatro cantos.
    Linhas G0/G1 sao trajetoria visual, NUNCA pulsos de Z.
    """
    altura, largura = TAMANHO_MATRIZ
    matriz = [[0] * largura for _ in range(altura)]
    tracos = []
    pontos_z_continuos = []
    x, y = ponto_home_xy() if posicao_inicial is None else posicao_inicial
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
            if anterior is not None and movimentos_xy > 1 and len(tracos) < max_trechos and movimentos_xy % amostrar == 0:
                try:
                    p0 = posicao_na_grade(*anterior)
                    p1 = posicao_na_grade(x, y)
                except (ValueError, ZeroDivisionError):
                    continue
                if all(math.isfinite(v) for v in (*p0, *p1)):
                    tracos.append([p0[0], p0[1], p1[0], p1[1], bloco.get("movimento", 1)])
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
        "primeiro_deslocamento": primeiro_deslocamento_programa(programa, posicao_inicial),
        "pontos_z_continuos": pontos_z_continuos,
        "pinos_ativos": pinos_distintos,
        "acionamentos_z": z_comando,
        "acionamentos_z_visiveis": z_visivel,
        "movimentos_xy": movimentos_xy,
        "notas": notas,
    }


def validar_programa_antes_movimento(grbl, programa, status_confirmado=None):
    """Valida os blocos; reutiliza o Idle final da preparacao se ainda valido."""
    posicao = None
    leitura = grbl.capturar_posicao()
    st = status_confirmado
    if (not st or leitura.ultimo_status_raw != st
            or not grbl.posicao_trabalho_confirmada(leitura)):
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
        (ponto_home_xy(), PASSO_NOMINAL_MALHA_MM, TAMANHO_MATRIZ, XY_X_MIN,XY_X_MAX,XY_Y_MIN,XY_Y_MAX),
        bool(USAR_JANELA_PLOTAGEM),
        float(PLOT_X_MIN), float(PLOT_X_MAX), float(PLOT_Y_MIN), float(PLOT_Y_MAX),
        tuple(PINOS_GPIO_Z),
    )


@dataclass(frozen=True)
class ConfiguracaoExecucao:
    """Contrato imutavel do job, independente dos campos editaveis da interface.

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
    if assinatura_geometria_execucao() != snapshot.assinatura_geometria:
        raise RuntimeError("Geometria, janela ou pinos GPIO alterados apos preparar o trabalho. Execucao interrompida.")


def aguardar_apos_z(segundos):
    """Espera pos-Z antes do proximo XY. Pausa congela o relogio; abortar interrompe."""
    if segundos <= 0:
        return True
    fim = time.monotonic() + segundos
    while True:
        if operacao_cancelada():
            return False
        if _job_pausado:
            abortar_job_evento.wait(0.05)
            fim += 0.05
            continue
        restante = fim - time.monotonic()
        if restante <= 0:
            return True
        abortar_job_evento.wait(min(0.05, restante))


def executar_bloco_hibrido(grbl, bloco, contexto):
    """Executa instrucoes validadas, sem encaminhar Z/M42 ao GRBL."""
    tipo = bloco["tipo"]
    cfg_job = contexto.get("config_job")
    if cfg_job is None:
        cfg_job = capturar_snapshot_parametros_job()  # chamadas diretas sem job
    validar_snapshot_geometria_job(cfg_job)
    if tipo == "config":
        # O executor ja confirmou os modais fixos em preparar_grbl().
        # Os cabecalhos aceitos pelo parser nao alteram esse modo.
        if bloco["comando"] not in (*MODAIS_GRBL_XY_INDIVIDUAIS, MODAIS_GRBL_XY):
            raise RuntimeError("Configuracao modal fora do programa validado.")
        return
    if tipo == "xy":
        anterior = contexto.get("posicao_xy")
        if anterior is None:
            anterior = tuple(grbl.capturar_posicao().wpos[:2])
        x = anterior[0] if bloco["x"] is None else bloco["x"]
        y = anterior[1] if bloco["y"] is None else bloco["y"]
        feed = cfg_job.feed_rate if bloco["feed"] is None else bloco["feed"]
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
        if cfg_job.pausa_ms > 0 and abortar_job_evento.wait(cfg_job.pausa_ms / 1000.0):
            raise RuntimeError("Z interrompido durante pausa de assentamento.")
        if not aguardar_liberacao_z():
            raise RuntimeError("Z bloqueado por pausa/abortamento.")
        if not aguardar_liberacao_z():
            raise RuntimeError("Z interrompido antes do pulso.")
        nivel = int(bloco["nivel"])
        ok, info = acionar_eixo_z(
            nivel,
            pulsos_override=cfg_job.pulsos_por_nivel[nivel-1],
            on_ms_override=cfg_job.on_ms,
            off_ms_override=cfg_job.off_ms,
            alvo_xy=(x,y),
        )
        if not ok:
            raise RuntimeError("Falha no mecanismo Z: " + str(info.get("erro", "erro desconhecido")))
        _job_progresso.update({"nivel_z": bloco["nivel"],
                               "gpio_atual": info["pino_gpio"],
                               "pulsos_atuais": info["pulsos"]})
        # Z terminou: XY fica parado ate o cabecote subir/soltar o pino.
        if not aguardar_apos_z(float(cfg_job.espera_apos_z_ms) / 1000.0):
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
                 parametros_job=None,
                 nome_programa=None):
        self.grbl = grbl
        self.programa = copy.deepcopy(list(programa)) if programa is not None else []
        self.origem = origem
        self.config_job = ConfiguracaoExecucao.de_snapshot(
            parametros_job if parametros_job is not None else capturar_snapshot_parametros_job()
        )
        self.nome_programa = nome_programa or origem

    def validar_preflight_reservado(self):
        if not self.programa:
            return False
        try:
            validar_snapshot_geometria_job(self.config_job)
            if (hasattr(self.grbl, "capturar_posicao")
                    and not getattr(self.grbl, "modo_simulacao", False)
                    and not self.grbl.capturar_posicao().home_xy_referenciado):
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
            # Validacao integral uma unica vez no worker, apos preparar GRBL.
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
            if operacao_cancelada() or not self.validar_preflight_reservado() or operacao_cancelada():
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
        grbl = self.grbl
        programa = self.programa
        origem = self.origem
        config_job = self.config_job
        _job_progresso.update({
            "ativo": True, "pausado": False, "atual": 0, "total": len(programa),
            "inicio_ts": time.monotonic(), "nivel_z": 0,
            "origem": origem, "nome_programa": self.nome_programa,
            "parametros_job": {
                "feed_rate": config_job.feed_rate, "on_ms": config_job.on_ms,
                "off_ms": config_job.off_ms, "pausa_ms": config_job.pausa_ms,
                "pulsos_por_nivel": list(config_job.pulsos_por_nivel),
                "espera_apos_z_ms": config_job.espera_apos_z_ms,
            },
            "erro": "", "concluido": False,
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
            status_preparado = grbl.preparar_grbl()
            if not status_preparado:
                raise RuntimeError("GRBL nao ficou pronto; nenhum comando executado.")
            validar_programa_antes_movimento(grbl, programa, status_confirmado=status_preparado)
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
                "config_job": config_job,
            }
            for pos, bloco in enumerate(programa, 1):
                if operacao_cancelada():
                    raise RuntimeError("Execucao interrompida pelo operador.")
                while _job_pausado and not operacao_cancelada():
                    _job_progresso["pausado"] = True
                    time.sleep(0.05)
                if operacao_cancelada():
                    raise RuntimeError("Trabalho interrompido durante pausa.")
                _job_progresso["pausado"] = False
                _job_progresso["atual"] = pos
                try:
                    executar_bloco_hibrido(grbl, bloco, contexto)
                except Exception as exc:
                    raise RuntimeError(f"Linha {bloco['linha']}: {exc}") from exc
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
            if _job_progresso.get("concluido"):
                # Pausar depois do ultimo bloco nao tem o que pausar: libera o
                # Hold do GRBL (fila vazia) antes de liberar a reserva.
                grbl.liberar_hold_apos_operacao("job")
            if (MODO_Z_FISICO_HABILITADO or reles_z) and not bloquear_z_fisico("Operacao encerrada"):
                _job_progresso["concluido"] = False
                _job_progresso["erro"] = MSG_FALHA_DESLIGAR_Z
            _job_progresso.update({"ativo": False, "pausado": False, "nivel_z": 0})
            liberar_operacao()


def executar_job_gcode_em_background(grbl, programa, origem="gcode",
                                      parametros_job=None,
                                      nome_programa=None):
    """Interface compativel: ambos os tipos de trabalho usam MotorExecucaoGCode."""
    return MotorExecucaoGCode(
        grbl, programa, origem=origem,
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
    grid-template-columns: minmax(300px, 370px) minmax(0, 1fr);
    flex: 1;
    min-height: 0;
  }
  #tab-simulacao[hidden] { display:none; }
  .diag-grade { display:grid; grid-template-columns:1fr 1fr; gap:6px; }
  .diag-item { padding:7px; background:var(--bg-main); border-radius:6px; border:1px solid var(--border); font-size:11px; min-width:0; overflow-wrap:anywhere; }
  .diag-item small { display:block; color:var(--muted); margin-bottom:3px; }
  .diag-trafego { max-height:310px; overflow:auto; white-space:pre-wrap; overflow-wrap:anywhere; font:10px/1.5 monospace; background:var(--bg-main); padding:8px; border-radius:6px; border:1px solid var(--border); }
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
  .secao-operacao { display:flex; flex-direction:column; gap:8px; }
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
  .home-acoes { display:grid; grid-template-columns:repeat(3,minmax(0,1fr)); gap:6px; align-items:stretch; }
  .home-acoes .btn { white-space:normal; min-height:30px; }
  .prensa-acoes { display:grid; grid-template-columns: 2fr 1fr; gap:6px; margin-top:6px; }
  .prensa-acoes .btn { white-space:normal; min-height:30px; }
  .teste-feed-xy { display:grid; grid-template-columns:minmax(0,1.2fr) auto minmax(48px,1fr) auto; gap:5px; align-items:center; min-width:0; }
  .teste-feed-xy input { min-width:0; width:100%; }
  .teste-feed-xy label { font-size:10px; line-height:1.2; color:var(--muted); }
  .teste-feed-xy .btn { min-width:0; padding:6px 5px; font-size:10.5px; line-height:1.2; overflow-wrap:normal; }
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
  .gpio-grid { display: grid; grid-template-columns: repeat(4, 1fr); gap: 4px; margin-bottom: 6px; }
  .gpio-btn {
    padding: 5px 3px; font-size: 10.5px; border-radius: 5px;
    background: #0f3a36; border: 1px solid #14b8a6; color: #ccfbf1; cursor: pointer; font-weight: 700;
  }
  .pulsos-grid { display: grid; grid-template-columns: repeat(4, 1fr); gap: 3px; margin: 5px 0; }
  .pulsos-cell { text-align: center; font-size: 9.5px; color: var(--muted); }
  .pulsos-cell input { text-align: center; padding: 3px 2px; font-size: 11px; font-weight: 700; margin-top: 2px; }
  .right-panel {
    display: flex; flex-direction: column; padding: 10px; gap: 8px; min-height: 0; min-width: 0; overflow: hidden;
  }
  .top-bar { display: flex; justify-content: space-between; align-items: center; gap: 8px; flex-wrap: wrap; }
  .linha-status-trabalho { display:flex; align-items:center; justify-content:space-between; gap:8px; flex-wrap:wrap; min-width:0; flex-shrink:0; }
  #trabalho-atual { flex:1 1 140px; font-size:11px; color:#cbd5e1; overflow-wrap:anywhere; }
  .conexoes-usb { display:flex; align-items:center; justify-content:flex-end; gap:6px; flex-wrap:wrap; min-width:0; }
  .conexoes-usb label { font-size:11px; color:var(--text); white-space:nowrap; }
  .conexoes-usb select { width:160px; max-width:100%; min-width:0; }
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
        </div>
      </div>
    </div>


    <div class="card">
      <div class="card-title">Controle de plotagem</div>
      <div class="grid-4">
        <button class="btn btn-emerald" onclick="iniciarJob()">▶ Iniciar</button>
        <button class="btn btn-amber" onclick="acaoUGS('hold')">❚❚ Pausar</button>
        <button class="btn btn-sky" onclick="acaoUGS('resume')">▶‖ Retomar</button>
        <button class="btn btn-rose" onclick="acaoUGS('abort')" title="Interrompe plotagem ou jog; Home necessário apenas para nova plotagem.">■ Abortar</button>
      </div>

      <div class="home-acoes">
        <button id="btn-home-xy" class="btn btn-purple" onclick="homeAutomatico()" title="Início imediato: percurso livre, drivers alimentados e parada elétrica independente disponível. Busca X/Y, Z desligado.">⌂ Home XY</button>
        <button class="btn btn-amber" onclick="acaoUGS('unlock')">Desbloquear alarme</button>
        <button class="btn btn-rose" onclick="acaoUGS('soft_reset')">Reiniciar GRBL</button>
      </div>
      <div class="grid-2" style="margin:6px 0">
        <label style="font-size:11px;color:var(--muted)">Recuo X (mm)<input id="home-recuo-x" type="number" min="0.1" max="100" step="0.1" value="__HOME_RECUO_X__" style="width:100%" /></label>
        <label style="font-size:11px;color:var(--muted)">Recuo Y (mm)<input id="home-recuo-y" type="number" min="0.1" max="100" step="0.1" value="__HOME_RECUO_Y__" style="width:100%" /></label>
      </div>
      <div class="prensa-acoes">
        <button id="btn-prensa" class="btn btn-sky" onclick="acionarPrensa()" disabled title="Leva o cabeçote ao Home e nivela todos os pinos com a prensa. Abortar interrompe: a chapa sobe e o carro volta ao Home.">⤓ Resetar pinos (prensa)</button>
        <button class="btn" onclick="reconectarPrensa()" title="Reabre a USB do Arduino da prensa (reinicia o Arduino).">Reconectar prensa</button>
      </div>
      <div id="prensa-status" style="font-size:11px;color:var(--muted);margin-top:4px">Prensa: aguardando conexão…</div>

    </div>
    </div>
    <div class="conteudo-abas">
      <div id="aba-operacao" class="painel-aba" role="tabpanel" aria-label="Operação">
        <section class="secao-operacao" id="sec-area" aria-label="Área de plotagem">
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
        <button class="btn btn-emerald" style="white-space:nowrap;" onclick="aplicarJanelaPlotagem()">✓ Aplicar</button>
      </div>
      <div id="lbl-status-janela" hidden style="font-size:10px;color:#fbbf24;"></div>
    </div>


        </section>
        <section class="secao-operacao" id="sec-posicionamento" aria-label="Posicionamento XY">
    <!-- JOG MANUAL UGS & CALIBRACAO ZERO -->
    <div class="card">
      <div class="card-title">
        <span>Movimentação manual</span>
      </div>
      <div class="row" style="font-size:11px;margin-bottom:7px;">
        <span>Passo (mm):</span>
        <label><input type="radio" name="jog-step" value="3" checked>3</label>
        <label><input type="radio" name="jog-step" value="5">5</label>
        <label><input type="radio" name="jog-step" value="10">10</label>
      </div>
      <div style="font-size:10px;color:var(--muted);">Sem Home: jog relativo até 25 mm/eixo, velocidade até 120 mm/min. Confira o percurso livre.</div>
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
      </div>
    </div>
    <div class="card" style="border-color:#10b981;">
      <div class="card-title">Mover para coordenadas XY</div>
      <div class="row"><span>X</span><input type="number" id="v44-x" value="-170" step="0.1"><span>Y</span><input type="number" id="v44-y" value="120" step="0.1"><button class="btn btn-sky" onclick="irXY44()">Mover para XY</button></div>
    </div>
        </section>
        <section class="card teste-feed-xy" aria-label="Teste e velocidade XY">
          <button class="btn btn-sky" onclick="testarXY44()">Testar imagem somente XY</button>
          <label for="inp-feed">Velocidade XY<br><span>(mm/min)</span></label>
          <input type="number" id="inp-feed" value="900" step="0.001" min="50" max="20000">
          <button class="btn btn-emerald" onclick="salvarFeedXY()">Aplicar</button>
        </section>
        <section class="secao-operacao" id="sec-z" aria-label="Cabeçote Z">
    <div class="card">
      <div class="card-title">Cabeçote Z</div>
      <div id="estado-modo-z" style="font-size:10px;color:var(--accent);margin-bottom:6px;">Cabeçote Z em repouso</div>
      <div style="font-size:11px;font-weight:600;margin:6px 0;">Teste elétrico individual</div>
      <div class="gpio-grid">
        <button class="gpio-btn" title="GPIO 5 — teste elétrico isolado. Desligue fisicamente a alimentação dos atuadores antes de testar." onclick="testarNivelZ(1)">Z1</button>
        <button class="gpio-btn" title="GPIO 6 — teste elétrico isolado. Desligue fisicamente a alimentação dos atuadores antes de testar." onclick="testarNivelZ(2)">Z2</button>
        <button class="gpio-btn" title="GPIO 16 — teste elétrico isolado. Desligue fisicamente a alimentação dos atuadores antes de testar." onclick="testarNivelZ(3)">Z3</button>
        <button class="gpio-btn" title="GPIO 27 — teste elétrico isolado. Desligue fisicamente a alimentação dos atuadores antes de testar." onclick="testarNivelZ(4)">Z4</button>
        <button class="gpio-btn" title="GPIO 23 — teste elétrico isolado. Desligue fisicamente a alimentação dos atuadores antes de testar." onclick="testarNivelZ(5)">Z5</button>
        <button class="gpio-btn" title="GPIO 17 — teste elétrico isolado. Desligue fisicamente a alimentação dos atuadores antes de testar." onclick="testarNivelZ(6)">Z6</button>
        <button class="gpio-btn" title="GPIO 24 — teste elétrico isolado. Desligue fisicamente a alimentação dos atuadores antes de testar." onclick="testarNivelZ(7)">Z7</button>
        <button class="gpio-btn" title="GPIO 25 — teste elétrico isolado. Desligue fisicamente a alimentação dos atuadores antes de testar." onclick="testarNivelZ(8)">Z8</button>
      </div>
      <button class="btn" style="width:100%;background:#581c87;border-color:#a855f7;" onclick="acaoUGS('seq_cabecote')" title="Teste físico Z usando os pulsos configurados. Confira a folga do cabeçote.">Testar sequência Z1–Z8</button>
      <div style="font-size:11px;font-weight:600;margin:12px 0 6px;">Tempos de acionamento</div>
      <div style="display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:5px;">
        <label style="font-size:10px;">Ligado (ms)<input style="width:100%;" type="number" id="inp-on-ms" value="10" step="1" min="1" max="2000"></label>
        <label style="font-size:10px;">Desligado (ms)<input style="width:100%;" type="number" id="inp-off-ms" value="10" step="1" min="0" max="2000"></label>
        <label style="font-size:10px;">Pausa antes (ms)<input style="width:100%;" type="number" id="inp-pausa-ms" value="10" step="1" min="0" max="2000"></label>
      </div>
      <div style="font-size:11px;font-weight:600;margin-top:12px;">Pulsos por nível</div>
      <div class="pulsos-grid">
        <label class="pulsos-cell">Z1<input type="number" id="p-nv-1" value="1" min="1" max="50" step="1"></label>
        <label class="pulsos-cell">Z2<input type="number" id="p-nv-2" value="2" min="1" max="50" step="1"></label>
        <label class="pulsos-cell">Z3<input type="number" id="p-nv-3" value="3" min="1" max="50" step="1"></label>
        <label class="pulsos-cell">Z4<input type="number" id="p-nv-4" value="4" min="1" max="50" step="1"></label>
        <label class="pulsos-cell">Z5<input type="number" id="p-nv-5" value="5" min="1" max="50" step="1"></label>
        <label class="pulsos-cell">Z6<input type="number" id="p-nv-6" value="6" min="1" max="50" step="1"></label>
        <label class="pulsos-cell">Z7<input type="number" id="p-nv-7" value="7" min="1" max="50" step="1"></label>
        <label class="pulsos-cell">Z8<input type="number" id="p-nv-8" value="8" min="1" max="50" step="1"></label>
      </div>
      <button class="btn btn-emerald" style="width:100%;margin-top:4px;" onclick="salvarConfigCabecote()">Aplicar parâmetros Z</button>
    </div>
        </section>
      </div>
      <div id="aba-simulacao" class="painel-aba" role="tabpanel" aria-labelledby="tab-simulacao" hidden>
        <div id="diag-fisico" hidden>
          <div class="card">
            <div class="card-title">Diagnóstico físico XY</div>
            <div style="font-size:11px;color:var(--muted)">Teste individual antes do Home. Sentidos nativos GRBL (X−/Y− são os sentidos de busca). Distância comandada, não medida.</div>
            <div class="grid-2">
              <div><label for="diag-distancia">Distância por eixo (mm)</label><select id="diag-distancia"><option value="0.5">0,5</option><option value="1" selected>1</option><option value="2">2</option><option value="10">10 (um eixo)</option></select></div>
              <div><label for="diag-feed">Velocidade (mm/min)</label><select id="diag-feed"><option value="30">30</option><option value="60" selected>60</option><option value="120">120</option></select></div>
            </div>
            <label style="display:flex;align-items:flex-start;gap:6px;font-size:11px;margin:8px 0">
              <input type="checkbox" id="diag-fisico-confirmacao" style="width:auto;flex-shrink:0">
              <span>Confirmo Z isolado, cabeçote longe das extremidades, percurso livre com folga maior que a distância selecionada, pessoas afastadas e emergência elétrica independente testada e ao alcance. Confirmar antes de cada teste.</span>
            </label>
            <div class="grid-2" id="diag-fisico-botoes">
              <button class="btn" onclick="testarFisicoXY('X-')">X−</button>
              <button class="btn" onclick="testarFisicoXY('X+')">X+</button>
              <button class="btn" onclick="testarFisicoXY('Y-')">Y−</button>
              <button class="btn" onclick="testarFisicoXY('Y+')">Y+</button>
              <button class="btn" onclick="testarFisicoXY('XY-')">X− Y−</button>
              <button class="btn" onclick="testarFisicoXY('XY+')">X+ Y+</button>
            </div>
            <button class="btn btn-amber" style="width:100%;margin-top:6px" onclick="pararDiagnosticoFisico()">■ Parar movimento</button>
            <div id="diag-fisico-tentativa" role="status" style="font-size:11px;margin-top:6px">Nenhuma tentativa nesta página.</div>
            <div id="diag-fisico-resultado" role="status" style="font-size:11px;margin-top:4px">Aguardando teste.</div>
            <div id="diag-fisico-parada" role="status" style="font-size:11px;margin-top:4px;color:var(--amber)"></div>
          </div>
        </div>
        <div id="diag-virtual" hidden>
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
        <label class="btn" style="cursor:pointer;" title="Sem IA: preto = Z0 (ignorado), branco = Z8; use o seletor de 6 ou 8 tons.">
          ⬆ Carregar imagem em tons de cinza
          <input type="file" id="inp-file-cinza" accept="image/*" style="display:none;" onchange="enviarImagemIA(this, 'cinza')">
        </label>
        <label style="display:flex;gap:5px;align-items:center;font-size:10px;">
          <span id="lbl-niveis-cinza">Tons de cinza:</span>
          <select id="sel-niveis-cinza" style="width:150px;" onchange="reprocessarNiveisCinza()" aria-label="Tons de cinza sem IA">
            <option value="8">8 tons (Z1–Z8)</option>
            <option value="6">6 tons (Z3–Z8)</option>
          </select>
        </label>
        <label class="btn btn-sky" style="cursor:pointer;" title="Importe XY logico (X negativo, Y positivo); conversao ao GRBL automatica; Z aos GPIOs">
          ⬆ Importar G-code logico XY + Z
          <input type="file" id="inp-file-gcode" accept=".gcode,.nc,.tap,.txt" style="display:none;" onchange="importarGcodeHibrido(this)">
        </label>
        <label style="display:flex;gap:5px;align-items:center;font-size:10px;">
          <span id="lbl-profundidade-ia">Próxima IA:</span>
          <select id="sel-profundidade" style="width:135px;" onchange="reprocessarProfundidade()" aria-label="Profundidade da imagem IA">
            <option value="distancia">Distância EDT</option>
            <option value="luminancia">Luminância</option>
            <option value="binario">Binário (Z8)</option>
          </select>
        </label>
      </div>
    </div>
    <div class="linha-status-trabalho">
      <div id="trabalho-atual" role="status">Nenhum trabalho carregado</div>
      <div class="conexoes-usb">
        <label for="sel-porta-grbl">Conexões USB</label>
        <span id="status-porta-pill" style="color:var(--muted);font-size:11px;">Aguardando status</span>
        <select id="sel-porta-grbl">
          <option value="/dev/ttyACM0" selected>GRBL: /dev/ttyACM0</option>
          <option value="/dev/ttyACM1">GRBL: /dev/ttyACM1</option>
          <option value="/dev/ttyUSB0">GRBL: /dev/ttyUSB0</option>
        </select>
        <button class="btn btn-sky" onclick="conectarPortas()" style="white-space:nowrap;">↻ Conectar</button>
      </div>
    </div>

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
        <div id="mapa-cabecote" style="display:flex;align-items:center;gap:7px;padding:4px 8px;font-size:11px;color:#cbd5e1;">
          <span style="color:#f8fafc;font-size:18px;line-height:1" aria-hidden="true">⊕</span><span id="mapa-cabecote-pos">Cabeçote: posição indisponível</span>
        </div>
        <div class="canvas-wrap">
          <canvas id="canvas-matriz" width="620" height="620"></canvas>
        </div>
        <div id="preview-gcode-info" style="display:none;font-size:11px;line-height:1.5;color:#cbd5e1;padding:6px 8px;white-space:normal;"></div>
      </div>

      <div class="card historico-card">
        <div class="card-title">
          <span>Histórico de operações</span>
          <button class="btn" style="padding:3px 6px;font-size:10px;" onclick="abrirModal('modal-terminal')">Abrir Terminal G-CODE</button>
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
      <div class="log-box" id="term-historico" style="height:280px;font-size:11.5px;"></div>
      <div class="row">
        <input type="text" id="inp-cmd-term" placeholder="Digite qualquer comando G-Code, GRBL ($3=1, $100=80) ou comando interno..." onkeydown="if(event.key==='Enter') enviarCmdTerminal()">
        <button id="btn-enviar-term" class="btn btn-emerald" style="white-space:nowrap;" onclick="enviarCmdTerminal()">Enviar ⏎</button>
      </div>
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
let primeiroDeslocamento = null;
let imagemIAAtiva = false;
let imagemCinzaAtiva = false;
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
  if (!tab || !document.getElementById('aba-simulacao')) return;
  const fisico = st.diagnostico_fisico_disponivel === true;
  document.getElementById('diag-fisico').hidden = !fisico;
  if (!fisico || st.serial_sincronizada !== true) document.getElementById('diag-fisico-confirmacao').checked = false;
  document.getElementById('diag-virtual').hidden = !d;
  tab.hidden = !d && !fisico;
  if (!d) {
    ultimoDiag = null;
    if (tab.hidden && tab.classList.contains('active')) abrirAba('operacao');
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
let diagFisicoEmCurso = false;
let diagFisicoParando = false;
function atualizarControlesDiagFisico() {
  const ocupado = diagFisicoEmCurso || diagFisicoParando;
  document.querySelectorAll('#diag-fisico-botoes button').forEach(b => b.disabled = ocupado);
  for (const id of ['diag-fisico-confirmacao','diag-distancia','diag-feed'])
    document.getElementById(id).disabled = ocupado;
}
async function testarFisicoXY(direcao) {
  const distancia = Number(document.getElementById('diag-distancia').value);
  const feed = Number(document.getElementById('diag-feed').value);
  const resultado = document.getElementById('diag-fisico-resultado');
  const confirmacao = document.getElementById('diag-fisico-confirmacao');
  document.getElementById('diag-fisico-tentativa').textContent =
    new Date().toLocaleTimeString('pt-BR') + ' | ' + direcao + ' | ' + distancia + ' mm | F' + feed;
  resultado.textContent = 'Verificando solicitação...';
  if (diagFisicoEmCurso || diagFisicoParando) {
    resultado.textContent = 'Bloqueado: outra solicitação está em andamento.'; return;
  }
  if (document.getElementById('diag-fisico').hidden) {
    confirmacao.checked = false;
    resultado.textContent = 'Bloqueado: diagnóstico físico indisponível.'; return;
  }
  if (!confirmacao.checked) {
    resultado.textContent = 'Não enviado: marque a confirmação de segurança antes do teste.'; return;
  }
  confirmacao.checked = false;
  if (distancia === 10 && (direcao.startsWith('XY') || feed > 60)) {
    resultado.textContent = 'Não enviado: 10 mm exige um único eixo e velocidade de 30 ou 60 mm/min.'; return;
  }
  diagFisicoEmCurso = true;
  atualizarControlesDiagFisico();
  document.getElementById('diag-fisico-parada').textContent = '';
  resultado.textContent = 'Solicitação enviada ao servidor. Aguardando validação e resultado do GRBL.';
  try {
    const r = await apiPost('diagnostico_fisico_xy', {direcao, distancia, feed, seguranca_confirmada:true});
    resultado.textContent = r.ok
      ? 'Concluído: ' + r.mensagem + ' MPos ΔX/Y: ' + r.delta_mpos.map(v=>v.toFixed(3)).join(' / ') + ' mm.'
      : 'Rejeitado ou interrompido: ' + (r.erro || 'Sem detalhe do servidor.');
  } catch(e) {
    resultado.textContent = 'Sem resposta do servidor. Não repita automaticamente; use a parada física e confirme repouso.';
  } finally {
    diagFisicoEmCurso = false;
    atualizarControlesDiagFisico();
    atualizarStatus();
  }
}
async function pararDiagnosticoFisico() {
  document.getElementById('diag-fisico-confirmacao').checked = false;
  const estado = document.getElementById('diag-fisico-parada');
  if (diagFisicoParando) return;
  diagFisicoParando = true;
  atualizarControlesDiagFisico();
  estado.textContent = 'Parada serial solicitada; confirme a parada física.';
  try {
    const r = await apiPost('ugs_cmd', {cmd:'abort'});
    estado.textContent = r.ok ? r.mensagem : (r.erro || 'Falha na parada USB: use a emergência física.');
  } catch(e) {
    estado.textContent = 'Sem confirmação USB: USE A EMERGÊNCIA FÍSICA.';
  } finally {
    diagFisicoParando = false;
    atualizarControlesDiagFisico();
    atualizarStatus();
  }
}

function abrirAba(id) {
  if (id === 'simulacao') return;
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
    plot_x_min: lerNumeroInput('inp-plot-xmin', -211.6),
    plot_x_max: lerNumeroInput('inp-plot-xmax', -124),
    plot_y_min: lerNumeroInput('inp-plot-ymin', 44.7),
    plot_y_max: lerNumeroInput('inp-plot-ymax', 177.7)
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
  return sel ? parseFloat(sel.value) : 3;
}

async function jog(dxSign, dySign) {
  const passo = obterPassoJog();
  const resp = await apiPost('jog', { dx: dxSign * passo, dy: dySign * passo });
  if (!resp.ok) alert(resp.erro || 'Jog bloqueado; confira estado GRBL e logs.');
  atualizarStatus();
}

async function acaoUGS(tipo) {
  if (tipo === 'abort' || tipo === 'soft_reset') {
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
  const testeZ = tipo === 'seq_cabecote' || tipo === 'teste_t';
  if (testeZ) {
    if (testeZEmCurso || !confirm('Cabeçote livre, ninguém na área de acionamento e parada elétrica disponível?')) return;
    return executarTesteZ('ugs_cmd',{cmd:tipo,seguranca_confirmada:true},'Teste sequência Z');
  }
  const resp = await apiPost('ugs_cmd', { cmd: tipo, seguranca_confirmada: testeZ });
  if (!resp.ok) alert(resp.erro || 'Comando nao executado.');
  atualizarStatus();
}

let prensaPedidoEmCurso = false;
let prensaPorta = '';
async function acionarPrensa() {
  if (prensaPedidoEmCurso) return;
  if (!confirm('Nivelar todos os pinos com a prensa? O cabeçote vai para o Home e a imagem atual será desfeita.')) return;
  prensaPedidoEmCurso = true;
  try {
    const resp = await apiPost('prensa_iniciar');
    if (!resp.ok) alert(resp.erro || 'Prensa não iniciada.');
  } catch(e) { alert('Falha de comunicação ao acionar a prensa.'); }
  finally { prensaPedidoEmCurso = false; atualizarStatus(); }
}
async function reconectarPrensa() {
  const resp = await apiPost('prensa_conectar', { porta: prensaPorta });
  if (!resp.ok) alert(resp.erro || 'Prensa não conectada.');
  atualizarStatus();
}
function renderPrensa(st) {
  const p = st.prensa, caixa = document.getElementById('prensa-status'), botao = document.getElementById('btn-prensa');
  if (!caixa || !botao) return;
  if (!p) { caixa.textContent = 'Prensa: não configurada.'; botao.disabled = true; return; }
  prensaPorta = p.porta || prensaPorta;
  const porta = p.simulada ? 'simulada' : (p.porta || '—');
  let texto;
  if (p.em_ciclo) {
    const ciclo = p.total ? ` · ciclo ${p.ciclo} de ${p.total}` : '';
    texto = `Prensa (${porta}): ${p.fase === 'abortando' ? 'abortando' : 'em ciclo'}${ciclo}${p.etapa ? ' · ' + p.etapa : ''}${p.tempo_s != null ? ' · ' + Math.round(p.tempo_s) + ' s' : ''}`;
  } else if (st.reserva && st.reserva.operacao === 'prensa') {
    texto = `Prensa (${porta}): ${p.etapa || 'preparando'}…`;
  } else if (!p.conectada) {
    texto = `Prensa (${porta}): desconectada${p.erro ? ' — ' + p.erro : ''}`;
  } else {
    const nomes = {concluido: 'último ciclo concluído', abortado: 'último ciclo abortado', falha: 'último ciclo com falha'};
    texto = `Prensa (${porta}): pronta${p.resultado ? ' · ' + nomes[p.resultado] : ''}${p.erro ? ' — ' + p.erro : ''}`;
  }
  caixa.textContent = texto;
  caixa.style.color = p.erro ? '#fbbf24' : 'var(--muted)';
  botao.disabled = !p.conectada || !p.pronta || p.em_ciclo || !!(st.reserva && st.reserva.operacao);
}

let homePedidoEmCurso = false;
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
  } catch(e) { alert('Falha de comunicação ao solicitar Home. Verifique o estado antes de tentar novamente.'); }
  finally { homePedidoEmCurso = false; atualizarStatus(); }
}
async function irXY44(){
  const x=Number.parseFloat(document.getElementById('v44-x').value),y=Number.parseFloat(document.getElementById('v44-y').value);
  if(!Number.isFinite(x)||!Number.isFinite(y)){alert('Informe X e Y.');return;}
  if(!confirm(`Mover XY para X${x} Y${y}, com Z desligado? Confirme caminho livre.`))return;
  const r=await apiPost('ir_xy_mm',{x,y}); if(!r.ok)alert(r.erro); atualizarStatus();
}
async function testarXY44(){
  if(!confirm('Percorrer a imagem sem pulsos Z, a F100? Confirme caminho livre e parada fisica.'))return;
  const r=await apiPost('testar_trajetoria_xy',{});if(!r.ok)alert(r.erro);atualizarStatus();
}

let testeZEmCurso = false;
let textoTesteZ = '';
function atualizarBotoesTesteZ(ocupado) {
  document.querySelectorAll('#sec-z .gpio-btn, #sec-z button[onclick*="seq_cabecote"]').forEach(b => b.disabled = ocupado);
}
async function executarTesteZ(acao, dados, descricao) {
  if (testeZEmCurso) return;
  testeZEmCurso = true;
  textoTesteZ = descricao + ' — aguardando repouso XY / execução';
  atualizarBotoesTesteZ(true);
  document.getElementById('estado-modo-z').textContent = textoTesteZ;
  try {
    const r = await apiPost(acao,dados);
    if (!r.ok) alert('Falha no acionamento Z: ' + ((r.info && r.info.erro) || r.erro || 'consulte os logs'));
  } catch (e) {
    alert('Sem confirmação do teste Z. Verifique o estado antes de repetir.');
  } finally {
    testeZEmCurso = false;
    textoTesteZ = '';
    atualizarBotoesTesteZ(false);
    atualizarStatus();
  }
}
async function testarNivelZ(nv) {
  if (testeZEmCurso) return;
  await executarTesteZ('testar_gpio_isolado',{nivel:nv},'Teste Z'+nv);
}

async function salvarConfigCabecote() {
  const pulsos = Array.from({length:8}, (_,i) => document.getElementById('p-nv-' + (i+1)).valueAsNumber);
  const on_ms = document.getElementById('inp-on-ms').valueAsNumber;
  const off_ms = document.getElementById('inp-off-ms').valueAsNumber;
  const pausa_ms = document.getElementById('inp-pausa-ms').valueAsNumber;
  if (!pulsos.every(v=>Number.isInteger(v)&&v>=1&&v<=50) ||
      !Number.isFinite(on_ms)||on_ms<1||on_ms>2000 ||
      ![off_ms,pausa_ms].every(v=>Number.isFinite(v)&&v>=0&&v<=2000)) {
    alert('Confira os tempos e a quantidade de pulsos.'); return;
  }
  const resp = await apiPost('config_cabecote', { on_ms, off_ms, pausa_ms, pulsos_por_nivel: pulsos });
  if (!resp.ok) { alert(resp.erro || 'Parametros Z invalidos'); return; }
  await carregarEstadoInicial();
}

async function salvarFeedXY() {
  const feed = document.getElementById('inp-feed').valueAsNumber;
  if (!Number.isFinite(feed)||feed<50||feed>20000) { alert('Informe o Feed entre 50 e 20000 mm/min.'); return; }
  const resp = await apiPost('config_feed_xy', {feed});
  if (!resp.ok) { alert(resp.erro || 'Feed invalido'); return; }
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

async function reprocessarProfundidade() {
  const modo = document.getElementById('sel-profundidade').value;
  if (!imagemIAAtiva) return; // prepara a proxima imagem IA, sem alterar o trabalho atual
  const resp = await apiPost('mudar_profundidade', { modo });
  if (!resp.ok) { alert(resp.erro || 'Nao foi possivel reprocessar.'); return; }
  await carregarEstadoInicial();
}

async function reprocessarNiveisCinza() {
  const niveis_cinza = Number(document.getElementById('sel-niveis-cinza').value);
  if (!imagemCinzaAtiva) return; // prepara a proxima imagem em cinza
  const resp = await apiPost('mudar_niveis_cinza', { niveis_cinza });
  if (!resp.ok) alert(resp.erro || 'Nao foi possivel reprocessar os tons de cinza.');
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
  const resp = await apiPost('carregar_gcode', { nome: arquivo.name, conteudo: texto });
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
    const niveis_cinza = Number(document.getElementById('sel-niveis-cinza').value);
    const resp = await apiPost('upload_imagem', { imagem_b64: e.target.result, modo_profundidade: modo, niveis_cinza, processamento, nome: arquivo.name });
    if (!resp.ok) { alert(resp.erro || 'Falha ao carregar imagem.'); return; }
    await carregarEstadoInicial();
  };
  reader.onerror = () => alert('Nao foi possivel ler a imagem.');
  reader.readAsDataURL(arquivo);
}

let comandoTerminalEmCurso = false;
async function enviarCmdTerminal() {
  const inp = document.getElementById('inp-cmd-term');
  const btn = document.getElementById('btn-enviar-term');
  const cmd = inp.value.trim();
  if (!cmd || comandoTerminalEmCurso) return;
  comandoTerminalEmCurso = true;
  btn.disabled = true;
  btn.textContent = 'Executando…';
  inp.value = '';
  try {
    const r = await apiPost('terminal_cmd', { cmd });
    if (!r.ok) {
      if (!inp.value) inp.value = cmd;
      alert(r.erro || r.resp || 'Erro no terminal integrado.');
    }
    if (r.historico) {
      const box = document.getElementById('term-historico');
      box.textContent = r.historico.slice().reverse().map(h => `[${h.hora}] (${h.dir}) ${h.msg}`).join('\n');
      box.scrollTop = box.scrollHeight;
    }
  } catch (e) {
    if (!inp.value) inp.value = cmd;
    alert('Sem confirmação do terminal. Confira o resultado antes de reenviar.');
  } finally {
    comandoTerminalEmCurso = false;
    btn.disabled = false;
    btn.textContent = 'Enviar ⏎';
  }
  await carregarEstadoInicial();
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

  // A posição do cabeçote também deve aparecer sem imagem carregada.
  const rows = estadoMatriz?.length || 100;
  const cols = estadoMatriz?.[0]?.length || 100;
  atualizarLegendaCabecote();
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
          const nv = estadoMatriz?.[y]?.[x] || 0;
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

    // Home (0,0) e o primeiro centro da grade.
    const [gx, gy] = configCoord.grade_top_left || [-297, 297];
    const passo = configCoord.passo_nominal_mm || 3;
    const projetar = (x,y) => [pad + ((x-gx)/passo+0.5)*cellW, pad + ((gy-y)/passo+0.5)*cellH];
    desenharPrimeiroDeslocamento(ctx, projetar);
    const [hx,hy] = projetar(...(configCoord.ponto_home_xy || [0,0]));
    ctx.save();
    ctx.fillStyle = '#fbbf24';
    ctx.fillRect(hx-3, hy-3, 6, 6);
    ctx.font = 'bold 11px monospace';
    ctx.textAlign = 'right';
    ctx.fillText('Home / pino (0,0)', Math.min(W-8,hx-8), Math.min(H-22,hy-12));
    ctx.restore();
    if (posCabecote.valido) {
      const [cx,cy] = projetar(posCabecote.x_mm,posCabecote.y_mm);
      desenharCabecote(ctx, cx, cy);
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
        const nv=estadoMatriz?.[y]?.[x] || 0;
        if (nv>0) desenharPino(x,y,nv);
      }
    }
    const [gx,gy] = configCoord.grade_top_left || [-297,297];
    const passo = configCoord.passo_nominal_mm || 3;
    const isoXY = (x,y) => {
      const col=(x-gx)/passo, lin=(gy-y)/passo;
      return [cx0+(col-lin)*scale,cy0+(col+lin)*(scale*0.52)];
    };
    desenharPrimeiroDeslocamento(ctx, isoXY);
    const [hx,hy] = isoXY(...(configCoord.ponto_home_xy || [0,0]));
    ctx.fillStyle='#fbbf24';ctx.fillRect(hx-3,hy-3,6,6);
    ctx.font='11px monospace';ctx.fillText('Home / pino (0,0)',hx+8,hy+14);
    if (posCabecote.valido) {
      const [cx,cy]=isoXY(posCabecote.x_mm,posCabecote.y_mm);
      desenharCabecote(ctx, cx, cy);
    }
  }
}

function atualizarLegendaCabecote() {
  const el = document.getElementById('mapa-cabecote-pos');
  if (!el) return;
  const valido = posCabecote.valido && [posCabecote.x_mm,posCabecote.y_mm].every(Number.isFinite);
  el.textContent = valido
    ? 'Cabeçote ' + (posCabecote.simulado ? '(simulado)' : '(GRBL)') +
      ': X ' + posCabecote.x_mm.toFixed(2) + ' mm · Y ' + posCabecote.y_mm.toFixed(2) + ' mm'
    : 'Cabeçote: posição indisponível · ' + (posCabecote.motivo || 'aguardando leitura');
  el.style.color = valido ? '#f8fafc' : '#fbbf24';
}

function desenharCabecote(ctx, cx, cy) {
  if (![cx,cy].every(Number.isFinite)) return;
  const W = ctx.canvas.width, H = ctx.canvas.height;
  if (cx < 0 || cy < 0 || cx > W || cy > H) {
    const el = document.getElementById('mapa-cabecote-pos');
    if (el) el.textContent += ' · fora do visor';
    return;
  }
  // Desenha a mira na coordenada reportada, sem snap nem clamp.
  ctx.save();
  ctx.translate(cx,cy);
  ctx.setLineDash([]);
  ctx.beginPath();
  ctx.arc(0,0,10,0,Math.PI*2);
  ctx.moveTo(-17,0);ctx.lineTo(-5,0);
  ctx.moveTo(5,0);ctx.lineTo(17,0);
  ctx.moveTo(0,-17);ctx.lineTo(0,-5);
  ctx.moveTo(0,5);ctx.lineTo(0,17);
  ctx.strokeStyle='#070b16';ctx.lineWidth=6;ctx.stroke();
  ctx.strokeStyle='#f8fafc';ctx.lineWidth=2.5;ctx.stroke();
  ctx.beginPath();ctx.arc(0,0,3,0,Math.PI*2);
  ctx.fillStyle='#f8fafc';ctx.fill();
  ctx.restore();
}

function desenharPrimeiroDeslocamento(ctx, projetar) {
  if (!Array.isArray(primeiroDeslocamento) || primeiroDeslocamento.length !== 2) return;
  const [a,b] = primeiroDeslocamento.map(p => projetar(...p));
  if (![...a,...b].every(Number.isFinite) || Math.hypot(b[0]-a[0],b[1]-a[1]) < 1) return;
  ctx.save(); ctx.strokeStyle='#fbbf24'; ctx.lineWidth=1.6; ctx.setLineDash([5,4]);
  ctx.beginPath(); ctx.moveTo(...a); ctx.lineTo(...b); ctx.stroke(); ctx.setLineDash([]);
  ctx.beginPath(); ctx.arc(...b,3,0,Math.PI*2); ctx.stroke(); ctx.restore();
}
async function carregarEstadoInicial() {
  const res = await fetch('/api/matrix');
  const d = await res.json();
  if (Number.isFinite(d.feed_rate)) document.getElementById('inp-feed').value = d.feed_rate;
  if (d.config_z) {
    const z = d.config_z;
    document.getElementById('inp-on-ms').value = z.z_on_ms;
    document.getElementById('inp-off-ms').value = z.z_off_ms;
    document.getElementById('inp-pausa-ms').value = z.pausa_z_ms;
    for (let i=1;i<=8;i++) document.getElementById('p-nv-'+i).value = z.pulsos_por_nivel[i-1];
  }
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
    if (d.coord.plot_x_min !== undefined) document.getElementById('inp-plot-xmin').value = d.coord.plot_x_min;
    if (d.coord.plot_x_max !== undefined) document.getElementById('inp-plot-xmax').value = d.coord.plot_x_max;
    if (d.coord.plot_y_min !== undefined) document.getElementById('inp-plot-ymin').value = d.coord.plot_y_min;
    if (d.coord.plot_y_max !== undefined) document.getElementById('inp-plot-ymax').value = d.coord.plot_y_max;
    const lblJ = document.getElementById('lbl-status-janela');
    const janelaInvalida = d.coord.usar_janela_plotagem && !d.coord.janela_indices;
    lblJ.hidden = !janelaInvalida;
    lblJ.textContent = janelaInvalida ? '⚠ 0 pinos nessa janela! Confira os limites Z.' : '';
  }
  const cinzaDireto = d.imagem_cinza_direta === true;
  imagemCinzaAtiva = fonteJobAtiva === 'matriz' && d.imagem_cinza_ativa === true;
  const seletorCinza = document.getElementById('sel-niveis-cinza');
  if (imagemCinzaAtiva && [6,8].includes(d.niveis_cinza)) seletorCinza.value = String(d.niveis_cinza);
  seletorCinza.title = imagemCinzaAtiva ? 'Reprocessar a imagem atual; Z0 permanece fundo.' : 'Escolher os tons da próxima imagem em cinza; o trabalho atual não muda.';
  const seletorProf = document.getElementById('sel-profundidade');
  imagemIAAtiva = fonteJobAtiva === 'matriz' && d.imagem_ia_ativa === true;
  seletorProf.disabled = false;
  if (imagemIAAtiva && ['distancia','luminancia','binario'].includes(d.modo_profundidade_ia)) seletorProf.value = d.modo_profundidade_ia;
  document.getElementById('lbl-profundidade-ia').textContent = imagemIAAtiva ? 'Prof. IA:' : 'Próxima IA:';
  seletorProf.title = imagemIAAtiva ? 'Reprocessar a imagem IA atual.' : 'Escolher o modo da próxima imagem IA; o trabalho atual não muda.';
  primeiroDeslocamento = d.primeiro_deslocamento || null;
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
    titulo.textContent = cinzaDireto ? 'Mapa Tátil 2D/3D — ' + (d.niveis_cinza === 6 ? '6 tons (Z3–Z8)' : '8 tons (Z1–Z8)') + ' sem IA' : 'Mapa Tátil 2D/3D — Matriz 100 × 100';
  }
  if (primeiroDeslocamento) {
    info.style.display = 'block';
    info.textContent += (info.textContent ? ' ' : '') + 'Tracejado amarelo: primeiro deslocamento previsto, sem Z (partida ' + (d.partida_previa_confirmada ? 'reportada ao carregar a prévia' : 'Home estimado') + ').';
  }
  linhasGcodeAtual = Array.isArray(d.gcode) ? d.gcode : [];
  if (document.getElementById('modal-gcode').classList.contains('open')) atualizarVisualizacaoGcode();
  document.getElementById('badge-qtd-pinos').textContent = previaGcode
    ? String(previaGcode.pinos_ativos) + ' pinos no G-code'
    : String(d.pinos_ativos || 0) + ' pinos';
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
    renderPrensa(st);
    const posicaoValida = st.posicao_valida === true && Array.isArray(st.wpos)
      && st.wpos.slice(0,2).length === 2 && st.wpos.slice(0,2).every(Number.isFinite);
    const textoXY = i => posicaoValida ? st.wpos[i].toFixed(3)+' mm' :
      (Number.isFinite(st.ultima_wpos_conhecida?.[i]) ? 'Última: '+st.ultima_wpos_conhecida[i].toFixed(3)+' mm' :
        (!st.status_recente ? 'Sem leitura' : !st.home_xy?.referenciado ? 'Não referenciado' : 'Posição inválida'));
    document.getElementById('dro-wx').textContent = textoXY(0);
    document.getElementById('dro-wy').textContent = textoXY(1);
    document.getElementById('dro-wz').textContent = `Nivel ${st.job.nivel_z || 0}`;
    const estado = document.getElementById('grbl-state-badge');
    estado.textContent = st.conexao_em_andamento ? 'Conectando ao GRBL…' : !st.serial_sincronizada ? 'Serial não sincronizada' : !st.status_recente ? 'Sem status recente' : `${st.simulado ? 'Simulado' : 'GRBL'} · ${st.estado_grbl} · ${posicaoValida ? 'Home OK' : 'Sem posição válida'}`;
    estado.style.color = posicaoValida ? '#34d399' : '#fbbf24';
    estado.title = st.erro_serial || '';
    document.getElementById('status-porta-pill').textContent = `Porta: ${st.porta_grbl || '—'} · ${st.conexao_em_andamento ? 'conectando' : st.serial_sincronizada ? 'sincronizada' : 'sem sincronismo'}`;
    if (st.modo_z) {
      const nomesModo = {
        simulacao: 'Simulacao integral — relés fisicos Z desativados',
        teste_xy: 'Z em repouso — testes diretos disponíveis',
        completo: 'Z preparado para a operação atual',
        desconectado: 'GRBL desconectado — Z bloqueado',
        inconsistente: 'Falha de modo — Z bloqueado'
      };
      const el = document.getElementById('estado-modo-z');
      const testeServidor = st.reserva?.operacao === 'manual' &&
        ['testar_z','testar_gpio_isolado','seq_cabecote','teste_t'].includes(st.reserva.detalhe);
      el.textContent = testeZEmCurso ? textoTesteZ : testeServidor ? 'Teste Z em andamento' : (nomesModo[st.modo_z.modo] || st.modo_z.mensagem);
      atualizarBotoesTesteZ(testeZEmCurso || testeServidor);
      el.style.color = st.modo_z.fisico_habilitado ? '#fbbf24' : '#38bdf8';
    }

    posCabecote = {
      valido: posicaoValida,
      simulado: st.simulado === true,
      motivo: !st.status_recente ? 'sem leitura atual' : !st.home_xy?.referenciado ? 'sem referência de plotagem' : 'posição não confirmada',
      x_mm: posicaoValida ? st.wpos[0] : null,
      y_mm: posicaoValida ? st.wpos[1] : null,
      x_idx: posicaoValida && st.idx ? st.idx[0] : null,
      y_idx: posicaoValida && st.idx ? st.idx[1] : null,
      nivel_z: st.job.nivel_z || 0
    };
    document.getElementById('dro-pn').textContent = st.status_recente
      ? 'Chaves XY: ' + (st.pinos_ativos || 'livres')
      : 'Status GRBL indisponível';

    if (st.home_xy && st.home_xy.ativo) {
      document.getElementById('info-progresso').textContent = 'Home XY: ' + st.home_xy.fase;
    } else if (st.job && st.job.ativo) {
      document.getElementById('info-progresso').textContent = `${st.job.nome_programa || 'Job'}: ${st.job.atual}/${st.job.total} (X=${st.job.x_mm}mm, Y=${st.job.y_mm}mm)`;
    } else {
      document.getElementById('info-progresso').textContent =
        st.job.erro ? 'Falha: ' + st.job.erro : (st.job.concluido ? 'Concluido' : (st.home_xy?.erro ? 'Home: '+st.home_xy.erro : st.home_xy?.referenciado ? 'Home XY concluído · primeiro pino (0,0)' : 'Home XY pendente para plotagem · testes manuais disponíveis após conexão'));
    }
    if (st.logs) {
      const lb = document.getElementById('box-logs');
      lb.textContent = st.logs.slice().reverse().map(l => `[${l.hora}] ${l.msg}`).join('\n');
      lb.scrollTop = lb.scrollHeight;
    }
    desenharMatriz();
  } catch (e) {
    posCabecote.valido = false;
    posCabecote.motivo = 'sem comunicação';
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
  await carregarEstadoInicial();
  await atualizarStatus();
  setInterval(atualizarStatus, 650);
});
</script>
</body>
</html>
""".replace("__HOME_RECUO_X__", f"{HOME_AUTO_RECUO_X_MM:g}").replace("__HOME_RECUO_Y__", f"{HOME_AUTO_RECUO_Y_MM:g}")


# ==============================================================================
# SECAO 7: SERVIDOR HTTP/JSON E PONTO DE ENTRADA PRINCIPAL
# ==============================================================================

_grbl_global = None
_prensa_global = None  # ControladorPrensa (Arduino da prensa de reset)
# Adaptadores legados para a API, telemetria e testes: centralizar MUTACOES
# em RepositorioProjetoStudio, sem mudar o formato HTTP nem o HTML atual.
_matriz_atual = None
_matriz_bruta = None
_modo_operacao_atual = "Aguardando imagem"
_gcode_atual = []
_trajetoria_atual = []
estado_importacao_gcode = {"linhas": None, "programa": None, "nome": None}
_imagem_origem = None
_niveis_cinza_atual = 8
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
                self.importacao.update({"linhas": None, "programa": None, "nome": None})
            elif modo_novo in ("Aguardando imagem", "Matriz vazia"):
                self._nome_matriz = None
            self._revisao += 1

    def importar(self, conteudo, nome):
        with self.lock:
            # Uma importacao invalida jamais substitui o arquivo anterior.
            programa = analisar_gcode_hibrido(conteudo)
            linhas = tuple(conteudo.splitlines())
            self.importacao.update({
                "linhas": linhas,
                "programa": tuple(copy.deepcopy(programa)),
                "nome": str(nome or "arquivo.gcode")[:120],
            })
            self._fonte = "gcode"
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
            else:
                if _matriz_atual is None or not np.any(_matriz_atual):
                    return None, "Matriz vazia ou indisponivel."
                if not _gcode_atual:
                    return None, "G-code da matriz ainda nao foi compilado."
                programa = analisar_gcode_hibrido("\n".join(_gcode_atual))
                nome = "Matriz 100x100"
            snapshot = capturar_snapshot_parametros_job()
            return PlanoJobStudio.criar(fonte, nome, programa, snapshot), ""


@dataclass(frozen=True)
class PlanoJobStudio:
    """Plano puramente de dados: nao guarda ponteiros para um projeto editavel."""
    origem: str
    nome_programa: str
    blocos: tuple
    configuracao: ConfiguracaoExecucao

    @classmethod
    def criar(cls, origem, nome, programa, configuracao):
        # Blocos do parser possuem apenas valores escalares imutaveis.
        # Tuplas de pares evitam aliasing com a lista original importada.
        blocos = tuple(tuple(sorted(b.items())) for b in programa)
        return cls(
            origem=origem, nome_programa=nome,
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
        raise ValueError("Area de plotagem deve estar dentro do envelope XY da maquina.")
    anterior=(PLOT_X_MIN,PLOT_X_MAX,PLOT_Y_MIN,PLOT_Y_MAX)
    PLOT_X_MIN,PLOT_X_MAX,PLOT_Y_MIN,PLOT_Y_MAX=x0,x1,y0,y1
    if obter_indices_janela_plotagem() is None:
        PLOT_X_MIN,PLOT_X_MAX,PLOT_Y_MIN,PLOT_Y_MAX=anterior
        raise ValueError("Area sem centros de pinos.")
    if _matriz_bruta is not None: atualizar_matriz_global(_matriz_bruta)
    return obter_estado_coordenadas()


def carregar_gcode_importado(conteudo, nome):
    return _repositorio_projeto.importar(conteudo, nome)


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
                imagem_cinza_ativa = fonte["fonte_ativa"] == "matriz" and imagem_cinza_direta and _imagem_origem is not None
                niveis_cinza = _niveis_cinza_atual
                imagem_ia_ativa = fonte["fonte_ativa"] == "matriz" and _modo_operacao_atual == "Imagem IA (ONNX)" and _imagem_origem is not None
                modo_profundidade_ia = MODO_PROFUNDIDADE
                # Nao sobrescrever a matriz de IA: o G-code importado possui
                # sua propria previa, alinhada aos mesmos 4 cantos fisicos.
                programa_importado = estado_importacao_gcode["programa"]
                leitura = _grbl_global.capturar_posicao() if _grbl_global is not None else None
                partida_confirmada = bool(leitura and leitura.trabalho_confirmado() and not fora_dos_limites(*leitura.wpos[:2]))
                partida = tuple(leitura.wpos[:2]) if partida_confirmada else ponto_home_xy()
                gcode_preview = (
                    gerar_preview_gcode_malha(programa_importado, posicao_inicial=partida)
                    if fonte["fonte_ativa"] == "gcode" and programa_importado is not None
                    else None
                )
                primeiro_deslocamento = (gcode_preview["primeiro_deslocamento"] if gcode_preview is not None else
                    [list(partida), [_trajetoria_atual[0]["x_mm"], _trajetoria_atual[0]["y_mm"]]] if _trajetoria_atual else None)
            self._enviar_json({
                "feed_rate": FEED_RATE, "config_z": obter_estado_config_z(),
                "primeiro_deslocamento": primeiro_deslocamento,
                "partida_previa_confirmada": partida_confirmada,
                "matriz": matriz, "gcode": gcode, "gcode_importado": fonte["gcode_importado"],
                "gcode_preview": gcode_preview,
                "imagem_cinza_direta": imagem_cinza_direta,
                "imagem_cinza_ativa": imagem_cinza_ativa,
                "niveis_cinza": niveis_cinza,
                "imagem_ia_ativa": imagem_ia_ativa,
                "modo_profundidade_ia": modo_profundidade_ia,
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
                "conexao_em_andamento": _tipo_operacao == "conexao_inicial",
                "reserva": obter_estado_reserva(),
                "serial_sincronizada": leitura.sincronizada,
                "erro_serial": _grbl_global.erro_serial,
                "status_recente": recente,
                "posicao_valida": posicao_valida,
                "porta_grbl": _grbl_global.porta_atual,
                "simulado": bool(_grbl_global.modo_simulacao and not _grbl_global.conexao_real),
                "modo_z": obter_estado_modo_z(),
                "estado_grbl": leitura.estado,
                "wpos": leitura.wpos if posicao_valida else None,
                "ultima_wpos_conhecida": leitura.ultima_wpos_conhecida,
                "ultima_wpos_idade_s": (max(0.0, agora-leitura.ultima_wpos_ts)
                                        if leitura.ultima_wpos_ts is not None else None),
                "ultima_wpos_sessao": leitura.ultima_wpos_sessao,
                "pinos_ativos": leitura.pinos_pn if recente else None,
                "coord": obter_estado_coordenadas(),
                "idx": indice_continuo_na_grade(*leitura.wpos[:2]) if posicao_valida else None,
                "job": dict(_job_progresso),
                "home_xy": dict(_grbl_global.home_xy_estado, referenciado=leitura.home_xy_referenciado),
                "diagnostico_simulacao": obter_diagnostico_simulacao(_grbl_global, leitura),
                "diagnostico_fisico_disponivel": bool(_grbl_global.conexao_real
                    and not _grbl_global.modo_simulacao and not SIMULADO
                    and _grbl_global.ser and getattr(_grbl_global.ser, "is_open", False)),
                "prensa": _prensa_global.estado() if _prensa_global is not None else None,
                "logs": list(ESTADO_ESTUDIO["logs"])[:35],  # mais recentes primeiro
            })
            return

        self._enviar_json({"erro": "Rota nao encontrada"}, 404)

    def _motivo_requisicao_externa(self):
        """Aceita somente o painel servido por este processo (mesma origem).
        Bloqueia CSRF e DNS rebinding: outra pagina aberta no navegador nao
        consegue enviar comandos para a maquina.
        """
        if urllib.parse.urlparse(self.path).path != "/api/action":
            return 404, "Rota nao encontrada"
        tipo = self.headers.get("Content-Type", "").split(";", 1)[0].strip().lower()
        if tipo != "application/json":
            return 415, "Content-Type deve ser application/json."
        porta = self.server.server_address[1]
        locais = {f"127.0.0.1:{porta}", f"localhost:{porta}"}
        if self.headers.get("Host", "").strip().lower() not in locais:
            return 403, "Host nao autorizado."
        origem = self.headers.get("Origin")
        if origem is not None and origem.strip().lower() not in {"http://" + h for h in locais}:
            return 403, "Origem nao autorizada."
        return None

    def do_POST(self):
        global _job_pausado, MODO_PROFUNDIDADE
        recusa = self._motivo_requisicao_externa()
        if recusa is not None:
            status, motivo = recusa
            registrar_log(f"Requisicao POST recusada: {motivo}", "aviso")
            self._enviar_json({"ok": False, "erro": motivo}, status)
            return
        try:
            tamanho = int(self.headers.get("Content-Length", 0))
        except ValueError:
            self._enviar_json({"ok": False, "erro": "Content-Length invalido."}, 400)
            return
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
        simultanea = acao in ("testar_trajetoria_xy", "iniciar_job", "iniciar_home_xy", "home_automatico", "diagnostico_fisico_xy",
                              "prensa_iniciar", "prensa_conectar") or (
            acao == "ugs_cmd" and dados.get("cmd") in ("hold", "resume", "abort", "soft_reset")
        ) or (
            acao == "terminal_cmd" and str(dados.get("cmd", "")).strip().upper() in ("!", "~", "RESET", "CTRL+X", "CTRL-X", "0X18")
        )
        if simultanea:
            return self._executar_acao_com_erros(acao, dados)
        manual_xy = (acao in ("jog", "ir_xy_mm") or
                     (acao == "ugs_cmd" and dados.get("cmd") == "ir_zero_trabalho") or
                     (acao == "terminal_cmd" and bool(re.search(r"\bG0?[01]\s+X", str(dados.get("cmd", "")).upper()))))
        consulta_status = acao == "terminal_cmd" and str(dados.get("cmd", "")).strip() == "?"
        detalhe = acao
        if acao == "ugs_cmd":
            detalhe = {"unlock": "desbloquear alarme", "ir_zero_trabalho": "retorno a origem"}.get(dados.get("cmd"), str(dados.get("cmd", "")))
        elif acao == "terminal_cmd":
            detalhe = "terminal GRBL"
        if not reservar_operacao("manual_xy" if manual_xy else "manual", preservar_abortamento=consulta_status, detalhe=detalhe):
            motivo = motivo_maquina_ocupada()
            registrar_log(f"Acao {acao} recusada: {motivo}", "aviso")
            self._enviar_json({"ok": False, "erro": motivo}, 409)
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
        global _job_pausado, MODO_PROFUNDIDADE, FEED_RATE, _imagem_origem, _niveis_cinza_atual

        if acao == "simulacao_diagnostico":
            porta = obter_porta_diagnostico_virtual(_grbl_global)
            if porta is None:
                self._enviar_json({"ok": False, "erro": "Disponivel somente com GRBL virtual."}, 403)
                return
            porta.configurar_diagnostico(dados.get("acao_diag"), dados.get("valor"), dados.get("eixo"))
            self._enviar_json({"ok": True})
            return

        if acao == "diagnostico_fisico_xy":
            direcao, distancia, feed = (dados.get(k) for k in ("direcao", "distancia", "feed"))
            confirmado = dados.get("seguranca_confirmada") is True
            descricao = f"{direcao!r:.40} / {distancia!r:.40} mm / F{feed!r:.40}"
            registrar_log(f"Diagnostico XY solicitado: {descricao}; confirmacao={confirmado}.", "info")
            ok, detalhe, delta = _grbl_global.diagnosticar_movimento_xy(
                direcao, distancia, feed, confirmado)
            registrar_log(f"Diagnostico XY {'concluido' if ok else 'rejeitado/interrompido'}: {descricao}; {detalhe}",
                          "ok" if ok else "aviso")
            self._enviar_json({"ok": ok, "mensagem": detalhe, "erro": None if ok else detalhe,
                               "delta_mpos": delta}, 200 if ok else 409)
            return

        if acao == "carregar_gcode":
            conteudo = dados.get("conteudo", "")
            estado = carregar_gcode_importado(
                conteudo, dados.get("nome", "arquivo.gcode"),
            )
            registrar_log(
                f"G-code importado e selecionado: {estado['nome_gcode']} "
                f"({estado['blocos_gcode']} blocos), independente da matriz.",
                "ok",
            )
            self._enviar_json({"ok": True, "blocos": estado["blocos_gcode"], "fontes_job": estado})
            return

        if acao == "ir_xy_mm":
            x,y=float(dados["x"]),float(dados["y"])
            bloquear_z_fisico("Movimento manual XY")
            ok,st,det=_grbl_global.mover_xy_e_aguardar(x, y, feed=FEED_RATE)
            self._enviar_json({"ok":ok,"erro":None if ok else det or st},200 if ok else 409)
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

        if acao == "prensa_iniciar":
            ok, mensagem = iniciar_prensa_em_background(_grbl_global, _prensa_global)
            self._enviar_json({"ok": ok, "mensagem": mensagem, "erro": None if ok else mensagem}, 200 if ok else 409)
            return

        if acao == "prensa_conectar":
            if _prensa_global is None or _prensa_global.estado()["em_ciclo"] or _tipo_operacao == "prensa":
                self._enviar_json({"ok": False, "erro": "Prensa em ciclo; aguarde ou aborte antes de reconectar."}, 409)
                return
            porta = str(dados.get("porta") or PORTA_PRENSA).strip()
            ok = _prensa_global.conectar(porta, porta_grbl=_grbl_global.porta_atual)
            if porta.upper() != "SIMULADO":
                _grbl_global.portas_reservadas = {porta}
            estado = _prensa_global.estado()
            self._enviar_json({"ok": ok, "prensa": estado, "erro": None if ok else estado["erro"]}, 200 if ok else 409)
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
                    "seguranca_confirmada": True,
                }
                cfg = ConfiguracaoHomeXY.validar(**parametros, coord_x=float(dados.get("coord_x",0.0)),
                                                coord_y=float(dados.get("coord_y",0.0)))
                parametros = vars(cfg)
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
            elif cmd in ("abort", "soft_reset"):
                if _prensa_global is not None:
                    _prensa_global.abortar()  # sobe a chapa e leva o carro da prensa ao Home
                ok_parada = _grbl_global.parar_grbl()
                mensagem = ("Hold + Ctrl+X enviados ao GRBL. Confirme parada fisica; Home apenas para plotagem."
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
                if (not _grbl_global.capturar_posicao().home_xy_referenciado
                        and dados.get("seguranca_confirmada") is not True):
                    raise ValueError("Confirme cabecote livre e parada eletrica antes do teste fisico Z sem Home.")
                if not testar_reles_um_a_um():
                    self._enviar_json({"ok": False, "erro": "Teste Z interrompido ou bloqueado."}, 409)
                    return
            elif cmd == "seq_cabecote":
                if (not _grbl_global.capturar_posicao().home_xy_referenciado
                        and dados.get("seguranca_confirmada") is not True):
                    raise ValueError("Confirme cabecote livre e parada eletrica antes do teste fisico Z sem Home.")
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
            if (acao == "testar_z" and not _grbl_global.capturar_posicao().home_xy_referenciado
                    and dados.get("seguranca_confirmada") is not True):
                raise ValueError("Confirme cabecote livre e parada eletrica antes do teste fisico Z sem Home.")
            nv = int(dados.get("nivel", 1))
            if acao == "testar_gpio_isolado":
                registrar_log("Teste eletrico GPIO: alimentacao dos atuadores deve estar isolada fisicamente.", "aviso")
            ok, info = acionar_eixo_z(nv, teste_eletrico=(acao == "testar_gpio_isolado"))
            self._enviar_json({"ok": ok, "info": info, "erro": None if ok else info.get("erro")}, 200 if ok else 409)
            return

        if acao == "config_cabecote":
            try:
                parametros = {
                    "on_ms": dados.get("on_ms"), "off_ms": dados.get("off_ms"),
                    "pausa_ms": dados.get("pausa_ms"),
                    "pulsos_por_nivel": dados.get("pulsos_por_nivel"),
                    "usar_fixo": False,
                }
                configurar_parametros_pulsos_z(**parametros)
            except (ValueError, TypeError) as exc:
                self._enviar_json({"ok": False, "erro": str(exc)}, 400)
                return
            if _matriz_atual is not None:
                atualizar_matriz_global(_matriz_bruta)
            self._enviar_json({"ok": True})
            return

        if acao == "config_feed_xy":
            feed_novo = float(dados["feed"])
            if not math.isfinite(feed_novo) or not 50 <= feed_novo <= FEED_MAX_MM_MIN:
                raise ValueError(f"Feed deve estar entre 50 e {FEED_MAX_MM_MIN:g} mm/min.")
            anterior = FEED_RATE
            FEED_RATE = feed_novo
            try:
                if _matriz_atual is not None:
                    atualizar_matriz_global(_matriz_bruta)
            except Exception:
                FEED_RATE = anterior
                raise
            registrar_log(f"Feed XY configurado: {FEED_RATE:g} mm/min (limitado pelo GRBL).", "ok")
            self._enviar_json({"ok": True, "feed_rate": FEED_RATE})
            return

        if acao == "testar_trajetoria_xy":
            if not _grbl_global.capturar_posicao().home_xy_referenciado:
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
            if not _grbl_global.capturar_posicao().home_xy_referenciado:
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
                self._enviar_json({"ok": False, "erro": "Use o seletor de tons de cinza para esta imagem sem IA."}, 409)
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

        if acao == "mudar_niveis_cinza":
            niveis = dados.get("niveis_cinza")
            if type(niveis) is not int or niveis not in (6, 8):
                raise ValueError("Escolha 6 ou 8 tons de cinza.")
            with _estado_projeto_lock:
                if (_repositorio_projeto.fonte_ativa() != "matriz" or
                        _modo_operacao_atual != "Imagem em tons de cinza (sem IA)" or _imagem_origem is None):
                    self._enviar_json({"ok": False, "erro": "Importe uma imagem em tons de cinza primeiro."}, 409)
                    return
                nova, _ = processar_imagem_cinza_para_matriz(_imagem_origem, nivel_min=9 - niveis)
                atualizar_matriz_global(nova)
                _niveis_cinza_atual = niveis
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
                niveis = dados.get("niveis_cinza", 8)
                if type(niveis) is not int or niveis not in (6, 8):
                    raise ValueError("Escolha 6 ou 8 tons de cinza.")
                nova, _ = processar_imagem_cinza_para_matriz(pil_img, nivel_min=9 - niveis)
                with _estado_projeto_lock:
                    atualizar_matriz_global(nova, "Imagem em tons de cinza (sem IA)", descartar_importacao=True, nome_imagem=dados.get("nome"))
                    _imagem_origem = pil_img
                    _niveis_cinza_atual = niveis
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


        self._enviar_json({"erro": f"Acao desconhecida: {acao}"}, 400)


def iniciar_conexao_grbl_background(grbl, porta, baud, procurar_alternativas=False):
    """Reserva antes de iniciar a thread; HTTP permanece independente."""
    if not reservar_operacao("conexao_inicial"):
        raise RuntimeError("Nao foi possivel reservar a conexao inicial GRBL.")

    def conectar():
        try:
            if operacao_cancelada():
                return
            registrar_log("Conectando ao GRBL em segundo plano.", "info")
            if not grbl.conectar(porta, baud, procurar_alternativas=procurar_alternativas):
                registrar_log("GRBL nao esta pronto; interface disponivel e Z mantido bloqueado.", "aviso")
        except Exception as exc:
            registrar_log(f"Falha na conexao inicial GRBL: {exc}; interface permanece disponivel.", "erro")
        finally:
            liberar_operacao()
            registrar_log("Conexao inicial finalizada; reserva da maquina liberada.", "info")

    worker = threading.Thread(target=conectar, name="conexao-inicial-grbl", daemon=True)
    try:
        worker.start()
    except Exception:
        liberar_operacao()
        raise
    return worker


def main():
    global _grbl_global, _prensa_global, SIMULADO

    parser = argparse.ArgumentParser(description="Smart Matrix Studio V46 (G-code XY + Z GPIO)")
    parser.add_argument("--simulado", action="store_true", help="Forca operacao em modo simulado")
    parser.add_argument("--porta", type=str, default=None, help="Porta serial do GRBL")
    parser.add_argument("--porta-prensa", type=str, default=PORTA_PRENSA, help="Porta serial do Arduino da prensa")
    parser.add_argument("--http-port", type=int, default=0, help="Porta HTTP fixa (0 = automatica)")
    args, _ = parser.parse_known_args()
    # Outras portas so sao tentadas se nenhuma foi definida (--porta ou
    # SMART_MATRIX_PORTA_GRBL); a escolha explicita nunca muda sozinha.
    procurar_portas = args.porta is None and "SMART_MATRIX_PORTA_GRBL" not in os.environ
    args.porta = args.porta or PORTA_GRBL

    if args.simulado:
        SIMULADO = True
    _grbl_global = ControladorGRBL()
    _prensa_global = ControladorPrensa()
    if not SIMULADO:
        _grbl_global.portas_reservadas = {args.porta_prensa}
    # Padrao seguro: Z permanece desarmado inclusive com GRBL fisico conectado.
    # GPIOs Z sao preparados sob demanda.
    bloquear_z_fisico("Inicializacao: Z fisico desativado por padrao")

    # Inicializa sem imagem ou trajetoria de demonstracao.
    matriz_inicial = np.zeros(TAMANHO_MATRIZ, dtype=np.uint8)
    atualizar_matriz_global(matriz_inicial, "Aguardando imagem")

    t_tel = threading.Thread(target=monitorar_telemetria, daemon=True)
    t_tel.start()

    servidor = ThreadingHTTPServer(("127.0.0.1", args.http_port), StudioRequestHandler)
    porta_http = servidor.server_address[1]
    url = f"http://127.0.0.1:{porta_http}"
    registrar_log(f"Smart Matrix Studio V46 (X logico invertido na fronteira GRBL) iniciado em {url}")

    def abrir_navegador():
        try:
            webbrowser.open(url)
        except Exception:
            pass

    try:
        # Socket HTTP ja esta aberto; a reserva impede comandos de movimento
        # enquanto a conexao inicial aguarda banner/status.
        iniciar_conexao_grbl_background(_grbl_global, "SIMULADO" if SIMULADO else args.porta, BAUD, procurar_portas)
        porta_prensa = "SIMULADO" if SIMULADO else args.porta_prensa
        # Conexao independente do GRBL; nao reserva a maquina.
        threading.Thread(target=_prensa_global.conectar, args=(porta_prensa,),
                         kwargs={"porta_grbl": None if SIMULADO else args.porta},
                         name="conexao-prensa", daemon=True).start()
    except Exception as exc:
        registrar_log(f"Nao foi possivel iniciar conexao GRBL: {exc}", "erro")
    threading.Thread(target=abrir_navegador, name="abrir-interface", daemon=True).start()

    def encerrar_por_sinal(signum, _frame):
        # kill/systemd (SIGTERM) e fechamento do terminal (SIGHUP) passam pelo
        # mesmo encerramento do Ctrl+C, que desliga Z e para o GRBL.
        raise KeyboardInterrupt(f"sinal {signum}")

    for nome_sinal in ("SIGTERM", "SIGHUP"):
        if hasattr(signal, nome_sinal):
            signal.signal(getattr(signal, nome_sinal), encerrar_por_sinal)

    try:
        servidor.serve_forever()
    except KeyboardInterrupt:
        registrar_log("Encerrando Smart Matrix Studio...")
    finally:
        sistema_ativo.clear()
        try:
            desligar_z_no_encerramento()
            if _prensa_global is not None:
                # Encerrar durante o ciclo: o firmware sobe a chapa e volta ao Home.
                _prensa_global.encerrar()
        finally:
            _grbl_global.parar_grbl()
            servidor.server_close()


if __name__ == "__main__":
    main()
