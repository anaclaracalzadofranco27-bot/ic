"""Caracterizacao de regressao serial V42/V46; somente porta em memoria.
Snapshot das duas funcoes V42: 21b74a0ef8f43b6e4e92a85b9f2097717226dcd9.
Nao importa, abre ou escreve em porta serial fisica.
"""
import heapq
import math
import re
import threading
import time
import unittest
from unittest.mock import patch
import smartv46 as m

class PortaRoteirizada:
    def __init__(self, atraso_ack=0.0, atraso_status=0.01, perder_status=False):
        self.inicio = time.perf_counter()
        self.atraso_ack = atraso_ack
        self.atraso_status = atraso_status
        self.perder_status = perder_status
        self.fila = []
        self.eventos = []
        self.is_open = True

    def registrar(self, direcao, dados):
        self.eventos.append((time.perf_counter()-self.inicio, direcao, dados))

    def write(self, dados):
        assert dados in (b'$J=G91 G21 Y-1.000 F60.0\n', b'?', b'\x85'), repr(dados)
        self.registrar("TX", dados)
        agora = time.perf_counter()
        if dados.startswith(b'$J='):
            heapq.heappush(self.fila, (agora+self.atraso_ack,b'ok\r\n'))
        elif dados == b'?' and not self.perder_status:
            heapq.heappush(self.fila,(agora+self.atraso_status,b'<Jog|MPos:0,-0.100,0,0|FS:60,0>\r\n'))
        return len(dados)

    def readline(self):
        fim = time.perf_counter()+0.01
        while time.perf_counter() < fim:
            if self.fila and self.fila[0][0] <= time.perf_counter():
                _, dados = heapq.heappop(self.fila)
                self.registrar("RX", dados)
                return dados
            time.sleep(0.001)
        return b''

# Somente dependencias do recorte historico; nenhum acesso a hardware.
sistema_ativo = threading.Event()
sistema_ativo.set()
TIMEOUT_OK_GRBL = 5.0
def registrar_terminal(*args): pass
def registrar_log(*args): pass

class V42Historica:
    def __init__(self, porta):
        self.ser = porta
        self.lock = threading.Lock()
        self.config_eeprom = {}

    def _parse_status(self, linha):
        self.ultimo_status_raw = linha

    def _ler_linha_nolock(self, limite):
        pedaco = b""
        while sistema_ativo.is_set():
            dados = self.ser.readline()
            if dados:
                pedaco += dados
                if pedaco.endswith(b"\n"):
                    return pedaco.decode(errors="ignore").strip()
            elif time.perf_counter() >= limite:
                break
        return ""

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

        timeout = TIMEOUT_OK_GRBL if timeout is None else timeout
        if registrar_no_terminal:
            registrar_terminal("TX", f">>> {cmd_limpo}", "cmd")

        linhas_resposta = []
        with self.lock:
            try:
                self.ser.write((cmd_limpo + "\n").encode())
                limite = time.perf_counter() + timeout
                while sistema_ativo.is_set():
                    if time.perf_counter() > limite:
                        msg_to = f"TIMEOUT esperando 'ok' do GRBL para '{cmd_limpo}'"
                        if registrar_no_terminal:
                            registrar_terminal("RX", msg_to, "erro")
                        return False, msg_to
                    linha = self._ler_linha_nolock(limite)
                    if not linha:
                        continue
                    if linha.startswith("<"):
                        self._parse_status(linha)
                        continue
                    if linha == "ok":
                        if re.match(r"^(?:G10\b|G92\b|G92\.1\b|\$X\b|\$2[012]=)", cmd_limpo, re.I):
                            self.invalidar_home_xy("Referencia alterada por comando GRBL externo")
                        if registrar_no_terminal:
                            registrar_terminal("RX", "ok", "ok")
                        if logar:
                            registrar_log(f"Comando {cmd_limpo} executado (ok).", "ok")
                        return True, "\n".join(linhas_resposta)
                    if linha.startswith("ALARM"):
                        self.invalidar_home_xy(f"GRBL retornou {linha}")
                        msg = f"GRBL retornou {explicar_alarme(linha)}"
                        registrar_log(msg, "erro")
                        if registrar_no_terminal:
                            registrar_terminal("RX", msg, "erro")
                        return False, msg
                    if linha.startswith("error"):
                        msg = explicar_erro_grbl(linha)
                        registrar_log(f"GRBL retornou '{msg}' ({cmd_limpo})", "erro")
                        if registrar_no_terminal:
                            registrar_terminal("RX", msg, "erro")
                        return False, msg

                    linhas_resposta.append(linha)
                    if registrar_no_terminal:
                        registrar_terminal("RX", linha, "info")
                    m_cfg = re.match(r"^\$(\d+)=([-\d.]+)", linha)
                    if m_cfg:
                        self.config_eeprom[f"${m_cfg.group(1)}"] = m_cfg.group(2)
                    if linha.startswith("[GC:"):
                        self.estado_parser = linha.strip("[]")[3:]
            except Exception as e:
                if registrar_no_terminal:
                    registrar_terminal("RX", f"Erro serial: {e}", "erro")
                return False, str(e)
        return False, "interrompido"

class ComparacaoSerial(unittest.TestCase):
    def rodar(self, versao, **cenario):
        porta = PortaRoteirizada(**cenario)
        cmd = '$J=G91 G21 Y-1.000 F60.0'
        if versao == 'V42':
            grbl = V42Historica(porta)
            resultado = grbl.enviar_comando(cmd)
        else:
            grbl = m.ControladorGRBL()
            grbl.ser = porta
            grbl._serial_sincronizada = True
            # Home com ultima consulta fora da janela de cadencia.
            grbl._ultimo_envio_status = time.perf_counter()-1
            with patch.multiple(m, abortar_job_evento=threading.Event(),
                                _job_pausado=False, _tipo_operacao=None,
                                _paradas_em_curso=0, z_em_execucao=threading.Event(),
                                STATUS_INTERVALO_MIN_S=0.20,
                                HOME_TIMEOUT_ACK_JOG_S=1.0,
                                TIMEOUT_STATUS_HOME_MOV_S=5.0,
                                registrar_terminal=lambda *a: None,
                                registrar_log=lambda *a: None):
                resultado = grbl.enviar_comando(cmd, home_epoch=grbl._serial_epoch)
        duracao = time.perf_counter()-porta.inicio
        print(f"\nTRACE {versao} {cenario}: ok={resultado[0]} duracao={duracao:.3f}s")
        for t,d,b in porta.eventos:
            print(f"{t:.6f}s {d} {b.hex(' ')} {b!r}")
        print("RESULTADO", repr(resultado))
        return resultado, porta.eventos

    def test_ack_imediato_status_normal(self):
        anterior, ea = self.rodar('V42')
        atual, eb = self.rodar('V46')
        self.assertTrue(anterior[0])
        self.assertTrue(atual[0])
        self.assertNotIn(b'?', [b for _,d,b in ea if d=='TX'])
        self.assertNotIn(b'?', [b for _,d,b in eb if d=='TX'])

    def test_ack_recebido_status_perdido(self):
        # ACK chega depois da primeira consulta, mas antes do prazo do status.
        anterior, ea = self.rodar('V42', atraso_ack=0.15, perder_status=True)
        atual, eb = self.rodar('V46', atraso_ack=0.15, perder_status=True)
        self.assertTrue(anterior[0])
        self.assertIn(b'ok\r\n', [b for _,d,b in eb if d=='RX'])
        self.assertFalse(atual[0])
        self.assertIn("ACK recebido; status perdido", atual[1])
        self.assertIn(b'\x85', [b for _,d,b in eb if d=='TX'])
        self.assertEqual(sum(b.startswith(b'$J=') for _,d,b in eb if d=='TX'),1)

    def test_ack_atrasado_com_status_normal(self):
        anterior, ea = self.rodar('V42', atraso_ack=0.65)
        atual, eb = self.rodar('V46', atraso_ack=0.65)
        self.assertTrue(anterior[0])
        self.assertTrue(atual[0], atual[1])
        self.assertIn(b'?', [b for _,d,b in eb if d=='TX'])
        self.assertEqual(sum(b.startswith(b'$J=') for _,d,b in eb if d=='TX'),1)

    def test_ack_e_status_ausentes_cancelam_sem_reenvio(self):
        atual, eventos = self.rodar('V46', atraso_ack=2, perder_status=True)
        self.assertFalse(atual[0])
        self.assertIn("Prazo de ACK expirado", atual[1])
        self.assertIn("ACK ainda nao confirmado", atual[1])
        self.assertIn(b'\x85', [b for _,d,b in eventos if d=='TX'])
        self.assertEqual(sum(b.startswith(b'$J=') for _,d,b in eventos if d=='TX'),1)

if __name__ == '__main__':
    unittest.main(verbosity=2)
