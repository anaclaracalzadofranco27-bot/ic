import unittest
from unittest.mock import patch
import numpy as np
import smartv46 as m

class SmartV46Tests(unittest.TestCase):
    def test_tolerancias_de_recuperacao_independentes_da_grade(self):
        self.assertEqual(m.TOL_RECUPERACAO_SERIAL_MM,1.0)
        self.assertEqual(m.TOL_POSICAO_XY_MM,1.0)
        self.assertEqual(m.TOL_ALVO_Z_MM,0.20)
        self.assertAlmostEqual(m.MARGEM_PLOTAGEM_MM,0.25)
        self.assertEqual(m.LIMITE_BUFFER_RX_BYTES,65536)
        self.assertEqual(m.TOL_CENTRO_PINO_MM,0.35)
        self.assertEqual(m.TOL_WCO_HOME_MM,0.02)

    def test_ultima_wpos_permanece_apos_expirar_e_perder_status(self):
        grbl = m.ControladorGRBL()
        grbl._serial_sincronizada = True
        self.assertTrue(grbl._parse_status('<Idle|MPos:5,15,0|WCO:5,15,0>'))
        leitura = grbl.capturar_posicao()
        import threading
        with patch.object(m,'abortar_job_evento',threading.Event()):
            self.assertTrue(grbl._confirmar_home_posicao(leitura, leitura.ultimo_status_raw, leitura.mpos))
        leitura = grbl.capturar_posicao()
        self.assertEqual(leitura.ultima_wpos_conhecida, (0,0,0))
        self.assertFalse(leitura.recente(agora=leitura.ultimo_status_ts+60))
        grbl._invalidar_leitura_posicao()
        leitura = grbl.capturar_posicao()
        self.assertEqual(leitura.ultima_wpos_conhecida, (0,0,0))
        self.assertFalse(grbl.posicao_trabalho_confirmada(leitura))
        self.assertIsNotNone(leitura.ultima_wpos_ts)

    def test_programa_reutiliza_report_idle_da_preparacao(self):
        grbl = self._grbl_xy_confirmado()
        st = grbl.capturar_posicao().ultimo_status_raw
        with patch.object(m,'ler_status_com_retentativa',side_effect=AssertionError('consulta redundante')):
            self.assertTrue(m.validar_programa_antes_movimento(grbl,[{'tipo':'xy','x':-3,'y':3,'linha':1}],status_confirmado=st))

    def test_configuracao_interna_reutiliza_cache_da_sessao(self):
        import threading
        with patch.object(m,'abortar_job_evento',threading.Event()):
            grbl = m.ControladorGRBL()
            self.assertTrue(grbl.conectar('SIMULADO'))
            self.assertTrue(grbl.consultar_configuracoes_grbl()[0])
            with patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                self.assertTrue(grbl.consultar_configuracoes_grbl(reutilizar=True,obrigatorios=('$100',))[0])
                escrever.assert_not_called()

    def test_xy_job_reutiliza_idle_entre_blocos(self):
        import threading
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_tipo_operacao','job'), patch.object(m,'_paradas_em_curso',0):
            grbl = self._grbl_xy_confirmado()
            with patch.object(m,'ler_status_com_retentativa',side_effect=AssertionError('consulta redundante')):
                self.assertTrue(grbl.mover_xy_e_aguardar(-3,3)[0])
                self.assertTrue(grbl.mover_xy_e_aguardar(-6,3)[0])

    def test_prazos_de_producao_60_segundos(self):
        for nome in ("HOME_TIMEOUT_ACK_S", "HOME_TIMEOUT_ACK_JOG_S", "HOME_TIMEOUT_SEM_PROGRESSO_S", "HOME_MARGEM_BUSCA_S", "HOME_TIMEOUT_TRANSICAO_S", "HOME_TIMEOUT_LIBERACAO_S", "HOME_TIMEOUT_ORIGEM_S", "TIMEOUT_TRANSICAO_HOLD_XY_S", "TIMEOUT_OK_GRBL", "TIMEOUT_IDLE_GRBL", "MARGEM_TIMEOUT_MOV_S", "TIMEOUT_STATUS_PARADO_S", "TIMEOUT_STATUS_HOME_IDLE_S", "TIMEOUT_STATUS_XY_MOV_S", "TIMEOUT_STATUS_HOME_MOV_S", "TIMEOUT_BOOT_GRBL_S"):
            with self.subTest(nome=nome):
                self.assertGreaterEqual(getattr(m,nome),60.0)
        self.assertGreaterEqual(m.PRAZO_RESPOSTA_GRBL_S,60.0)

    def test_status_xy_aceita_atraso_superior_a_meio_segundo(self):
        import threading
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_tipo_operacao',None), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0):
            grbl = m.ControladorGRBL()
            self.assertTrue(grbl.conectar('SIMULADO'))
            grbl.ser.atraso_proximo_status_s = 0.8
            self.assertTrue(grbl.ler_status_grbl(timeout=m.TIMEOUT_STATUS_XY_MOV_S,prazo_apos_envio=True).startswith('<Idle'))
            self.assertTrue(grbl._serial_sincronizada)
            self.assertFalse(grbl._status_pendente)

    def test_coordenadas(self):
        self.assertEqual(m.xy_logico_grbl(-124, 44.7), (124, 44.7))
        self.assertEqual(m.xy_logico_grbl(124, 44.7), (-124, 44.7))
        self.assertEqual(m.obter_indices_janela_plotagem()[-1], 1305)
        self.assertEqual(m.indice_para_mm_fisico(99,99), (0,0))
        self.assertEqual(m.indice_para_mm_fisico(0,0), (-297,297))
        self.assertFalse(m.ponto_na_janela_plotagem(0,0))
        self.assertTrue(m.ponto_na_janela_plotagem(-124,44.7))
        self.assertFalse(m.fora_dos_limites(-124, 44.7))
        self.assertTrue(m.fora_dos_limites(124, 44.7))

    def test_area_de_testes_compartilhada_e_editavel(self):
        limites = (-211.6,-124.0,44.7,177.7)
        nova = (-87.6,0.0,0.0,133.0)
        envelope = (m.XY_X_MIN,m.XY_X_MAX,m.XY_Y_MIN,m.XY_Y_MAX)
        for simulado in (False, True):
            with patch.multiple(m, SIMULADO=simulado, PLOT_X_MIN=limites[0],
                                PLOT_X_MAX=limites[1], PLOT_Y_MIN=limites[2],
                                PLOT_Y_MAX=limites[3], _matriz_bruta=None):
                self.assertEqual(m.AREA_Z_MAXIMA, envelope)
                self.assertEqual((m.PLOT_X_MIN,m.PLOT_X_MAX,m.PLOT_Y_MIN,m.PLOT_Y_MAX), limites)
                self.assertEqual(m.ponto_home_xy(), (0.0,0.0))
                self.assertFalse(m.ponto_na_janela_plotagem(0,0))
                self.assertTrue(m.ponto_na_janela_plotagem(-150,48))
                estado = m.configurar_janela_plotagem(True, "encaixar", *nova)
                self.assertEqual(tuple(estado[k] for k in ('plot_x_min','plot_x_max','plot_y_min','plot_y_max')), nova)
                self.assertTrue(m.ponto_na_janela_plotagem(0,0))
                self.assertFalse(m.ponto_na_janela_plotagem(-150,48))
                self.assertEqual(m.obter_indices_janela_plotagem()[-1], 1350)
                for invalida in ((-212,0,0,133),(-87.6,1,0,133),(-87.6,0,-1,133),
                                 (-87.6,0,0,178),(-10,-20,0,30),(-1.2,-1,1,1.2)):
                    with self.assertRaises(ValueError):
                        m.configurar_janela_plotagem(True, "encaixar", *invalida)
                    self.assertEqual((m.PLOT_X_MIN,m.PLOT_X_MAX,m.PLOT_Y_MIN,m.PLOT_Y_MAX),nova)

    def test_home_fora_da_area_e_pino_ativo_gera_z(self):
        mat = np.zeros(m.TAMANHO_MATRIZ, dtype=np.uint8)
        _,col,_,lin,_ = m.obter_indices_janela_plotagem()
        mat[lin,col] = 1
        linhas,pontos,_ = m.compilar_matriz_para_estudio(mat)
        self.assertEqual((pontos[0]['x_mm'],pontos[0]['y_mm']), m.indice_para_mm_fisico(col,lin))
        programa=m.analisar_gcode_hibrido('\n'.join(linhas))
        self.assertEqual(m.gerar_preview_gcode_malha(programa)['matriz'][lin][col], 1)
        with self.assertRaises(ValueError):
            m.analisar_gcode_hibrido('G54 ; coordenadas LOGICAS Smart Matrix: X negativo = X GRBL positivo\nG1 X-124 Y44.7\nZ1')

    def test_matriz_e_parser(self):
        c, _, r, _, _ = m.obter_indices_janela_plotagem()
        mat = np.zeros(m.TAMANHO_MATRIZ, dtype=np.uint8)
        mat[r, c] = 3
        linhas, pontos, _ = m.compilar_matriz_para_estudio(mat)
        programa = m.analisar_gcode_hibrido('\n'.join(linhas))
        self.assertEqual(len(pontos), 1)
        self.assertEqual([b['nivel'] for b in programa if b['tipo'] == 'z'], [3])
        self.assertEqual(pontos[0]['gpio'], 16)
        self.assertLess(pontos[0]['x_mm'], 0)
        for invalido in ('G1 X-124 Y45 Z3', 'G91\nG1 X-124', 'Z3'):
            with self.assertRaises(ValueError):
                m.analisar_gcode_hibrido(invalido)

    def test_simulacao_sem_gpio(self):
        grbl = m.ControladorGRBL()
        with patch.object(m, '_grbl_global', grbl), patch.object(m, 'SIMULADO', False):
            self.assertTrue(grbl.conectar('SIMULADO'))
            self.assertEqual(m.obter_modo_z_efetivo(), 'simulacao')
            self.assertFalse(m.habilitar_z_fisico()[0])
            self.assertFalse(m.inicializar_gpio_z())
            self.assertEqual(m.reles_z, [])
            grbl.parar_grbl()

    def test_diagnostico_virtual_trafego_e_falhas(self):
        porta = m.PortaSimulada()
        porta.readline()  # banner
        porta.configurar_diagnostico("chave", "acionada", "X")
        porta.write(b"?")
        self.assertIn(b"Pn:X", porta.readline())
        porta.configurar_diagnostico("chave", "livre", "X")
        porta.mpos[0] = -10.0
        porta.write(b"?")
        self.assertNotIn(b"Pn:X", porta.readline())
        porta.configurar_diagnostico("perder_status", 1)
        porta.write(b"?")
        self.assertEqual(len(porta.fila), 0)
        self.assertEqual(porta.diagnostico()["perder_status"], 0)
        porta.configurar_diagnostico("atrasar_status", 1)
        porta.write(b"?")
        self.assertGreater(porta.fila[0][1], m.time.perf_counter())
        self.assertEqual(porta.diagnostico()["atraso_status_s"], 0)
        porta.configurar_diagnostico("normalizar")
        self.assertIn("X", porta.pinos_virtuais())
        eventos = porta.diagnostico()["trafego"]
        self.assertTrue(any(e["direcao"] == "TX" for e in eventos))
        self.assertTrue(any(e["direcao"] == "RX" for e in eventos))
        self.assertTrue(any(e["direcao"] == "SIM" for e in eventos))
        for _ in range(450):
            porta._diag_registrar("TX", "?")
        self.assertEqual(len(porta.diagnostico()["trafego"]), 400)
        porta.configurar_diagnostico("limpar")
        self.assertEqual(porta.diagnostico()["trafego"], [])
        with self.assertRaises(ValueError):
            porta.configurar_diagnostico("chave", "invalida", "X")

    def test_diagnostico_exclusivo_da_porta_virtual(self):
        from unittest.mock import Mock
        grbl = m.ControladorGRBL()
        grbl.ser = Mock()
        grbl.conexao_real = True
        grbl.modo_simulacao = False
        self.assertIsNone(m.obter_diagnostico_simulacao(grbl, grbl.capturar_posicao()))
        handler = Mock()
        with patch.object(m, "_grbl_global", grbl):
            m.StudioRequestHandler._executar_acao_POST(handler, "simulacao_diagnostico", {"acao_diag": "chave", "eixo": "X", "valor": "acionada"})
        self.assertEqual(handler._enviar_json.call_args.args[1], 403)
        grbl.ser.write.assert_not_called()
        grbl.ser = m.PortaSimulada()
        grbl.conexao_real = False
        grbl.modo_simulacao = True
        diag = m.obter_diagnostico_simulacao(grbl, grbl.capturar_posicao())
        self.assertEqual(diag["chaves"], {"X":"normal", "Y":"normal"})
        self.assertIn("operacao", diag)
        with patch.object(m, "_grbl_global", grbl):
            m.StudioRequestHandler._executar_acao_POST(handler, "simulacao_diagnostico", {"acao_diag": "chave", "eixo": "Y", "valor": "acionada"})
        self.assertEqual(grbl.ser.diagnostico()["chaves"]["Y"], "acionada")
        self.assertEqual(len(grbl.ser.fila), 1)  # nenhuma consulta adicional
        self.assertNotIn('id="tab-simulacao"', m.HTML_CONCEITUAL)
        self.assertIn('#tab-simulacao[hidden]', m.HTML_CONCEITUAL)

    def test_reserva_identifica_operacao_e_limpa_detalhe(self):
        import threading
        with patch.object(m,'_tipo_operacao',None), patch.object(m,'_detalhe_operacao',''), patch.object(m,'_paradas_em_curso',0), patch.object(m,'_job_pausado',False), patch.object(m,'abortar_job_evento',threading.Event()):
            self.assertTrue(m.reservar_operacao('manual',detalhe='desbloquear alarme'))
            try:
                self.assertFalse(m.reservar_operacao('home'))
                self.assertIn('desbloquear alarme',m.motivo_maquina_ocupada())
                self.assertEqual(m.obter_estado_reserva()['operacao'],'manual')
            finally:
                m.liberar_operacao()
            self.assertIsNone(m.obter_estado_reserva()['operacao'])
            self.assertEqual(m.obter_estado_reserva()['detalhe'],'')

    def test_conexao_inicial_background_reserva_sem_bloquear_http(self):
        import threading
        from unittest.mock import Mock
        entrou, liberar = threading.Event(), threading.Event()
        grbl = Mock()
        def conectar(porta, baud, **kwargs):
            entrou.set()
            liberar.wait(2)
            return False
        grbl.conectar.side_effect = conectar
        with patch.object(m,'_tipo_operacao',None), patch.object(m,'_paradas_em_curso',0), patch.object(m,'_job_pausado',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'sistema_ativo',threading.Event()):
            m.sistema_ativo.set()
            worker = m.iniciar_conexao_grbl_background(grbl,'/dev/ttyACM1',115200)
            try:
                self.assertTrue(entrou.wait(1))
                self.assertTrue(worker.is_alive())
                self.assertEqual(m._tipo_operacao,'conexao_inicial')
                self.assertFalse(m.reservar_operacao('manual_xy'))
                self.assertFalse(m.reservar_operacao('home'))
                self.assertFalse(m.reservar_operacao('job'))
                self.assertIn('conexao_em_andamento',m.HTML_CONCEITUAL)
            finally:
                liberar.set()
                worker.join(2)
            self.assertFalse(worker.is_alive())
            self.assertIsNone(m._tipo_operacao)

    def test_main_abre_servidor_independente_da_conexao(self):
        from unittest.mock import Mock
        eventos = []
        servidor = Mock()
        servidor.server_address = ('127.0.0.1', 12345)
        servidor.serve_forever.side_effect = lambda: eventos.append('http')
        grbl = Mock()
        def criar_servidor(*args):
            eventos.append('socket')
            return servidor
        def conexao(*args):
            eventos.append('conexao_background')
        with patch.object(m,'ControladorGRBL',return_value=grbl), patch.object(m,'ThreadingHTTPServer',side_effect=criar_servidor), patch.object(m,'iniciar_conexao_grbl_background',side_effect=conexao), patch.object(m,'threading') as threads, patch.object(m,'bloquear_z_fisico'), patch.object(m,'atualizar_matriz_global'), patch.object(m,'registrar_log'), patch.object(m,'sistema_ativo',Mock()), patch.object(m,'_grbl_global',None), patch.object(m,'SIMULADO',False):
            m.main()
        self.assertEqual(eventos,['socket','conexao_background','http'])
        grbl.conectar.assert_not_called()
        servidor.server_close.assert_called_once()

    def test_conectar_portas_sem_prensa(self):
        from unittest.mock import Mock
        handler = Mock()
        grbl = Mock()
        grbl.conectar.return_value = True
        with patch.object(m, "_grbl_global", grbl), patch.object(m, "obter_estado_modo_z", return_value={}):
            m.StudioRequestHandler._executar_acao_POST(handler, "conectar_portas", {"porta_grbl": "SIMULADO"})
        grbl.conectar.assert_called_once_with("SIMULADO")
        self.assertTrue(handler._enviar_json.call_args.args[0]["ok"])

    def test_interface(self):
        self.assertIn('<html lang="pt-BR">', m.HTML_CONCEITUAL)
        self.assertIn('DOMContentLoaded', m.HTML_CONCEITUAL)
        for antigo in ('alterarModoZ', 'definir_modo_z', 'confirmarPino44', 'confirmar_pino_ref', 'Confirmar centro do pino atual'):
            self.assertNotIn(antigo, m.HTML_CONCEITUAL)
        self.assertIn('onclick="testarNivelZ(1)"', m.HTML_CONCEITUAL)

    def test_padroes_removidos(self):
        for nome in ('flor', 'domo', 'usp', 'rampa_x', '', None):
            with self.subTest(nome=nome), self.assertRaises(ValueError):
                m.gerar_padrao_teste(nome)
        for nome in ('flor', 'domo', 'usp', 'rampa_x'):
            self.assertNotIn(f"carregarPadrao('{nome}')", m.HTML_CONCEITUAL)
        self.assertNotIn('Rampa Calibracao X', m.HTML_CONCEITUAL)
        self.assertNotIn('function carregarPadrao', m.HTML_CONCEITUAL)
        with patch.object(m, 'Image', None):
            with self.assertRaises(RuntimeError):
                m.processar_imagem_para_matriz(None)

    def test_cinza_direto_sem_ia_e_sem_z0(self):
        from PIL import Image
        imagem = Image.fromarray(np.tile(np.array([0, 32, 64, 128, 192, 255], dtype=np.uint8), (3, 1)))
        with patch.object(m, 'carregar_sessao_onnx', side_effect=AssertionError("IA nao deve ser chamada")), patch.object(m, '_segmentar_fallback_otsu', side_effect=AssertionError("Nao segmentar")):
            matriz, _ = m.processar_imagem_cinza_para_matriz(imagem)
        self.assertEqual(matriz.shape, (50, 100))
        self.assertEqual(set(np.unique(matriz)), {0, 1, 2, 4, 6, 8})
        encaixada = m.aplicar_janela_na_matriz(matriz)
        linhas, pontos, _ = m.compilar_matriz_para_estudio(encaixada)
        programa = m.analisar_gcode_hibrido('\n'.join(linhas))
        self.assertEqual(len(pontos), int(np.count_nonzero(encaixada)))
        self.assertEqual(sum(b['tipo'] == 'z' for b in programa), len(pontos))
        self.assertEqual(sum(b['tipo'] == 'xy' for b in programa), len(pontos) + int(m.VOLTAR_ORIGEM))
        self.assertTrue(all(encaixada[p['y'], p['x']] > 0 for p in pontos))
        vazia, _ = m.processar_imagem_cinza_para_matriz(Image.new('RGBA', (4, 4), (255, 255, 255, 0)))
        linhas, pontos, _ = m.compilar_matriz_para_estudio(m.aplicar_janela_na_matriz(vazia))
        self.assertEqual((linhas, pontos), ([], []))
        self.assertIn('inp-file-cinza', m.HTML_CONCEITUAL)

    def test_ultima_importacao_selecionada(self):
        import threading
        import copy
        with patch.object(m, 'estado_importacao_gcode', {"linhas": None, "programa": None, "nome": None}), patch.object(m, '_matriz_atual', None), patch.object(m, '_matriz_bruta', None), patch.object(m, '_modo_operacao_atual', "Aguardando imagem"), patch.object(m, '_gcode_atual', []), patch.object(m, '_trajetoria_atual', []), patch.object(m, 'ESTADO_ESTUDIO', copy.deepcopy(m.ESTADO_ESTUDIO)):
            repo = m.RepositorioProjetoStudio(threading.RLock())
            self.assertIsNone(repo.resumo()['trabalho_atual'])
            repo.publicar_matriz(np.ones((3, 3), dtype=np.uint8), "Imagem IA (ONNX)", True, "foto.png")
            self.assertEqual(repo.fonte_ativa(), 'matriz')
            self.assertIn('foto.png', repo.resumo()['trabalho_atual'])
            repo.importar("G21\nG90\nG54\nG1 X-130.6 Y50.7\nZ3", "teste.gcode")
            self.assertEqual(repo.fonte_ativa(), 'gcode')
            self.assertIn('teste.gcode', repo.resumo()['trabalho_atual'])
            antes = repo.resumo()
            with self.assertRaises(ValueError):
                repo.importar("G91", "invalido.gcode")
            self.assertEqual(repo.resumo(), antes)
            repo.publicar_matriz(np.ones((3, 3), dtype=np.uint8), "Imagem em tons de cinza (sem IA)", True, "relevo.png")
            self.assertEqual(repo.fonte_ativa(), 'matriz')
            self.assertIn('relevo.png', repo.resumo()['trabalho_atual'])
            self.assertFalse(repo.resumo()['gcode_importado'])
            repo.publicar_matriz(np.ones((3, 3), dtype=np.uint8), None, False)
            self.assertIn('relevo.png', repo.resumo()['trabalho_atual'])
        self.assertIn('id="trabalho-atual"', m.HTML_CONCEITUAL)
        for antigo in ('Fonte da próxima plotagem', 'bot-fonte-matriz', 'bot-fonte-gcode', 'bot-remover-gcode', 'selecionarFonteJob'):
            self.assertNotIn(antigo, m.HTML_CONCEITUAL)

    def test_interface_gcode_modal_e_historico(self):
        html = m.HTML_CONCEITUAL
        for trecho in ('id="modal-gcode"', 'id="btn-ver-gcode"', 'onclick="abrirGcode()"', 'Histórico de operações', 'id="box-logs"', "abrirModal('modal-terminal')", 'linhasGcodeAtual.join', 'object-fit: contain'):
            self.assertIn(trecho, html)
        self.assertEqual(html.count('id="box-gcode"'), 1)
        self.assertEqual(html.count('id="badge-qtd-pinos"'), 1)
        self.assertNotIn('Telemetria & Log de Eventos', html)
        self.assertNotIn('.slice(0, 180)', html)
        self.assertIn('readonly aria-label="G-code do trabalho atual"', html)

    def test_profundidade_ia_disponivel_e_sem_opcao_z_do_arquivo(self):
        from unittest.mock import Mock
        html = m.HTML_CONCEITUAL
        self.assertNotIn("usar-parametros-gcode", html)
        self.assertNotIn("alterarPreferenciaGcode", html)
        self.assertIn("seletorProf.disabled = false", html)
        self.assertIn("if (!imagemIAAtiva) return", html)
        self.assertIn("modo_profundidade: modo, niveis_cinza, processamento", html)
        for opcao in ("distancia", "luminancia", "binario"):
            self.assertIn(f'<option value="{opcao}">', html)
        handler = Mock()
        estado = {"nome_gcode":"teste.gcode", "blocos_gcode":2}
        with patch.object(m, "carregar_gcode_importado", return_value=estado) as importar:
            m.StudioRequestHandler._executar_acao_POST(handler, "carregar_gcode",
                {"nome":"teste.gcode","conteudo":"G21","usar_parametros_arquivo":True})
            importar.assert_called_once_with("G21", "teste.gcode")

    def test_gcode_simples_e_primeiro_deslocamento(self):
        programa = m.analisar_gcode_hibrido("G21\nM3 S1000\nG1 X-124.6 Y44.7\nG4 P0\nM42 P1 ; Z_LEVEL=3 GPIO=16 PULSOS=999 ON_MS=9999\nM5")
        self.assertEqual([b["tipo"] for b in programa], ["config","xy","z"])
        self.assertEqual(programa[-1]["nivel"], 3)
        self.assertNotIn("pulsos", programa[-1])
        previa = m.gerar_preview_gcode_malha(programa, posicao_inicial=(-10,20))
        self.assertEqual(previa["primeiro_deslocamento"], [[-10,20],[-124.6,44.7]])
        self.assertEqual(m.primeiro_deslocamento_programa(programa)[0], list(m.ponto_home_xy()))
        self.assertIn("desenharPrimeiroDeslocamento", m.HTML_CONCEITUAL)

    def test_controles_home_e_area_compactos(self):
        html = m.HTML_CONCEITUAL
        fixos = html.split('<div class="controles-fixos">',1)[1].split('<div class="conteudo-abas">',1)[0]
        self.assertIn('id="home-recuo-x"', fixos)
        self.assertIn('id="home-recuo-y"', fixos)
        self.assertNotIn('id="v44-confirmar-primeiro"', fixos)
        self.assertNotIn('id="v44-ref"', fixos)
        self.assertNotIn('id="lbl-avisos"', fixos)
        self.assertNotIn('Encaixe automático na área definida.', html)
        self.assertNotIn('Área ativa (', html)
        self.assertIn('Abrir Terminal G-CODE', html)
        self.assertNotIn('Parar Jog', html)
        self.assertIn('■ Abortar', html)
        self.assertNotIn('Carregue um trabalho, faça o Home XY e confira o mapa antes de iniciar.', html)
        self.assertNotIn('Isole a alimentação dos atuadores antes dos testes individuais.', html)
        self.assertIn('Desligue fisicamente a alimentação dos atuadores antes de testar.', html)
        self.assertNotIn('Sentidos do Home XY',html)
        for el in ('estado-modo-z', 'lbl-status-janela'):
            self.assertEqual(html.count(f'id="{el}"'), 1)

    def test_cabecote_z_compacto_e_feed_20000(self):
        from unittest.mock import Mock
        html = m.HTML_CONCEITUAL
        z = html.split('id="sec-z"',1)[1].split('</section>',1)[0]
        for nivel in range(1,9):
            self.assertIn(f'onclick="testarNivelZ({nivel})">Z{nivel}</button>', z)
            self.assertIn(f'id="p-nv-{nivel}"', z)
        for antigo in ('inp-feed','inp-pulsos-fixo','Todos=N','preencherPulsos','Acionamento protegido',"Teste 't'"):
            self.assertNotIn(antigo,z)
        fixos = html.split('<div class="controles-fixos">',1)[1].split('<div class="conteudo-abas">',1)[0]
        principal = html.split('<div id="aba-operacao"',1)[1].split('<div id="aba-simulacao"',1)[0]
        self.assertIn('id="inp-feed" value="900" step="0.001" min="50" max="20000"',principal)
        self.assertIn('salvarFeedXY()',principal)
        self.assertIn('onclick="testarXY44()"',principal)
        self.assertNotIn('id="inp-feed"',fixos)
        self.assertNotIn('onclick="testarXY44()"',fixos)
        home_acoes = fixos.split('<div class="home-acoes">',1)[1].split('</div>',1)[0]
        self.assertIn('id="btn-home-xy"',home_acoes)
        self.assertIn("acaoUGS('unlock')",home_acoes)
        self.assertIn("acaoUGS('soft_reset')",home_acoes)
        self.assertNotIn('modal-grbl',html)
        self.assertNotIn('consultarSettingsGrbl',html)
        self.assertIn('id="inp-cmd-term"',html)
        self.assertEqual(html.count('id="inp-feed"'),1)
        self.assertEqual(html.count('onclick="testarXY44()"'),1)
        self.assertIn('Testar sequência Z1–Z8',z)
        handler = Mock()
        with patch.object(m,'FEED_RATE',900.0), patch.object(m,'_matriz_atual',None), patch.object(m,'configurar_parametros_pulsos_z') as configurar:
            m.StudioRequestHandler._executar_acao_POST(handler,'config_cabecote',{'on_ms':10,'off_ms':0,'pausa_ms':5,'pulsos_por_nivel':list(range(1,9))})
            self.assertEqual(m.FEED_RATE,900.0)
            configurar.assert_called_once()
            m.StudioRequestHandler._executar_acao_POST(handler,'config_feed_xy',{'feed':20000.0})
            self.assertEqual(m.FEED_RATE,20000.0)
            configurar.assert_called_once()
            with self.assertRaises(ValueError):
                m.StudioRequestHandler._executar_acao_POST(handler,'config_feed_xy',{'feed':20000.001})
            self.assertEqual(m.FEED_RATE,20000.0)
        self.assertEqual(m.analisar_gcode_hibrido('G1 X-124.6 Y44.7 F20000.000')[0]['feed'],20000.0)
        with self.assertRaises(ValueError):
            m.analisar_gcode_hibrido('G1 X-124.6 Y44.7 F20000.001')

    def _grbl_xy_confirmado(self):
        grbl = m.ControladorGRBL()
        self.assertTrue(grbl.conectar('SIMULADO'))
        grbl._assinatura_home_xy = (-1, -1)
        grbl._atualizar_posicao(home_xy_referenciado=True, wco_home_xy=grbl.capturar_posicao().wco[:2])
        return grbl

    def test_recuperacao_status_preserva_home_com_wco_periodico_do_grbl_real(self):
        # GRBL real ($10=1): reports so com MPos e WCO a cada 30 parado.
        # A recuperacao confirma a origem por $# (G54+G92), sem novo Home.
        import threading
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_tipo_operacao',None), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            grbl = m.ControladorGRBL()
            self.assertTrue(grbl.conectar('SIMULADO'))
            grbl.ser.wco = [5.574, 2.074, 0.0]
            grbl.ser.wcs_offsets["G54"] = [5.574, 2.074, 0.0]
            grbl.ler_status_grbl(timeout=2)
            grbl._assinatura_home_xy = (-1, -1)
            grbl._atualizar_posicao(home_xy_referenciado=True, wco_home_xy=(5.574, 2.074))
            grbl.ser.formato_real = True
            for _ in range(3):
                grbl.ler_status_grbl(timeout=2)
            grbl.ser.configurar_diagnostico('perder_status', 1)
            grbl.atualizar_status()
            self.assertTrue(grbl._status_pendente)
            with patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                self.assertTrue(m.reservar_operacao('manual', preservar_abortamento=True))
                try:
                    ok, st = grbl.consultar_status_diagnostico()
                finally:
                    m.liberar_operacao()
                self.assertTrue(ok, st)
                self.assertIn(b'$#\n', [c.args[0] for c in escrever.call_args_list])
            self.assertTrue(grbl.capturar_posicao().home_xy_referenciado)
            self.assertTrue(grbl.posicao_trabalho_confirmada())

    def test_jog_manual_sem_home_nao_cria_referencia(self):
        import threading
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_tipo_operacao',None), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            grbl = m.ControladorGRBL()
            self.assertTrue(grbl.conectar('SIMULADO'))
            with patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                ok, detalhe = grbl.executar_jog_ugs(dx=-1,dy=0,feed=300)
                self.assertTrue(ok,detalhe)
                self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)
                self.assertIn(b'$J=G91 G21 X1.000 F120.0\n',[c.args[0] for c in escrever.call_args_list])
                self.assertFalse(grbl.mover_xy_e_aguardar(-1,0)[0])
                self.assertFalse(grbl.voltar_origem()[0])
                self.assertFalse(grbl.executar_jog_ugs(dx=26,feed=120)[0])
                self.assertIsNone(m._tipo_operacao)

    def test_jog_manual_reutiliza_configuracao_e_recupera_primeira_consulta(self):
        import threading
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_tipo_operacao',None), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            grbl = m.ControladorGRBL()
            self.assertTrue(grbl.conectar('SIMULADO'))
            self.assertTrue(grbl.consultar_configuracoes_grbl()[0])
            original = grbl._consultar_status_xy_nolock
            chamadas = []
            escritas = []
            escrever_original = grbl.ser.write
            def registrar_escrita(dados):
                escritas.append(dados)
                return escrever_original(dados)
            def consultar(*args, **kwargs):
                # Conta apenas consultas de repouso antes do Jog; o monitor
                # de movimento usa a mesma consulta em janelas curtas.
                if any(v.startswith(b'$J=') for v in escritas):
                    return original(*args, **kwargs)
                chamadas.append(1)
                return "" if len(chamadas) == 1 else original(*args, **kwargs)
            with patch.object(grbl,'_consultar_status_xy_nolock',side_effect=consultar), patch.object(grbl,'consultar_configuracoes_grbl',side_effect=AssertionError('EEPROM redundante')), patch.object(grbl.ser,'write',side_effect=registrar_escrita) as escrever:
                ok, detalhe = grbl.executar_jog_ugs(dx=-1,dy=0,feed=120)
                self.assertTrue(ok,detalhe)
                self.assertEqual(len(chamadas),2)
                dados = [c.args[0] for c in escrever.call_args_list]
                self.assertEqual(sum(v.startswith(b'$J=') for v in dados),1)
                self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)

    def test_jog_apos_reset_sem_refazer_home(self):
        import threading
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_tipo_operacao',None), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            grbl = self._grbl_xy_confirmado()
            self.assertTrue(m.reservar_operacao('manual_xy'))
            try:
                self.assertTrue(grbl.parar_grbl())
            finally:
                m.liberar_operacao()
            self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)
            self.assertTrue(m.reservar_operacao('manual_xy'))
            try:
                ok, detalhe = grbl.executar_jog_ugs(dx=-1,dy=0,feed=120)
                self.assertTrue(ok,detalhe)
                self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)
            finally:
                m.liberar_operacao()

    def test_jog_nativo_com_home_preserva_referencia(self):
        import threading
        with patch.object(m, 'SIMULADO', False), patch.object(m, 'abortar_job_evento', threading.Event()), patch.object(m, '_job_pausado', False), patch.object(m, '_paradas_em_curso', 0), patch.object(m, 'STATUS_INTERVALO_MIN_S', 0.01), patch.object(m, 'bloquear_z_fisico'):
            grbl = self._grbl_xy_confirmado()
            with patch.object(grbl.ser, 'write', wraps=grbl.ser.write) as escrever:
                ok, detalhe = grbl.executar_jog_ugs(dx=-3, dy=3, feed=300)
                self.assertTrue(ok, detalhe)
                dados = [c.args[0] for c in escrever.call_args_list]
                i = next(i for i,v in enumerate(dados) if v.startswith(b'$J='))
                self.assertEqual(sum(v.startswith(b'$J=') for v in dados),1)
                self.assertEqual(dados[i], b'$J=G91 G21 X3.000 Y3.000 F300.0\n')
                self.assertTrue(grbl.capturar_posicao().home_xy_referenciado)
                self.assertEqual(grbl.capturar_posicao().wpos[:2], (-3, 3))
                escrever.reset_mock()
                self.assertTrue(grbl.voltar_origem()[0])
                dados = [c.args[0] for c in escrever.call_args_list]
                self.assertEqual(dados[0], b'?')
                self.assertEqual(grbl.capturar_posicao().wpos[:2], (0, 0))

    def test_xy_snapshot_alterado_bloqueia_escrita(self):
        import threading
        with patch.object(m, 'SIMULADO', False), patch.object(m, 'abortar_job_evento', threading.Event()), patch.object(m, '_job_pausado', False), patch.object(m, '_paradas_em_curso', 0), patch.object(m, 'STATUS_INTERVALO_MIN_S', 0.01):
            grbl = self._grbl_xy_confirmado()
            leitura = grbl.capturar_posicao()
            grbl._atualizar_posicao()
            with patch.object(grbl.ser, 'write', wraps=grbl.ser.write) as escrever:
                ok, detalhe = grbl.enviar_comando("G21 G90 G54 G1 X3 Y3 F300", leitura_xy=leitura)
                self.assertFalse(ok, detalhe)
                self.assertIsInstance(detalhe, m.ComandoXYRevalidar)
                escrever.assert_not_called()

    def test_xy_distingue_posicao_invalida_e_divergente(self):
        import threading
        for cenario, esperado in (("invalida", "posicao invalida"), ("divergente", "posicao divergente"), ("sessao", "sessao alterada"), ("estado", "movimento interrompido"), ("hold", "hold inesperado"), ("envelope", "fora do envelope")):
            with self.subTest(cenario=cenario), patch.object(m, 'SIMULADO', False), patch.object(m, 'abortar_job_evento', threading.Event()), patch.object(m, '_job_pausado', False), patch.object(m, '_paradas_em_curso', 0), patch.object(m, 'STATUS_INTERVALO_MIN_S', 0.01):
                grbl = self._grbl_xy_confirmado()
                inicial = grbl.capturar_posicao().ultimo_status_raw
                def ler(*args, **kwargs):
                    if cenario == "sessao":
                        grbl._serial_epoch += 1
                    estado = "Jog" if cenario == "estado" else "Hold:0" if cenario == "hold" else "Idle"
                    mp = "999,0,0" if cenario == "envelope" else "0,0,0"
                    report = f"<{estado}|MPos:{mp}|WCO:0,0,0>"
                    self.assertTrue(grbl._parse_status(report))
                    if cenario == "invalida":
                        grbl.invalidar_home_xy("Teste")
                    return report
                with patch.object(m, 'ler_status_com_retentativa', return_value=inicial), patch.object(grbl, 'enviar_comando', return_value=(True, "")), patch.object(grbl, 'consultar_status_xy_job', side_effect=ler) as status, patch.object(grbl, 'parar_grbl', return_value=True) as parar:
                    epoch = grbl._serial_epoch
                    ok, resultado, _ = grbl.mover_xy_e_aguardar(-3, 3)
                    self.assertFalse(ok)
                    self.assertEqual(resultado, esperado)
                    if cenario == "divergente":
                        parar.assert_not_called()
                    else:
                        parar.assert_called_once()
                    self.assertEqual(status.call_count, m.MAX_DIVERGENCIAS_IDLE_XY if cenario == "divergente" else 1)
                    # Movimento manual usa janelas curtas dentro do prazo total.
                    self.assertLessEqual(status.call_args.args[0], m.TIMEOUT_STATUS_XY_MOV_S)
                    self.assertEqual(status.call_args.kwargs, {"epoch": epoch})

    def test_xy_revalidacao_sem_reset_e_sem_reenviar_g1(self):
        import threading
        with patch.object(m, 'SIMULADO', False), patch.object(m, 'abortar_job_evento', threading.Event()), patch.object(m, '_job_pausado', False), patch.object(m, '_paradas_em_curso', 0), patch.object(m, 'STATUS_INTERVALO_MIN_S', 0.01), patch.object(m, 'bloquear_z_fisico'):
            grbl = self._grbl_xy_confirmado()
            original = grbl.enviar_comando
            chamadas = []
            def enviar(*args, **kwargs):
                chamadas.append(args[0])
                if len(chamadas) == 1:
                    grbl._atualizar_posicao()
                return original(*args, **kwargs)
            with patch.object(grbl, 'enviar_comando', side_effect=enviar), patch.object(grbl.ser, 'write', wraps=grbl.ser.write) as escrever, patch.object(grbl, 'parar_grbl') as parar:
                ok, estado, msg = grbl.mover_xy_e_aguardar(-3, 3, feed=300)
                self.assertTrue(ok, msg)
                self.assertEqual(len(chamadas), 2)
                dados = [c.args[0] for c in escrever.call_args_list]
                self.assertEqual(sum(b'G1 X' in v for v in dados), 1)
                parar.assert_not_called()

    def test_xy_pausa_antes_do_envio_rele_posicao(self):
        import threading
        with patch.object(m, 'SIMULADO', False), patch.object(m, 'abortar_job_evento', threading.Event()), patch.object(m, '_job_pausado', False), patch.object(m, '_paradas_em_curso', 0), patch.object(m, '_tipo_operacao', 'manual_xy'), patch.object(m, 'STATUS_INTERVALO_MIN_S', 0.01):
            grbl = self._grbl_xy_confirmado()
            original = grbl.enviar_comando
            ler = grbl.consultar_status_xy_job
            chamadas = []
            reports_pausados = []
            def enviar(*args, **kwargs):
                chamadas.append(args[0])
                if len(chamadas) == 1:
                    self.assertTrue(grbl.controlar_pausa(True)[0])
                    grbl._atualizar_posicao(ultimo_status_ts=0.0)
                return original(*args, **kwargs)
            def status(*args, **kwargs):
                report = ler(*args, **kwargs)
                if m._job_pausado:
                    reports_pausados.append(report)
                    self.assertTrue(grbl.controlar_pausa(False)[0])
                return report
            with patch.object(grbl, 'enviar_comando', side_effect=enviar), patch.object(grbl, 'consultar_status_xy_job', side_effect=status), patch.object(grbl.ser, 'write', wraps=grbl.ser.write) as escrever, patch.object(grbl, 'parar_grbl') as parar:
                ok, estado, detalhe = grbl.mover_xy_e_aguardar(-3, 3)
                self.assertTrue(ok, detalhe)
                self.assertTrue(reports_pausados)
                dados = [c.args[0] for c in escrever.call_args_list]
                self.assertEqual(sum(b'G1 X' in v for v in dados), 1)
                self.assertIn(b'!', dados)
                self.assertIn(b'~', dados)
                parar.assert_not_called()

    def test_xy_pausa_em_movimento_monitora_e_retoma(self):
        import threading
        with patch.object(m, 'SIMULADO', False), patch.object(m, 'abortar_job_evento', threading.Event()), patch.object(m, '_job_pausado', False), patch.object(m, '_paradas_em_curso', 0), patch.object(m, '_tipo_operacao', 'manual_xy'), patch.object(m, 'STATUS_INTERVALO_MIN_S', 0.01):
            grbl = self._grbl_xy_confirmado()
            original = grbl.enviar_comando
            ler = grbl.consultar_status_xy_job
            reports_pausados = []
            def enviar(*args, **kwargs):
                res = original(*args, **kwargs)
                self.assertTrue(res[0], res[1])
                self.assertTrue(grbl.controlar_pausa(True)[0])
                return res
            def status(*args, **kwargs):
                report = ler(*args, **kwargs)
                if m._job_pausado:
                    reports_pausados.append(report)
                    if len(reports_pausados) == 2:
                        self.assertTrue(grbl.controlar_pausa(False)[0])
                return report
            with patch.object(grbl, 'enviar_comando', side_effect=enviar), patch.object(grbl, 'consultar_status_xy_job', side_effect=status), patch.object(grbl.ser, 'write', wraps=grbl.ser.write) as escrever, patch.object(grbl, 'parar_grbl') as parar:
                ok, estado, detalhe = grbl.mover_xy_e_aguardar(-3, 3)
                self.assertTrue(ok, detalhe)
                self.assertEqual(len(reports_pausados), 2)
                dados = [c.args[0] for c in escrever.call_args_list]
                self.assertEqual(sum(b'G1 X' in v for v in dados), 1)
                parar.assert_not_called()

    def test_xy_fim_de_curso_durante_ack(self):
        import threading
        with patch.object(m, 'SIMULADO', False), patch.object(m, 'abortar_job_evento', threading.Event()), patch.object(m, '_job_pausado', False), patch.object(m, '_paradas_em_curso', 0), patch.object(m, 'STATUS_INTERVALO_MIN_S', 0.01):
            grbl = self._grbl_xy_confirmado()
            original = grbl._ler_linha_nolock
            def ler(*args, **kwargs):
                if grbl._comando_pendente is not None and "G1 X" in grbl._comando_pendente:
                    return "<Run|MPos:0,0,0|Pn:X>"
                return original(*args, **kwargs)
            with patch.object(grbl, '_ler_linha_nolock', side_effect=ler), patch.object(grbl, 'parar_grbl', return_value=True) as parar:
                ok, estado, detalhe = grbl.mover_xy_e_aguardar(-3, 3)
                self.assertFalse(ok)
                self.assertIn("Pn:X", detalhe)
                self.assertFalse(grbl._serial_sincronizada)
                parar.assert_called_once()

    def test_xy_feed_arredondado_e_timeout_infinito_nao_movem(self):
        import threading
        with patch.object(m, 'SIMULADO', False), patch.object(m, 'abortar_job_evento', threading.Event()), patch.object(m, '_job_pausado', False), patch.object(m, '_paradas_em_curso', 0), patch.object(m, 'STATUS_INTERVALO_MIN_S', 0.01):
            grbl = self._grbl_xy_confirmado()
            with patch.object(grbl, 'enviar_comando') as enviar:
                self.assertFalse(grbl.mover_xy_e_aguardar(-3, 3, feed=0.0001)[0])
                with patch.object(grbl, 'estimar_timeout_xy', return_value=float('inf')):
                    self.assertFalse(grbl.mover_xy_e_aguardar(-3, 3)[0])
                enviar.assert_not_called()

    def test_xy_pausas_consecutivas_e_idempotentes(self):
        import threading
        with patch.object(m, 'SIMULADO', False), patch.object(m, 'abortar_job_evento', threading.Event()), patch.object(m, '_job_pausado', False), patch.object(m, '_paradas_em_curso', 0), patch.object(m, '_tipo_operacao', 'manual_xy'), patch.object(m, 'STATUS_INTERVALO_MIN_S', 0.01):
            grbl = self._grbl_xy_confirmado()
            grbl._movimento_xy_ativo = True  # G1 manual em andamento
            with patch.object(grbl.ser, 'write', wraps=grbl.ser.write) as escrever:
                with patch.object(m.time, 'monotonic', return_value=100.0):
                    self.assertTrue(grbl.controlar_pausa(True)[0])
                primeira = grbl._pausa_xy
                with patch.object(m.time, 'monotonic', return_value=101.0):
                    self.assertTrue(grbl.controlar_pausa(True)[0])
                self.assertIs(grbl._pausa_xy, primeira)
                with patch.object(m.time, 'monotonic', return_value=102.0):
                    self.assertTrue(grbl.controlar_pausa(False)[0])
                with patch.object(m.time, 'monotonic', return_value=103.0):
                    self.assertTrue(grbl.controlar_pausa(True)[0])
                with patch.object(m.time, 'monotonic', return_value=106.0):
                    self.assertTrue(grbl.controlar_pausa(False)[0])
                self.assertEqual(grbl._pausa_xy.ciclo, 2)
                self.assertEqual(grbl._pausa_xy.tempo_pausado(107.0), 5.0)
                self.assertEqual(grbl._pausa_xy.retomada, 106.0)
                self.assertEqual([c.args[0] for c in escrever.call_args_list], [b'!', b'~', b'!', b'~'])

    def test_xy_hold_exige_subestado_explicito(self):
        grbl = m.ControladorGRBL()
        for estado, esperado in (("Idle", True), ("Hold:0", True), ("Hold:1", False), ("Hold", False), ("Hold:2", False), ("Hold:01", False), ("Run", False)):
            with self.subTest(estado=estado):
                report = f"<{estado}|MPos:0,0,0>"
                self.assertTrue(grbl._parse_status(report))
                self.assertEqual(grbl._repouso_xy_confirmado(grbl.capturar_posicao(), report), esperado)

    def test_leitura_usb_transitoria_preserva_linha(self):
        import threading
        from unittest.mock import Mock
        grbl = m.ControladorGRBL()
        grbl.ser = Mock()
        grbl.ser.is_open = True
        grbl.ser.readline.side_effect = [b'<Idle|MPos:0,', InterruptedError(), BlockingIOError(), b'0,0>\n']
        with patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'TIMEOUT_LEITURA_SERIAL_S',0.001):
            tipo,linha = grbl._receber_linha_classificada_nolock(m.time.perf_counter()+1)
        self.assertEqual(tipo,'status')
        self.assertEqual(linha,'<Idle|MPos:0,0,0>')

    def test_ack_xy_atrasado_recupera_transacao_original(self):
        import threading
        from unittest.mock import Mock
        grbl = self._grbl_xy_confirmado()
        leitura = grbl.capturar_posicao()
        original = grbl._ler_linha_nolock
        chamadas = []
        def ler(limite, **kw):
            if grbl._comando_pendente and not chamadas:
                chamadas.append(1)
                while m.time.perf_counter() < limite:
                    m.time.sleep(0.001)
                return ""
            return original(limite, **kw)
        with patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(grbl,'_ler_linha_nolock',side_effect=ler), patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
            ok,resp = grbl.enviar_comando('G21 G90 G54 G1 X3 Y3 F300',timeout=0.05,leitura_xy=leitura)
            self.assertTrue(ok,resp)
            self.assertEqual(sum(b' G1 X' in c.args[0] for c in escrever.call_args_list),1)
            self.assertTrue(grbl._serial_sincronizada)

    def test_job_xy_recupera_duas_consultas_perdidas_entre_pontos(self):
        import threading
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_tipo_operacao','job'), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01), patch.object(m,'JANELA_TENTATIVA_STATUS_XY_S',0.10), patch.object(m,'JANELA_STATUS_ATRASADO_S',0.02):
            grbl=self._grbl_xy_confirmado()
            original=grbl.enviar_comando
            def enviar(*args,**kwargs):
                resultado=original(*args,**kwargs)
                if resultado[0] and ' G1 X' in args[0]:
                    grbl.ser.perder_proximos_status=2
                return resultado
            with patch.object(grbl,'enviar_comando',side_effect=enviar), patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever, patch.object(grbl,'parar_grbl') as parar, patch.object(grbl,'_ler_status_nolock',wraps=grbl._ler_status_nolock) as consultar, patch.object(grbl,'_renovar_consulta_status_nolock',wraps=grbl._renovar_consulta_status_nolock) as renovar:
                self.assertTrue(grbl.mover_xy_e_aguardar(-3,3,feed=900)[0])
                self.assertTrue(grbl.mover_xy_e_aguardar(-6,3,feed=900)[0])
                dados=[c.args[0] for c in escrever.call_args_list]
                self.assertEqual(sum(b' G1 X' in d for d in dados),2)
                self.assertTrue(grbl.posicao_trabalho_confirmada())
                parar.assert_not_called()
                # Mede a politica de consulta e renovacao, nao a latencia
                # global do runner (que pode ser suspenso pelo host).
                self.assertGreaterEqual(dados.count(b'?'),8)
                self.assertGreaterEqual(renovar.call_count,4)
                for chamada in consultar.call_args_list:
                    self.assertGreater(chamada.args[0],0)
                    self.assertLessEqual(chamada.args[0],0.10)
                    self.assertTrue(chamada.kwargs['prazo_apos_envio'])
                    self.assertIn('prazo_absoluto',chamada.kwargs)
                self.assertEqual(m.TIMEOUT_STATUS_XY_MOV_S,60.0)

    def test_janelas_de_telemetria_job_producao(self):
        self.assertEqual(m.STATUS_INTERVALO_MIN_S,0.20)
        self.assertEqual(m.JANELA_TENTATIVA_STATUS_XY_S,0.50)
        self.assertEqual(m.TIMEOUT_STATUS_XY_MOV_S,60.0)
        self.assertEqual(m.TIMEOUT_STATUS_PARADO_S,60.0)

    def test_job_status_sem_resposta_respeita_prazo_total(self):
        import threading,time
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_tipo_operacao','job'), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            grbl=self._grbl_xy_confirmado()
            inicio=time.monotonic()
            with patch.object(grbl,'_ler_status_nolock',return_value='') as ler:
                self.assertEqual(grbl.consultar_status_xy_job(0.15),'')
                self.assertGreaterEqual(ler.call_count,2)
            self.assertLess(time.monotonic()-inicio,1)

    def test_xy_status_perdido_recupera_sem_parar_nem_reenviar(self):
        import threading
        for nativo in (False, True):
            with self.subTest(nativo=nativo), patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_tipo_operacao',None), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01), patch.object(m,'TIMEOUT_STATUS_XY_MOV_S',0.3), patch.object(m,'JANELA_STATUS_ATRASADO_S',0.02):
                grbl = self._grbl_xy_confirmado()
                self.assertTrue(grbl.consultar_configuracoes_grbl()[0])
                original = grbl.enviar_comando
                def enviar(*args, **kwargs):
                    resultado = original(*args, **kwargs)
                    if resultado[0] and (args[0].startswith('$J=') or ' G1 X' in args[0]):
                        grbl.ser.perder_proximos_status = 1
                    return resultado
                with patch.object(grbl,'enviar_comando',side_effect=enviar), patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever, patch.object(grbl,'parar_grbl') as parar:
                    resultado = grbl.executar_jog_ugs(-3,3,feed=300) if nativo else grbl.mover_xy_e_aguardar(-3,3,feed=300)
                    self.assertTrue(resultado[0],resultado)
                    dados = [c.args[0] for c in escrever.call_args_list]
                    self.assertEqual(sum(v.startswith(b'$J=') or b' G1 X' in v for v in dados),1)
                    self.assertTrue(grbl.capturar_posicao().home_xy_referenciado)
                    for proibido in (b'!',b'\x18',b'\x85'):
                        self.assertNotIn(proibido,dados)
                    parar.assert_not_called()

    def test_xy_report_incompleto_durante_pausa_exige_parada(self):
        import threading
        with patch.object(m, 'SIMULADO', False), patch.object(m, 'abortar_job_evento', threading.Event()), patch.object(m, '_job_pausado', False), patch.object(m, '_paradas_em_curso', 0), patch.object(m, '_tipo_operacao', 'manual_xy'), patch.object(m, 'STATUS_INTERVALO_MIN_S', 0.01):
            grbl = self._grbl_xy_confirmado()
            original = grbl.enviar_comando
            def enviar(*args, **kwargs):
                res = original(*args, **kwargs)
                self.assertTrue(res[0], res[1])
                self.assertTrue(grbl.controlar_pausa(True)[0])
                return res
            inicial = grbl.capturar_posicao().ultimo_status_raw
            with patch.object(m, 'ler_status_com_retentativa', return_value=inicial), patch.object(grbl, 'enviar_comando', side_effect=enviar), patch.object(grbl, 'consultar_status_xy_job', return_value=''), patch.object(grbl, 'parar_grbl', return_value=True) as parar:
                ok, estado, detalhe = grbl.mover_xy_e_aguardar(-3, 3)
                self.assertFalse(ok)
                self.assertEqual(estado, 'sem status')
                self.assertNotIn('refaca Home', detalhe)
                parar.assert_called_once()

    def test_xy_classifica_transacao_pendente_e_rejeicao_local(self):
        import threading
        with patch.object(m, 'SIMULADO', False), patch.object(m, 'abortar_job_evento', threading.Event()), patch.object(m, '_job_pausado', False), patch.object(m, '_paradas_em_curso', 0), patch.object(m, 'STATUS_INTERVALO_MIN_S', 0.01):
            grbl = self._grbl_xy_confirmado()
            leitura = grbl.capturar_posicao()
            with patch.object(grbl.ser, 'write', wraps=grbl.ser.write) as escrever:
                ok, msg = grbl.enviar_comando("G1 X3 Z2", leitura_xy=leitura)
                self.assertFalse(ok)
                self.assertIsInstance(msg, m.ComandoXYNaoEnviado)
                grbl._comando_pendente = "G1 X2"
                ok, msg = grbl.enviar_comando("G1 X3 Y3", leitura_xy=leitura)
                self.assertFalse(ok)
                self.assertIsInstance(msg, m.ComandoXYFalhaProtocolo)
                escrever.assert_not_called()

    def test_xy_manual_usa_feed_configurado(self):
        from unittest.mock import Mock
        grbl = Mock()
        grbl.mover_xy_e_aguardar.return_value = (True, "ok", "")
        handler = Mock()
        with patch.object(m, '_grbl_global', grbl), patch.object(m, 'FEED_RATE', 432.0), patch.object(m, 'bloquear_z_fisico'):
            m.StudioRequestHandler._executar_acao_POST(handler, 'ir_xy_mm', {"x":-3, "y":3})
            grbl.mover_xy_e_aguardar.assert_called_once_with(-3.0, 3.0, feed=432.0)

    def test_timeout_feed_alto_respeita_limite_da_placa(self):
        grbl = m.ControladorGRBL()
        grbl.config_eeprom = {"$110":"2000", "$111":"2000", "$120":"50", "$121":"50"}
        self.assertGreaterEqual(grbl.estimar_timeout_xy(200, 0, 20000), 6.0 * m.FATOR_TIMEOUT_MOV + m.MARGEM_TIMEOUT_MOV_S)
        grbl.config_eeprom = {"$110":"150","$111":"2000"}
        self.assertGreaterEqual(grbl.estimar_timeout_xy(200, 0, 20000), 80.0 * m.FATOR_TIMEOUT_MOV + m.MARGEM_TIMEOUT_MOV_S)

    def test_conexao_usb_abaixo_seletor_ia(self):
        html = m.HTML_CONCEITUAL
        painel = html.split('<section class="right-panel">',1)[1].split('<div class="viz-split">',1)[0]
        self.assertLess(painel.index('id="sel-profundidade"'), painel.index('id="sel-porta-grbl"'))
        linha = painel.split('<div class="linha-status-trabalho">',1)[1]
        self.assertIn('id="trabalho-atual"', linha)
        self.assertIn('class="conexoes-usb"', linha)
        self.assertIn('id="sel-porta-grbl"', linha)
        self.assertNotIn('class="card conexoes-usb"', html)
        self.assertEqual(html.count('id="sel-porta-grbl"'),1)
        self.assertEqual(html.count('id="status-porta-pill"'),1)
        self.assertEqual(html.count('onclick="conectarPortas()"'),1)

    def test_abas_laterais(self):
        html = m.HTML_CONCEITUAL
        # Sem barra lateral: o painel de operacao e o unico visivel.
        self.assertNotIn('class="sidebar"', html)
        self.assertNotIn('id="tab-operacao"', html)
        self.assertIn('id="aba-operacao"', html)
        self.assertNotIn('id="tab-simulacao"', html)
        self.assertNotIn('<option value="SIMULADO">', html)
        self.assertEqual(html.count('role="tab" aria-selected='), 0)
        for passo in ('3', '5', '10'):
            self.assertIn(f'name="jog-step" value="{passo}"', html)
        self.assertEqual(html.count('type="radio" name="jog-step"'), 3)
        self.assertIn('name="jog-step" value="3" checked', html)
        self.assertIn('id="aba-simulacao" class="painel-aba" role="tabpanel" aria-labelledby="tab-simulacao" hidden', html)
        self.assertEqual(html.count('role="tabpanel"'), 2)
        principal = html.split('<div id="aba-operacao"',1)[1].split('<div id="aba-simulacao"',1)[0]
        for secao in ('posicionamento', 'area', 'z'):
            self.assertNotIn(f'id="tab-{secao}"', html)
            self.assertNotIn(f'id="aba-{secao}"', html)
            self.assertEqual(principal.count(f'id="sec-{secao}"'), 1)
        ordem = ('id="sec-area"', 'Movimentação manual', 'Mover para coordenadas XY', 'onclick="testarXY44()"', 'id="inp-feed"', 'id="sec-z"')
        indices = [principal.index(item) for item in ordem]
        self.assertEqual(indices, sorted(indices))
        linha_xy = principal.split('class="card teste-feed-xy"',1)[1].split('</section>',1)[0]
        self.assertIn('onclick="testarXY44()"', linha_xy)
        self.assertIn('id="inp-feed"', linha_xy)
        self.assertIn('onclick="salvarFeedXY()"', linha_xy)
        self.assertNotIn('id="diag-op"', principal)
        self.assertNotIn('Diagnóstico GRBL', principal)
        for removido in ('dro-mx','dro-my','dro-gx','sec-config'):
            self.assertNotIn(removido, html)
        self.assertIn('id="diag-op"', html.split('<div id="aba-simulacao"',1)[1])
        self.assertIn('class="controles-fixos"', html)
        for funcao in ('iniciarJob()', 'homeAutomatico()', 'alternarVista()', "acaoUGS('ir_zero_trabalho')", "abrirModal('modal-terminal')"):
            self.assertEqual(html.count(f'onclick="{funcao}"'), 1)
        for id_antigo in ('chk-usar-janela', 'sel-modo-janela', 'sel-wcs', 'badge-status-porta', 'janela-matriz-info'):
            self.assertNotIn(f'id="{id_antigo}"', html)
        self.assertIn('const usar = true;', html)
        self.assertIn("const modo = 'encaixar';", html)

    def test_status_quatro_eixos_e_offset_antigo(self):
        grbl = m.ControladorGRBL()
        grbl._serial_sincronizada = True
        self.assertTrue(grbl._parse_status('<Idle|MPos:0,0,0,0|WCO:-703.573,-728.323,0,0>'))
        self.assertAlmostEqual(grbl.capturar_posicao().wpos[0], -703.573)
        self.assertAlmostEqual(grbl.capturar_posicao().wpos[1], 728.323)
        self.assertFalse(grbl.posicao_trabalho_confirmada())
        with patch.object(m, 'MODO_Z_FISICO_HABILITADO', False):
            grbl.invalidar_home_xy('Reconexao')
            self.assertTrue(grbl._parse_status('<Idle|MPos:0,0,0,0>'))
            self.assertTrue(grbl.capturar_posicao().mpos_valido)
            self.assertFalse(grbl.capturar_posicao().wpos_valido)
            self.assertFalse(grbl.posicao_trabalho_confirmada())
            self.assertTrue(grbl._parse_status('<Idle|MPos:5,15,0,0|WCO:5,15,0,0>'))
            grbl._atualizar_posicao(home_xy_referenciado=True, wco_home_xy=tuple(grbl.capturar_posicao().wco[:2]))
            self.assertTrue(grbl.posicao_trabalho_confirmada())
            self.assertEqual(grbl.capturar_posicao().wpos[:2], (0,0))
            self.assertTrue(grbl._parse_status('<Idle|MPos:129.6,62.7,0,0>'))
            self.assertAlmostEqual(grbl.capturar_posicao().wpos[0], -124.6)
            self.assertAlmostEqual(grbl.capturar_posicao().wpos[1], 47.7)
            self.assertFalse(grbl._parse_status('<Idle|MPos:1,2,3,'))
            self.assertFalse(grbl.posicao_trabalho_confirmada())
            grbl._parse_status('<Idle|MPos:5,15,0,0|WCO:10,15,0,0>')
            self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)

    def test_serpentina_inferior_direita(self):
        mat = np.array([[1,0,3],[4,0,0],[6,0,8]], dtype=np.uint8)
        self.assertEqual(m.montar_pontos(mat), [(2,2,8),(2,0,3),(0,0,1),(0,1,4),(0,2,6)])
        c0,c1,r0,r1,_ = m.obter_indices_janela_plotagem()
        mat = np.zeros(m.TAMANHO_MATRIZ, dtype=np.uint8)
        mat[r0:r1+1,c0:c1+1] = 1
        _,pontos,_ = m.compilar_matriz_para_estudio(mat)
        self.assertEqual((pontos[0]['x'], pontos[0]['y']), (c1,r1))
        self.assertAlmostEqual(pontos[1]['y_mm']-pontos[0]['y_mm'], 3.0)
        self.assertEqual(m.xy_logico_grbl(-124.6,47.7), (124.6,47.7))

    def test_home_primeiro_pino_e_posicao_sem_snap(self):
        home = m.ponto_home_xy()
        self.assertEqual(home, (0.0,0.0))
        centro = m.indice_para_mm_fisico(49,83)
        self.assertEqual(centro, (-150,48))
        alvo = (-150.1,48.1)
        col,lin = m.mm_fisico_para_indice(*alvo)
        self.assertNotEqual(col, round(col))
        self.assertNotEqual(lin, round(lin))
        xy = m.indice_para_mm_fisico(col,lin)
        self.assertAlmostEqual(xy[0],alvo[0])
        self.assertAlmostEqual(xy[1],alvo[1])
        self.assertAlmostEqual(m.desvio_centro_malha_mm(*alvo), 2**0.5*0.1)
        self.assertIsNone(m.indice_continuo_na_grade(-703.573,728.323))
        self.assertLess(m.mm_fisico_para_indice(-703.573,728.323)[0],0)
        a=m.indice_para_mm_fisico(40,60)
        b=m.indice_para_mm_fisico(41,61)
        self.assertAlmostEqual(b[0]-a[0],3)
        self.assertAlmostEqual(b[1]-a[1],-3)
        self.assertEqual(m.indice_para_mm_fisico(99,99),home)
        programa=m.analisar_gcode_hibrido('G21\nG90\nG54\nG1 X-150.1 Y48.1\nZ3')
        previa=m.gerar_preview_gcode_malha(programa)
        self.assertEqual(len(previa['pontos_z_continuos']),1)
        self.assertAlmostEqual(previa['pontos_z_continuos'][0][0],col)
        self.assertAlmostEqual(previa['pontos_z_continuos'][0][1],lin)
        self.assertEqual(previa['pontos_z_continuos'][0][2],3)
        self.assertIn("projetar(posCabecote.x_mm,posCabecote.y_mm)",m.HTML_CONCEITUAL)
        self.assertIn("isoXY(posCabecote.x_mm,posCabecote.y_mm)",m.HTML_CONCEITUAL)
        self.assertIn('id="mapa-cabecote-pos"',m.HTML_CONCEITUAL)
        self.assertIn("function desenharCabecote(ctx, cx, cy)",m.HTML_CONCEITUAL)
        self.assertIn("ctx.translate(cx,cy)",m.HTML_CONCEITUAL)
        self.assertEqual(m.HTML_CONCEITUAL.count("desenharCabecote(ctx, cx, cy);"),2)
        self.assertIn("Cabeçote: posição indisponível",m.HTML_CONCEITUAL)
        self.assertIn("fora do visor",m.HTML_CONCEITUAL)
        self.assertIn("st.wpos.slice(0,2).every(Number.isFinite)",m.HTML_CONCEITUAL)

    def test_modais_do_programa_nao_repetem_preparacao_serial(self):
        from unittest.mock import Mock
        grbl = Mock()
        programa = m.analisar_gcode_hibrido("G21 G90 G54\nG21\nG90\nG54\nG1 X-124 Y44.7")
        cfg = m.capturar_snapshot_parametros_job()
        for bloco in programa[:-1]:
            m.executar_bloco_hibrido(grbl, bloco, {"config_job": cfg})
        grbl.enviar_comando.assert_not_called()
        with self.assertRaises(RuntimeError):
            m.executar_bloco_hibrido(grbl, {"tipo": "config", "comando": "G91"}, {"config_job": cfg})

    def test_comando_bloqueado_nao_aparece_como_tx(self):
        from unittest.mock import Mock
        grbl = m.ControladorGRBL()
        grbl.ser = Mock()
        with patch.object(m, 'operacao_cancelada', return_value=True), patch.object(m, 'registrar_terminal') as log:
            self.assertFalse(grbl.enviar_comando("G21")[0])
            grbl.ser.write.assert_not_called()
            self.assertFalse(any(c.args[0] == "TX" for c in log.call_args_list))

    def test_calibracao_invalida_nao_chega_a_serial(self):
        from unittest.mock import Mock
        grbl = m.ControladorGRBL()
        grbl.ser = Mock()
        for comando in ("$100=", "$101=-1", "$110=nan", "$120=0", "$121=1.2.3", "$101=2\nG1 X1"):
            self.assertFalse(grbl.enviar_comando(comando)[0], comando)
        grbl.ser.write.assert_not_called()

    def test_teste_xy_recupera_status_parado_em_janelas_curtas(self):
        import threading
        with patch.object(m, 'SIMULADO', False), patch.object(m, '_tipo_operacao', 'job'), patch.object(m, '_job_progresso', {'origem': 'teste_xy'}), patch.object(m, 'abortar_job_evento', threading.Event()), patch.object(m, '_paradas_em_curso', 0), patch.object(m, 'z_em_execucao', threading.Event()):
            grbl = self._grbl_xy_confirmado()
            report = grbl.capturar_posicao().ultimo_status_raw
            with patch.object(grbl, '_ler_status_nolock', side_effect=['', '', '', '', report, report]) as ler:
                self.assertEqual(m.ler_status_com_retentativa(grbl), report)
                self.assertEqual(ler.call_count, 6)
                self.assertLessEqual(ler.call_args.args[0],m.JANELA_TENTATIVA_STATUS_XY_S)
                self.assertTrue(ler.call_args.kwargs['prazo_apos_envio'])
            def cancelar(*args, **kwargs):
                m.abortar_job_evento.set()
                return ''
            with patch.object(grbl, '_ler_status_nolock', side_effect=cancelar) as ler:
                self.assertEqual(m.ler_status_com_retentativa(grbl), '')
                ler.assert_called_once()

    def test_teste_xy_aguarda_ack_modal_atrasado_sem_reenvio(self):
        import threading, time
        with patch.object(m, 'SIMULADO', False), patch.object(m, '_tipo_operacao', 'job'), patch.object(m, '_job_progresso', {'origem': 'teste_xy'}), patch.object(m, 'abortar_job_evento', threading.Event()), patch.object(m, '_job_pausado', False), patch.object(m, '_paradas_em_curso', 0), patch.object(m, 'z_em_execucao', threading.Event()), patch.object(m, 'TIMEOUT_OK_GRBL', 0.01):
            grbl = self._grbl_xy_confirmado()
            respostas = iter(['', '', 'ok'])
            def ler(*args, **kwargs):
                time.sleep(0.02)
                return next(respostas)
            with patch.object(grbl, '_ler_linha_nolock', side_effect=ler) as leitura, patch.object(grbl.ser, 'write', wraps=grbl.ser.write) as escrever:
                self.assertTrue(grbl.enviar_comando(m.MODAIS_GRBL_XY)[0])
                self.assertEqual(leitura.call_count, 3)
                escrever.assert_called_once_with((m.MODAIS_GRBL_XY + '\n').encode())

    def test_preparacao_grbl_rejeita_status_inapto(self):
        grbl = m.ControladorGRBL()
        grbl.ser = object()
        grbl.conexao_real = True
        with patch.object(m, 'SIMULADO', False), patch.object(m, 'ler_status_com_retentativa', return_value='<Alarm|MPos:0,0,0>'), patch.object(grbl, 'enviar_comando') as enviar:
            self.assertEqual(grbl.preparar_grbl(), "")
            enviar.assert_not_called()
        with patch.object(m, 'SIMULADO', False), patch.object(m, 'ler_status_com_retentativa', side_effect=['<Idle|MPos:0,0,0>', '<Idle|MPos:0,0,0>']), patch.object(grbl, 'enviar_comando', return_value=(True, "")) as enviar:
            self.assertEqual(grbl.preparar_grbl(), '<Idle|MPos:0,0,0>')
            enviar.assert_called_once_with("G21 G90 G54", logar=False)
        with patch.object(m, 'SIMULADO', False), patch.object(m, 'ler_status_com_retentativa', side_effect=['<Idle|MPos:0,0,0>', '<Idle|MPos:0,0,0|Pn:X>']), patch.object(grbl, 'enviar_comando', return_value=(True, "")):
            self.assertEqual(grbl.preparar_grbl(), "")

    def test_nova_sessao_serial_preserva_politica_de_banner(self):
        grbl = m.ControladorGRBL()
        grbl._comando_pendente = "G1 X1"
        grbl._status_pendente = True
        grbl._faltas_status = 2
        epoch = grbl._serial_epoch
        with grbl._write_lock:
            grbl._nova_sessao_serial_nolock(sincronizada=False, aguarda_banner=True, exige_banner=True)
        self.assertEqual(grbl._serial_epoch, epoch + 1)
        self.assertFalse(grbl._serial_sincronizada)
        self.assertTrue(grbl._aguarda_banner)
        self.assertTrue(grbl._exige_banner_reset)
        self.assertFalse(grbl._inicio_sem_banner_permitido)
        self.assertFalse(grbl._reset_sem_banner_permitido)
        self.assertIsNone(grbl._comando_pendente)
        self.assertFalse(grbl._status_pendente)
        self.assertEqual(grbl._faltas_status, 0)

    def test_parar_jog_aborta_g1_sem_lock_de_leitura(self):
        import threading
        from unittest.mock import Mock
        grbl = m.ControladorGRBL()
        grbl.ser = Mock()
        grbl.ser.write.side_effect = lambda b: len(b)
        with patch.object(m, 'abortar_job_evento', threading.Event()), patch.object(m, '_job_pausado', False), patch.object(m, '_tipo_operacao', None), patch.object(m, '_paradas_em_curso', 0):
            self.assertTrue(m.reservar_operacao('manual_xy'))
            grbl._atualizar_posicao(home_xy_referenciado=True)
            with grbl.lock:
                self.assertTrue(grbl.parar_grbl())
            self.assertEqual([c.args[0] for c in grbl.ser.write.call_args_list], [b'!', b'\x18'])
            self.assertTrue(m.abortar_job_evento.is_set())
            self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)
            self.assertFalse(m.reservar_operacao('home'))
            self.assertFalse(grbl.controlar_pausa(False)[0])
            self.assertFalse(grbl.enviar_comando('G1 X1 Y1')[0])
            self.assertEqual(grbl.ser.write.call_count, 2)
            m.liberar_operacao()
            self.assertTrue(m.reservar_operacao('home'))
            self.assertFalse(m.abortar_job_evento.is_set())
            m.liberar_operacao()

    def test_estado_unico_e_evento_de_cancelamento(self):
        import threading
        with patch.object(m, 'abortar_job_evento', threading.Event()), patch.object(m, '_tipo_operacao', None), patch.object(m, '_paradas_em_curso', 0), patch.object(m, '_job_pausado', False):
            self.assertFalse(m.reservar_operacao(None))
            for tipo in ('job', 'home', 'manual_xy', 'manual'):
                self.assertTrue(m.reservar_operacao(tipo))
                self.assertEqual(m._tipo_operacao, tipo)
                for outra in ('job', 'home', 'manual_xy', 'manual'):
                    self.assertFalse(m.reservar_operacao(outra))
                m.iniciar_solicitacao_parada()
                try:
                    self.assertTrue(m.operacao_cancelada())
                    m.liberar_operacao()
                    self.assertFalse(m.reservar_operacao('home'))
                finally:
                    m.finalizar_solicitacao_parada()
                self.assertTrue(m.abortar_job_evento.is_set())
            self.assertTrue(m.reservar_operacao('home'))
            self.assertFalse(m.abortar_job_evento.is_set())
            m.liberar_operacao()

    def test_reserva_nao_apaga_parada_em_curso(self):
        import threading
        with patch.object(m, 'abortar_job_evento', threading.Event()), patch.object(m, '_job_pausado', False), patch.object(m, '_tipo_operacao', None), patch.object(m, '_paradas_em_curso', 0):
            m.iniciar_solicitacao_parada()
            try:
                for tipo in ('home', 'job', 'manual_xy'):
                    self.assertFalse(m.reservar_operacao(tipo))
                self.assertTrue(m.abortar_job_evento.is_set())
            finally:
                m.finalizar_solicitacao_parada()
            self.assertTrue(m.reservar_operacao('home'))
            m.liberar_operacao()

    def test_abortamento_durante_preflight_nao_inicia_thread(self):
        import threading
        grbl = m.ControladorGRBL()
        motor = m.MotorExecucaoGCode(grbl, [])
        def preflight():
            m.iniciar_solicitacao_parada()
            m.finalizar_solicitacao_parada()
            return True
        with patch.object(m, 'abortar_job_evento', threading.Event()), patch.object(m, '_job_pausado', False), patch.object(m, '_tipo_operacao', None), patch.object(m, '_paradas_em_curso', 0), patch.object(motor, 'validar_preflight_reservado', side_effect=preflight), patch.object(m.threading, 'Thread') as thread:
            self.assertFalse(motor.iniciar())
            thread.assert_not_called()
            self.assertTrue(m.abortar_job_evento.is_set())
            self.assertIsNone(m._tipo_operacao)

    def test_parada_tenta_reset_mesmo_se_hold_falhar(self):
        import threading
        from unittest.mock import Mock
        grbl = m.ControladorGRBL()
        grbl.ser = Mock()
        grbl.ser.write.side_effect = [OSError('USB'), 1]
        with patch.object(m, 'abortar_job_evento', threading.Event()), patch.object(m, '_job_pausado', False), patch.object(m, '_paradas_em_curso', 0):
            self.assertFalse(grbl.parar_grbl())
            self.assertEqual([c.args[0] for c in grbl.ser.write.call_args_list], [b'!', b'\x18'])
            self.assertTrue(m.abortar_job_evento.is_set())
            self.assertEqual(m._paradas_em_curso, 0)

    def test_buffer_preserva_fragmentos_e_varias_linhas(self):
        import time
        from collections import deque
        from unittest.mock import Mock
        grbl = m.ControladorGRBL()
        fila = deque([b'<Idle|MPos:124.600,'])
        grbl.ser = Mock()
        def ler():
            if fila:
                return fila.popleft()
            time.sleep(0.001)
            return b''
        grbl.ser.readline.side_effect = ler
        with grbl.lock:
            self.assertEqual(grbl._ler_linha_nolock(time.perf_counter()+0.015), '')
            self.assertEqual(bytes(grbl._rx_buffer), b'<Idle|MPos:124.600,')
            fila.append(b'47.700,0,0>\r\nok\r\n')
            self.assertEqual(grbl._ler_linha_nolock(time.perf_counter()+0.1), '<Idle|MPos:124.600,47.700,0,0>')
            self.assertEqual(grbl._ler_linha_nolock(time.perf_counter()+0.1), 'ok')
            self.assertEqual(bytes(grbl._rx_buffer), b'')

    def test_timeout_ack_nao_aceita_ok_antigo_e_exige_banner(self):
        import time, threading
        from collections import deque
        from unittest.mock import Mock
        grbl = m.ControladorGRBL()
        grbl._serial_sincronizada = True
        fila, escritos = deque(), []
        grbl.ser = Mock()
        def ler():
            if fila:
                return fila.popleft()
            time.sleep(0.001)
            return b''
        def escrever(dados):
            escritos.append(dados)
            if dados == b'\x18':
                fila.append(b"Grbl 1.1h ['$' for help]\r\n")
            elif dados == b'G21\n':
                fila.append(b'ok\r\n')
            return len(dados)
        grbl.ser.readline.side_effect = ler
        grbl.ser.write.side_effect = escrever
        with patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'_tipo_operacao',None):
            self.assertFalse(grbl.enviar_comando('G1 X1 Y1',timeout=0.015)[0])
            self.assertFalse(grbl._serial_sincronizada)
            fila.append(b'ok\r\n')
            self.assertFalse(grbl.enviar_comando('G1 X2 Y2',timeout=0.015)[0])
            self.assertEqual(escritos,[b'G1 X1 Y1\n'])
            self.assertTrue(grbl.parar_grbl())
            self.assertTrue(m.reservar_operacao('home'))
            try:
                self.assertTrue(grbl.enviar_comando('G21',timeout=0.1)[0])
                self.assertEqual(escritos,[b'G1 X1 Y1\n',b'!',b'\x18',b'G21\n'])
                self.assertTrue(grbl._serial_sincronizada)
                self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)
            finally:
                m.liberar_operacao()

    def test_status_atrasado_nao_confirma_nova_posicao(self):
        import time, threading
        from collections import deque
        from unittest.mock import Mock
        grbl = m.ControladorGRBL()
        grbl._serial_sincronizada = True
        fila, escritos = deque(), []
        grbl.ser = Mock()
        def ler():
            if fila:
                return fila.popleft()
            time.sleep(0.001)
            return b''
        def escrever(dados):
            escritos.append(dados)
            if len(escritos) == 2:
                fila.append(b'<Idle|MPos:5,15,0,0|WCO:5,15,0,0>\r\n')
            return len(dados)
        grbl.ser.readline.side_effect = ler
        grbl.ser.write.side_effect = escrever
        with patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_paradas_em_curso',0), patch.object(m,'STATUS_INTERVALO_MIN_S',0):
            self.assertEqual(grbl.ler_status_grbl(timeout=0.015),'')
            self.assertTrue(grbl._status_pendente)
            fila.append(b'<Idle|MPos:700,728,0,0|WCO:0,0,0,0>\r\n')
            self.assertIn('MPos:5,15',grbl.ler_status_grbl(timeout=0.1))
            self.assertEqual(escritos,[b'?',b'?'])
            self.assertEqual(grbl.capturar_posicao().mpos[:2],(5,15))
            self.assertEqual(grbl.capturar_posicao().wpos[:2],(0,0))
            self.assertFalse(grbl._status_pendente)

    def test_tres_esperas_em_idle_nao_invalidam_home_por_contador(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'_grbl_global',grbl), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            self.assertTrue(grbl.executar_home_xy_chaves(**vars(m.ConfiguracaoHomeXY.validar(seguranca_confirmada=True)))[0])
            grbl.ser.atraso_proximo_status_s=0.30
            with patch.object(m,'_tipo_operacao','job'):
                for _ in range(3):
                    self.assertFalse(grbl.ler_status_grbl(timeout=0.02))
                self.assertTrue(grbl.capturar_posicao().home_xy_referenciado)
                self.assertTrue(grbl._serial_sincronizada)
                self.assertFalse(grbl.capturar_posicao().recente())
                self.assertFalse(grbl.posicao_trabalho_confirmada())
                status,leitura=m.consultar_status_para_z(grbl)
                self.assertTrue(status.startswith('<Idle|'))
                self.assertTrue(grbl.posicao_trabalho_confirmada(leitura))

    def test_status_sem_resposta_nao_dessincroniza_por_contagem(self):
        import time, threading
        from unittest.mock import Mock
        grbl = m.ControladorGRBL()
        grbl._serial_sincronizada = True
        grbl._atualizar_posicao(home_xy_referenciado=True)
        grbl.ser = Mock()
        grbl.ser.write.side_effect = lambda b: len(b)
        def ler():
            time.sleep(0.001)
            return b''
        grbl.ser.readline.side_effect = ler
        with patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_paradas_em_curso',0):
            for _ in range(10):
                self.assertEqual(grbl.ler_status_grbl(timeout=0.015),'')
            self.assertEqual(grbl.ser.write.call_count,1)
            self.assertTrue(grbl._serial_sincronizada)
            self.assertTrue(grbl.capturar_posicao().home_xy_referenciado)
            self.assertFalse(grbl.capturar_posicao().recente())
            self.assertFalse(grbl.posicao_trabalho_confirmada())

    def test_configuracao_consulta_nao_reutiliza_cache(self):
        import threading
        from unittest.mock import Mock
        grbl = m.ControladorGRBL()
        grbl._serial_sincronizada = True
        grbl.config_eeprom = {'$21':'1','$22':'1','$130':'1500'}
        grbl.ser = Mock()
        grbl.ser.write.side_effect = lambda b: len(b)
        grbl.ser.readline.side_effect = [b'$21=0\r\n$22=0\r\nok\r\n']
        with patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False):
            ok,_,cfg = grbl.consultar_configuracoes_grbl()
            self.assertTrue(ok)
            self.assertEqual(cfg,{'$21':'0','$22':'0'})

    def test_snapshot_imutavel_e_offset_periodico(self):
        from dataclasses import FrozenInstanceError
        grbl = m.ControladorGRBL()
        grbl._serial_sincronizada = True
        self.assertTrue(grbl._parse_status('<Idle|MPos:5,15,0,0|WCO:5,15,0,0>'))
        a = grbl.capturar_posicao()
        self.assertEqual(a.wpos, (0,0,0))
        self.assertEqual(a.mpos, (5,15,0))
        with self.assertRaises(FrozenInstanceError):
            a.estado = 'RUN'
        with self.assertRaises(TypeError):
            a.mpos[0] = 999
        copia = list(a.mpos)
        copia[0] = 999
        self.assertEqual(grbl.capturar_posicao().mpos, (5,15,0))
        self.assertTrue(grbl._parse_status('<Idle|MPos:129.6,62.7,0,0>'))
        b = grbl.capturar_posicao()
        self.assertGreater(b.revisao,a.revisao)
        self.assertEqual(a.mpos,(5,15,0))
        self.assertEqual(b.wco,a.wco)
        self.assertAlmostEqual(b.wpos[0],-124.6)
        self.assertAlmostEqual(b.wpos[1],47.7)
        self.assertFalse(grbl._parse_status('<Idle|MPos:1,2,3|MPos:4,5,6>'))
        self.assertFalse(grbl.capturar_posicao().status_valido)

    def test_interpretador_report_puro_e_propriedades_removidas(self):
        grbl = m.ControladorGRBL()
        anterior = grbl.capturar_posicao()
        estado, mp, wp, wc = grbl._interpretar_report_grbl('<Idle|MPos:5,15,0,0|WPos:0,0,0,0>')
        self.assertEqual((estado,mp,wp,wc),('IDLE',(5,15,0),(0,0,0),(5,15,0)))
        self.assertIs(grbl.capturar_posicao(), anterior)
        for invalido in ('<Idle|MPos:1,2,3|MPos:4,5,6>', '<Idle|MPos:5,15,0|WPos:0,0,0|WCO:0,0,0>', '<Idle|MPos:inf,0,0>', '<Idle|MPos:1,2,3'):
            with self.assertRaises(ValueError):
                grbl._interpretar_report_grbl(invalido)
        for antigo in ('mpos','wpos','wpos_grbl','wco','estado','pinos_pn',
                       'ultimo_status_raw','ultimo_status_ts','status_valido',
                       'mpos_valido','wpos_valido','wco_valido','home_xy_referenciado','status_recente'):
            self.assertFalse(hasattr(grbl, antigo), antigo)

    def test_confirmacao_home_revalida_snapshot_e_geometria(self):
        grbl = m.ControladorGRBL()
        grbl._serial_sincronizada = True
        status = '<Idle|MPos:5,15,0|WCO:5,15,0>'
        self.assertTrue(grbl._parse_status(status))
        leitura = grbl.capturar_posicao()
        with patch.object(m,'operacao_cancelada',return_value=False):
            self.assertTrue(grbl._leitura_home_valida(leitura,status,(5,15)))
            self.assertFalse(grbl._confirmar_home_posicao(leitura,status,(6,15)))
            self.assertTrue(grbl._parse_status(status))
            self.assertFalse(grbl._confirmar_home_posicao(leitura,status,(5,15)))
            atual = grbl.capturar_posicao()
            with patch.object(m,'operacao_cancelada',return_value=True):
                self.assertFalse(grbl._confirmar_home_posicao(atual,status,(5,15)))
            self.assertTrue(grbl._confirmar_home_posicao(atual,status,(5,15)))
            self.assertTrue(grbl.capturar_posicao().home_xy_referenciado)

    def test_snapshot_referencia_invalidada_e_sem_wco_novo(self):
        grbl = m.ControladorGRBL()
        grbl._serial_sincronizada = True
        self.assertTrue(grbl._parse_status('<Idle|MPos:5,15,0,0|WCO:5,15,0,0>'))
        grbl._atualizar_posicao(home_xy_referenciado=True,wco_home_xy=(5,15))
        a = grbl.capturar_posicao()
        self.assertTrue(grbl.posicao_trabalho_confirmada(a))
        grbl.invalidar_home_xy('Nova sessao')
        b = grbl.capturar_posicao()
        self.assertTrue(a.home_xy_referenciado)
        self.assertFalse(b.home_xy_referenciado)
        self.assertFalse(grbl.posicao_trabalho_confirmada(a))
        grbl._serial_epoch += 1
        self.assertTrue(grbl._parse_status('<Idle|MPos:0,0,0,0>'))
        c = grbl.capturar_posicao()
        self.assertTrue(c.mpos_valido)
        self.assertFalse(c.wpos_valido)
        self.assertFalse(c.wco_valido)
        self.assertFalse(c.home_xy_referenciado)

    def test_snapshot_rejeita_idle_sem_coordenadas_e_wco_incoerente(self):
        grbl = m.ControladorGRBL()
        grbl._serial_sincronizada = True
        self.assertFalse(grbl._parse_status('<Idle|FS:0,0>'))
        self.assertFalse(grbl._parse_status('<Idle|MPos:5,15,0|WPos:0,0,0|WCO:0,0,0>'))
        self.assertFalse(grbl.capturar_posicao().status_valido)
        self.assertTrue(grbl._parse_status('<Idle|WPos:0,0,0,0>'))
        self.assertFalse(grbl.capturar_posicao().mpos_valido)
        self.assertFalse(grbl.posicao_trabalho_confirmada())

    def test_snapshot_api_usa_leitura_unica(self):
        import inspect
        fonte = inspect.getsource(m.StudioRequestHandler.do_GET)
        self.assertIn('leitura = _grbl_global.capturar_posicao()', fonte)
        self.assertIn('"wpos": leitura.wpos if posicao_valida else None', fonte)
        self.assertNotIn('_grbl_global.wpos', fonte)
        for campo in ('revisao_posicao','sessao_serial','mpos_valido','wpos_valido',
                      'wco_valido','wpos_grbl','mpos','wco','wcs'):
            self.assertNotIn(f'"{campo}":', fonte)
        for campo in ('posicao_valida','status_recente','serial_sincronizada',
                      'pinos_ativos','home_xy','diagnostico_simulacao'):
            self.assertIn(f'"{campo}":', fonte)

    def test_report_sem_telemetria_ugs_obsoleta(self):
        grbl = m.ControladorGRBL()
        grbl._serial_sincronizada = True
        self.assertTrue(grbl._parse_status('<Idle|MPos:150,48,0,0|WCO:0,0,0,0|FS:200,0|Ov:100,50,100>'))
        leitura = grbl.capturar_posicao()
        self.assertEqual(leitura.wpos, (-150,48,0))
        self.assertEqual(leitura.mpos, (150,48,0))
        self.assertFalse(hasattr(leitura, 'wpos_grbl'))
        for campo in ('fs_atual','feed_override','rapid_override','spindle_override'):
            self.assertFalse(hasattr(grbl, campo))
        for regex in ('RE_FS_GRBL','RE_OV_GRBL'):
            self.assertFalse(hasattr(m, regex))

    def test_posicao_confirmada_captura_uma_vez(self):
        grbl = m.ControladorGRBL()
        grbl._serial_sincronizada = True
        self.assertTrue(grbl._parse_status('<Idle|MPos:5,15,0|WCO:5,15,0>'))
        grbl._atualizar_posicao(home_xy_referenciado=True,wco_home_xy=(5,15))
        with patch.object(grbl,'capturar_posicao',wraps=grbl.capturar_posicao) as captura:
            self.assertTrue(grbl.posicao_trabalho_confirmada())
            captura.assert_called_once()

    def test_home_config_unica_sem_sentido_incompativel(self):
        cfg = m.ConfiguracaoHomeXY.validar(seguranca_confirmada=True)
        self.assertEqual((cfg.direcao_x,cfg.direcao_y),(-1,-1))
        self.assertEqual((cfg.recuo,cfg.recuo_y),(14,7.3))
        self.assertEqual((cfg.curso_x,cfg.curso_y),(300,300))
        self.assertEqual(cfg.passo,100.0)
        self.assertEqual(m.HOME_MAX_TRECHO_MM,100.0)
        ajustada = m.ConfiguracaoHomeXY.validar(seguranca_confirmada=True,recuo=3.5,recuo_y=7.5)
        self.assertEqual((ajustada.recuo,ajustada.recuo_y),(3.5,7.5))
        ampliada = m.ConfiguracaoHomeXY.validar(seguranca_confirmada=True,recuo=100,recuo_y=75)
        self.assertEqual((ampliada.recuo,ampliada.recuo_y),(100,75))
        for invalido in ({"direcao_x":1},{"direcao_y":1},{"recuo_y":0},{"recuo":101},{"recuo_y":float("nan")},
                         {"coord_x":1},{"curso_x":301},{"passo":101},{"feed":float("nan")}):
            with self.subTest(invalido=invalido), self.assertRaises(ValueError):
                m.ConfiguracaoHomeXY.validar(seguranca_confirmada=True,**invalido)
        with self.assertRaises(ValueError):
            m.ConfiguracaoHomeXY.validar()

    def test_home_recuo_editavel_api_e_interface(self):
        from unittest.mock import Mock
        handler = Mock()
        with patch.object(m, 'iniciar_home_xy_em_background', return_value=(True, 'ok')) as iniciar:
            m.StudioRequestHandler._executar_acao_POST(handler, 'iniciar_home_xy',
                {'seguranca_confirmada': True, 'recuo_x': 35.5, 'recuo_y': 100})
            self.assertEqual(iniciar.call_args.kwargs['recuo'], 35.5)
            self.assertEqual(iniciar.call_args.kwargs['recuo_y'], 100)
            m.StudioRequestHandler._executar_acao_POST(handler, 'iniciar_home_xy',
                {'seguranca_confirmada': True, 'recuo_x': 0, 'recuo_y': 7.5})
            self.assertEqual(iniciar.call_count, 1)
            m.StudioRequestHandler._executar_acao_POST(handler, 'iniciar_home_xy',
                {'seguranca_confirmada': True})
            self.assertEqual(iniciar.call_args.kwargs['recuo'], 14.0)
            self.assertEqual(iniciar.call_args.kwargs['recuo_y'], 7.3)
        html = m.HTML_CONCEITUAL
        self.assertIn('id="home-recuo-x" type="number" min="0.1" max="100" step="0.1" value="14"', html)
        self.assertIn('id="home-recuo-y" type="number" min="0.1" max="100" step="0.1" value="7.3"', html)
        self.assertNotIn('smartv46.home.recuos', html)
        self.assertIn('id="home-recuo-x"', html)
        self.assertIn('id="home-recuo-y" type="number" min="0.1" max="100"', html)
        self.assertIn('id="home-recuo-x" type="number" min="0.1" max="100"', html)
        funcao = html.split('async function homeAutomatico() {', 1)[1].split('async function irXY44()', 1)[0]
        self.assertNotIn('confirm(', funcao)
        self.assertIn('recuo_x:x,recuo_y:y', funcao)

    def test_diagnostico_fisico_confirmacao_na_interface_e_log_rejeitado(self):
        from unittest.mock import Mock
        html = m.HTML_CONCEITUAL
        trecho = html.split("async function testarFisicoXY(direcao)",1)[1].split("async function pararDiagnosticoFisico()",1)[0]
        self.assertIn('id="diag-fisico-confirmacao"', html)
        self.assertIn('id="diag-fisico-tentativa"', html)
        self.assertNotIn("confirm(", trecho)
        self.assertLess(trecho.index("if (!confirmacao.checked)"), trecho.index("apiPost('diagnostico_fisico_xy'"))
        self.assertLess(trecho.index("confirmacao.checked = false;", trecho.index("if (!confirmacao.checked)")), trecho.index("apiPost('diagnostico_fisico_xy'"))
        grbl = Mock()
        grbl.diagnosticar_movimento_xy.return_value = (False, "Maquina ocupada.", None)
        handler = Mock()
        with patch.object(m, "_grbl_global", grbl), patch.object(m, "registrar_log") as log:
            m.StudioRequestHandler._executar_acao_POST(handler, "diagnostico_fisico_xy",
                {"direcao":"Y-", "distancia":1, "feed":60, "seguranca_confirmada":True})
            grbl.diagnosticar_movimento_xy.assert_called_once_with("Y-",1,60,True)
            self.assertEqual(handler._enviar_json.call_args.args[1], 409)
            self.assertIn("solicitado", log.call_args_list[0].args[0])
            self.assertIn("rejeitado/interrompido", log.call_args_list[1].args[0])
            self.assertIn("Maquina ocupada.", log.call_args_list[1].args[0])

    def test_diagnostico_fisico_xy_um_jog_sem_home(self):
        import threading
        grbl = m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_tipo_operacao',None), patch.object(m,'_job_pausado',False), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01), patch.object(m,'MODO_Z_FISICO_HABILITADO',False):
            self.assertTrue(grbl.conectar('SIMULADO'))
            # Porta virtual com flags de bancada para exercitar o caminho fisico sem hardware.
            with patch.object(grbl,'conexao_real',True), patch.object(grbl,'modo_simulacao',False), patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                for args in (('Y-',1,60,False), ('Z+',1,60,True), ('Y-',3,60,True), ('Y-',1,300,True), ('XY-',10,60,True), ('Y-',10,120,True), ('Y-',11,60,True)):
                    self.assertFalse(grbl.diagnosticar_movimento_xy(*args)[0])
                escrever.assert_not_called()
                ok, msg, delta = grbl.diagnosticar_movimento_xy('Y-',1,60,True)
                self.assertTrue(ok,msg)
                self.assertAlmostEqual(delta[1],-1,places=2)
                self.assertAlmostEqual(delta[0],0,places=2)
                escritas=[c.args[0] for c in escrever.call_args_list]
                self.assertEqual([v for v in escritas if v.startswith(b'$J=')],[b'$J=G91 G21 Y-1.000 F60.0\n'])
                self.assertFalse(any(v.startswith((b'G10',b'G92')) for v in escritas))
                self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)
                self.assertIsNone(m._tipo_operacao)
                self.assertFalse(m.MODO_Z_FISICO_HABILITADO)
                # Teste de 10 mm sem contato virtual com a chave.
                grbl.ser.home_simulado_y = -30.0
                escrever.reset_mock()
                ok, msg, delta = grbl.diagnosticar_movimento_xy('Y-',10,60,True)
                self.assertTrue(ok,msg)
                self.assertAlmostEqual(delta[1],-10,places=2)
                self.assertAlmostEqual(delta[0],0,places=2)
                self.assertEqual([v.args[0] for v in escrever.call_args_list if v.args[0].startswith(b'$J=')],[b'$J=G91 G21 Y-10.000 F60.0\n'])
                self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)
                self.assertIn('<option value="10">10 (um eixo)</option>', m.HTML_CONCEITUAL)
                grbl.ser.configurar_diagnostico('chave','acionada','Y')
                escrever.reset_mock()
                self.assertFalse(grbl.diagnosticar_movimento_xy('X+',1,60,True)[0])
                self.assertFalse(any(c.args[0].startswith(b'$J=') for c in escrever.call_args_list))

    def test_home_simulado_completo(self):
        import threading
        grbl = m.ControladorGRBL()
        with patch.object(m,'_grbl_global',grbl), patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'MODO_Z_FISICO_HABILITADO',False):
            self.assertTrue(grbl.conectar('SIMULADO'))
            # O Home depende da distancia percorrida entre amostras. A
            # escala 12x comprime o deslocamento, mas nao a cadencia serial,
            # simulando ate 12x a velocidade nominal junto das chaves.
            # Neste teste de contato/recuo use tempo fisico nominal e mantenha
            # a cadencia real de 200 ms e os recuos originais do teste.
            grbl.ser.escala_tempo_jog = 1.0
            # Contatos em distancias distintas exercitam busca simultanea e retomada de um eixo.
            grbl.ser.home_simulado_x = -10.0
            grbl.ser.home_simulado_y = -23.0
            cfg = m.ConfiguracaoHomeXY.validar(seguranca_confirmada=True,recuo=3.5,recuo_y=7.5)
            with patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                ok,msg = grbl.executar_home_xy_chaves(**vars(cfg))
                self.assertTrue(ok,msg)
                escritas = [c.args[0] for c in escrever.call_args_list]
                self.assertEqual(escritas.count(b'G21 G90 G54\n'), 1)
                self.assertFalse(any(v in escritas for v in (b'G21\n', b'G90\n', b'G54\n')))
                jogs=[v for v in escritas if v.startswith(b'$J=')]
                self.assertTrue(jogs)
                self.assertIn(b'X-100.000 Y-100.000 F300.0',jogs[0])
                recuo_x=next(i for i,j in enumerate(jogs) if b'X3.500' in j and b' Y' not in j)
                restantes=jogs[recuo_x+1:]
                self.assertTrue(restantes)
                self.assertTrue(all(b' X' not in j and b' Y' in j for j in restantes))
                self.assertTrue(any(b'Y-100.000' in j for j in restantes))
                self.assertTrue(any(b'Y7.500' in j for j in restantes))
                self.assertEqual(grbl.home_xy_estado['chaves_encontradas'],['X','Y'])
            self.assertTrue(grbl.capturar_posicao().home_xy_referenciado)
            self.assertEqual(grbl.capturar_posicao().wpos[:2],(0,0))
            self.assertEqual(grbl.capturar_posicao().pinos_pn,'')
            self.assertFalse(m.MODO_Z_FISICO_HABILITADO)

    def test_home_chave_nao_liberada_nao_autoriza_novo_movimento(self):
        import threading
        grbl = m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'STATUS_INTERVALO_MIN_S',0.02), patch.object(m,'HOME_TIMEOUT_LIBERACAO_S',0.25):
            self.assertTrue(grbl.conectar('SIMULADO'))
            grbl.ser.configurar_diagnostico('chave','acionada','X')
            estado = grbl.ler_status_grbl()
            self.assertIn('Pn:X',estado)
            with patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                with self.assertRaises(RuntimeError):
                    grbl._confirmar_chaves_liberadas_home(('X',),estado)
                dados=[c.args[0] for c in escrever.call_args_list]
                self.assertTrue(dados)
                self.assertTrue(all(d==b'?' for d in dados),dados)
                self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)

    def test_home_y_inicial_ambiguo_nao_envia_jog_nem_reset(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'_grbl_global',grbl), patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            grbl.ser.home_simulado_y_oposto=0.0
            with patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                ok,msg=grbl.executar_home_xy_chaves(seguranca_confirmada=True)
                self.assertFalse(ok)
                self.assertIn('Pn:Y ativo antes da busca',msg)
                dados=[c.args[0] for c in escrever.call_args_list]
                self.assertFalse(any(v.startswith(b'$J=') for v in dados))
                self.assertNotIn(b'\x18',dados)
                self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)

    def test_simulador_jog_progressivo_cancela_fila(self):
        porta=m.PortaSimulada()
        with patch.object(m.time,'perf_counter',return_value=100.0):
            porta.write(b'$J=G91 G21 X-3 F300\n')
            porta.write(b'$J=G91 G21 X-3 F300\n')
            self.assertEqual(porta.mpos[0],0.0)
            primeiro_fim=porta._jogs[0][1]
        metade=(100.0+primeiro_fim)/2
        with patch.object(m.time,'perf_counter',return_value=metade):
            porta.write(b'?')
            self.assertAlmostEqual(porta.mpos[0],-1.5,places=6)
            porta.write(b'\x85')
            self.assertFalse(porta._jogs)
        with patch.object(m.time,'perf_counter',return_value=110.0):
            porta.write(b'?')
            self.assertAlmostEqual(porta.mpos[0],-1.5,places=6)

    def test_home_contato_durante_ack_cancela_jog(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'_grbl_global',grbl), patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            original=grbl._ler_linha_nolock
            contatos=[]
            def ler(*args,**kwargs):
                if grbl._comando_pendente and grbl._comando_pendente.startswith('$J=') and not contatos:
                    return '<Jog|MPos:-1,0,0|Pn:X>'
                return original(*args,**kwargs)
            def contato(report):
                contatos.append(report)
                self.assertTrue(grbl._cancelar_jog_home("Contato durante ACK"))
            with patch.object(grbl,'_ler_linha_nolock',side_effect=ler), patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                self.assertTrue(grbl.enviar_comando('$J=G91 G21 X-3 F300',home_epoch=grbl._serial_epoch,contato_home=contato)[0])
                self.assertIn(b'\x85',[c.args[0] for c in escrever.call_args_list])
                self.assertEqual(len(contatos),1)

    def test_home_sessao_mudou_antes_de_escrever(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False):
            self.assertTrue(grbl.conectar('SIMULADO'))
            epoch=grbl._serial_epoch
            grbl._serial_epoch+=1
            with patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                self.assertFalse(grbl.enviar_comando('G10 L20 P1 X0 Y0',home_epoch=epoch)[0])
                escrever.assert_not_called()

    def test_home_falha_antes_de_jog_nao_reinicia(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'_grbl_global',grbl), patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            with patch.object(grbl,'_home_xy_busca_sincronizada',side_effect=RuntimeError("Falha antes do Jog")), patch.object(grbl,'parar_grbl') as parar:
                ok,msg=grbl.executar_home_xy_chaves(seguranca_confirmada=True)
                self.assertFalse(ok)
                self.assertIn("Falha antes do Jog",msg)
                parar.assert_not_called()

    def test_home_reserva_exclusiva_entrada_direta(self):
        grbl=m.ControladorGRBL()
        with patch.object(m,'_tipo_operacao','job'), patch.object(grbl,'_preparar_estado_home') as preparar:
            self.assertFalse(grbl.executar_home_xy_chaves(seguranca_confirmada=True)[0])
            preparar.assert_not_called()

    def test_home_falha_parada_incluida_no_erro(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'_grbl_global',grbl), patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            def falhar(*args,**kwargs):
                grbl._home_movimento_pendente=True
                raise RuntimeError("Jog incerto")
            with patch.object(grbl,'_home_xy_busca_sincronizada',side_effect=falhar), patch.object(grbl,'parar_grbl',return_value=False):
                ok,msg=grbl.executar_home_xy_chaves(seguranca_confirmada=True)
                self.assertFalse(ok)
                self.assertIn("Falha ao transmitir parada",msg)

    def test_home_ack_atrasado_supervisiona_status(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'STATUS_INTERVALO_MIN_S',0.03):
            self.assertTrue(grbl.conectar('SIMULADO'))
            grbl.ser.escala_tempo_jog=1.0
            grbl.ser.atraso_proximo_ack_jog_s=0.20
            grbl.ser.home_simulado_x=-0.1
            contatos=[]
            def contato(report):
                if "X" in m.pinos_ativos(report):
                    contatos.append(report)
                    self.assertTrue(grbl._cancelar_jog_home("Teste contato ACK"))
            with patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                ok,msg=grbl.enviar_comando('$J=G91 G21 X-3 F300',home_epoch=grbl._serial_epoch,contato_home=contato)
                self.assertTrue(ok,msg)
                dados=[c.args[0] for c in escrever.call_args_list]
                self.assertIn(b'?',dados)
                self.assertTrue(contatos)
                self.assertIn(b'\x85',dados)
                self.assertFalse(grbl._status_pendente)
                self.assertIsNone(grbl._comando_pendente)

    def test_home_reposo_sem_status_nao_cancela_jog(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False):
            self.assertTrue(grbl.conectar('SIMULADO'))
            with patch.object(grbl,'ler_status_grbl',return_value='') as ler, patch.object(grbl,'recuperar_perda_status_home') as recuperar:
                with patch.object(m,'TIMEOUT_STATUS_HOME_MOV_S',0.12):
                    with self.assertRaisesRegex(RuntimeError,"em repouso"):
                        grbl._status_home_xy(repouso=True)
                self.assertGreaterEqual(ler.call_count,2)
                recuperar.assert_not_called()

    def test_home_prazo_absoluto_nao_envia_consulta_apos_limite(self):
        import threading,time
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False):
            self.assertTrue(grbl.conectar('SIMULADO'))
            with patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                self.assertEqual(grbl.ler_status_grbl(timeout=0.5,prazo_apos_envio=True,prazo_absoluto=time.monotonic()-1),'')
                escrever.assert_not_called()

    def test_home_busca_limita_curso_sem_depender_do_mpos(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'_grbl_global',grbl), patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            grbl.ser.home_simulado_x=-100
            grbl.ser.home_simulado_y=-100
            with patch.object(grbl.ser,'_atualizar_jogs'), patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                ok,msg=grbl.executar_home_xy_chaves(seguranca_confirmada=True,curso_x=6,curso_y=6,passo=3)
                self.assertFalse(ok,msg)
                self.assertIn("limite de curso",msg)
                jogs=[x.args[0] for x in escrever.call_args_list if x.args[0].startswith(b'$J=')]
                self.assertEqual(len(jogs),2)
                self.assertTrue(all(b'X-3.000 Y-3.000' in j for j in jogs))

    def test_diagnostico_apos_abortar_nao_libera_movimento(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'_tipo_operacao',None), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            self.assertTrue(grbl.parar_grbl())
            self.assertTrue(m.reservar_operacao('manual',preservar_abortamento=True))
            try:
                self.assertTrue(m.abortar_job_evento.is_set())
                with patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                    ok,msg=grbl.consultar_status_diagnostico()
                    self.assertTrue(ok,msg)
                    self.assertTrue(m.abortar_job_evento.is_set())
                    self.assertFalse(grbl.enviar_comando('G1 X1 Y1')[0])
                    self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)
                    self.assertFalse(grbl.posicao_trabalho_confirmada())
                    self.assertEqual([x.args[0] for x in escrever.call_args_list],[b'?'])
            finally:
                m.liberar_operacao()

    def test_home_alarme_atrasado_nao_tenta_nova_leitura(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            for report in ('<Alarm:StatusAtrasado>','ALARM:1','<Door:0>','<Sleep>'):
                with self.subTest(report=report), patch.object(grbl,'ler_status_grbl',return_value=report) as ler:
                    grbl._home_movimento_pendente=False
                    with self.assertRaisesRegex(RuntimeError,'alarme/estado inseguro'):
                        grbl._status_home_xy(repouso=True)
                    ler.assert_called_once()
                    self.assertTrue(grbl._home_movimento_pendente)

    def test_home_mpos_instavel_nao_grava_g54(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'_grbl_global',grbl), patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            original=grbl.enviar_comando
            def enviar(comando,*args,**kwargs):
                res=original(comando,*args,**kwargs)
                if comando=='G92.1' and res[0]:
                    grbl.ser.mpos[0]+=0.2
                return res
            with patch.object(grbl,'enviar_comando',side_effect=enviar), patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                ok,msg=grbl.executar_home_xy_chaves(seguranca_confirmada=True)
                self.assertFalse(ok,msg)
                self.assertIn('MPos mudou',msg)
                self.assertFalse(any(x.args[0].startswith(b'G10') for x in escrever.call_args_list))
                self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)

    def test_porta_grbl_padrao_acm1_interface(self):
        grbl = m.ControladorGRBL()
        self.assertEqual(grbl.porta_atual, m.PORTA_GRBL)
        self.assertEqual(grbl.listar_portas_disponiveis().index('/dev/ttyACM0')+1,
                         grbl.listar_portas_disponiveis().index('/dev/ttyACM1'))
        self.assertIn('<option value="/dev/ttyACM0" selected>', m.HTML_CONCEITUAL)
        self.assertIn('<option value="/dev/ttyACM1">', m.HTML_CONCEITUAL)
        self.assertEqual((m.PORTA_GRBL, m.PORTA_PRENSA), ('/dev/ttyACM0', '/dev/ttyUSB0'))

    def test_codigo_legado_removido(self):
        import inspect
        for nome in ('executar_job_em_background','configurar_sistema_coordenadas',
                     'salvar_calibracao_matriz','carregar_calibracao_matriz',
                     'iniciar_sonda_y2_automatica','fila_de_movimentos','PONTO_A',
                     'ORIGEM_X_NA_DIREITA','RE_MPOS'):
            self.assertFalse(hasattr(m,nome),nome)
        for nome in ('zerar_eixo','mover_xy_sincrono','calibrar_home','ir_para_g28',
                     'sondar_chave_y_oposta','aguardar_grbl_idle'):
            self.assertFalse(hasattr(m.ControladorGRBL,nome),nome)
        coord=m.obter_estado_coordenadas()
        self.assertEqual(coord['ponto_home_xy'],[0,0])
        self.assertEqual(coord['passo_nominal_mm'],3)
        self.assertNotIn('ponto_a',coord)
        self.assertNotIn('origem_x_na_direita',coord)
        fonte=inspect.getsource(m.StudioRequestHandler._executar_acao_POST)
        self.assertNotIn('ir_para_g28',fonte)
        self.assertIn('Comando nao suportado',fonte)
        self.assertNotIn("acaoUGS('zerar_x')",m.HTML_CONCEITUAL)
        self.assertNotIn('st.sonda_y2',m.HTML_CONCEITUAL)

    def test_interface_sem_prensa_mecanica(self):
        import inspect
        self.assertFalse(hasattr(m, 'ControladorResetArduino'))
        self.assertFalse(hasattr(m, 'PORTA_ARDUINO_RESET'))
        self.assertFalse(hasattr(m, 'AUTO_RESET_APOS_PLOT'))
        for antigo in ('tab-reset', 'aba-reset', 'sel-porta-reset', 'chk-auto-reset', 'executarResetCompleto', 'acaoReset', 'reset_mecanico'):
            self.assertNotIn(antigo, m.HTML_CONCEITUAL)
            self.assertNotIn(antigo, inspect.getsource(m.StudioRequestHandler._executar_acao_POST))
        self.assertNotIn('reset_ctrl', inspect.signature(m.MotorExecucaoGCode).parameters)

    def test_comandos_obsoletos_nao_movem(self):
        from unittest.mock import Mock
        grbl=Mock()
        for cmd in ('$H','G28','G30','G92 X0','HOME_CAL'):
            res=m.executar_comando_terminal_integrado(cmd,grbl)
            self.assertFalse(res['ok'],cmd)
        self.assertEqual(grbl.mock_calls,[])

    def test_conexao_sem_banner_consulta_placa_ja_inicializada(self):
        import threading
        from unittest.mock import Mock
        porta = m.PortaSimulada("grbl")
        porta.fila.clear()
        porta.wco = [-703.573,-728.323,0.0]
        porta.wcs_offsets["G54"] = list(porta.wco)
        grbl = m.ControladorGRBL()
        escritos = []
        escrever_original = porta.write
        def escrever(dado):
            escritos.append(dado)
            return escrever_original(dado)
        porta.write = escrever
        serial_falso = Mock()
        serial_falso.Serial.return_value = porta
        with patch.object(m,'serial',serial_falso), patch.object(m,'SIMULADO',False), patch.object(m,'TIMEOUT_BOOT_GRBL_S',60.0), patch.object(m,'JANELA_BANNER_INICIAL_S',0.02), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0):
            with patch.object(grbl,'_aguardar_grbl_pronto_nolock',wraps=grbl._aguardar_grbl_pronto_nolock) as esperar:
                self.assertTrue(grbl.conectar('/dev/ttyACM0'))
                esperar.assert_called_once_with(0.02, interromper_se_abortado=True)
            self.assertTrue(grbl._serial_sincronizada)
            self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)
            self.assertFalse(grbl.posicao_trabalho_confirmada())
            self.assertEqual(escritos[:2],[b'?',b'$G\n'])
            self.assertTrue(grbl.consultar_configuracoes_grbl()[0])
            self.assertTrue(all(v in (b'?',b'$G\n',b'$$\n',b'G21 G90 G54\n') for v in escritos),escritos)

    def test_banner_durante_primeira_sondagem_permite_preparacao(self):
        import threading
        from unittest.mock import Mock
        porta = m.PortaSimulada("grbl")
        porta.fila.clear()
        original = porta.write
        escritos = []
        def escrever(dado):
            escritos.append(dado)
            if escritos == [b'?']:
                porta.fila.append(("Grbl 1.1h ['$' for help]",0.0))
                # Placa ainda inicializava e nao respondeu ao primeiro '?'.
                return len(dado)
            return original(dado)
        porta.write = escrever
        serial_falso = Mock()
        serial_falso.Serial.return_value = porta
        grbl = m.ControladorGRBL()
        with patch.object(m,'serial',serial_falso), patch.object(m,'SIMULADO',False), patch.object(m,'JANELA_BANNER_INICIAL_S',0.02), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0):
            self.assertTrue(grbl.conectar('/dev/ttyACM1'))
            self.assertTrue(grbl._serial_sincronizada)
            self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)
            self.assertEqual(escritos[0],b'?')
            self.assertGreaterEqual(escritos.count(b'?'),2)
            self.assertTrue(all(v in (b'?',b'G21 G90 G54\n') for v in escritos))

    def test_inicio_sem_banner_rejeita_ack_antigo(self):
        import threading
        from collections import deque
        from unittest.mock import Mock
        grbl = m.ControladorGRBL()
        grbl._aguarda_banner = True
        grbl._inicio_sem_banner_permitido = True
        fila = deque()
        grbl.ser = Mock()
        def escrever(dado):
            if dado == b'?':
                fila.append(b'<Idle|MPos:0,0,0,0>\r\n')
            elif dado == b'$G\n':
                fila.append(b'ok\r\n')
            return len(dado)
        grbl.ser.write.side_effect = escrever
        grbl.ser.readline.side_effect = lambda: fila.popleft() if fila else b''
        with patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_paradas_em_curso',0):
            with grbl.lock:
                self.assertFalse(grbl._sincronizar_inicio_sem_banner_nolock(0.1))
            self.assertFalse(grbl._serial_sincronizada)
            self.assertTrue(grbl._exige_banner_reset)
            self.assertFalse(grbl.enviar_comando('G1 X1 Y1')[0])
            self.assertEqual([c.args[0] for c in grbl.ser.write.call_args_list],[b'?',b'$G\n'])

    def test_inicio_sem_banner_nao_substitui_reset_apos_falha(self):
        import threading
        from unittest.mock import Mock
        grbl = m.ControladorGRBL()
        grbl.ser = Mock()
        grbl._aguarda_banner = True
        grbl._inicio_sem_banner_permitido = True
        grbl._exige_banner_reset = True
        with patch.object(m,'abortar_job_evento',threading.Event()):
            with grbl.lock:
                self.assertFalse(grbl._sincronizar_inicio_sem_banner_nolock(0.1))
            grbl.ser.write.assert_not_called()
            self.assertFalse(grbl._serial_sincronizada)

    def test_home_recuperacao_independe_da_mensagem(self):
        import threading
        for exc, espera_parada in (
            (m.HomeStatusRecuperado("Texto novo sem frase antiga"), False),
            (RuntimeError("Jog cancelado e comunicacao recuperada."), True),
        ):
            grbl = m.ControladorGRBL()
            with patch.object(m, 'SIMULADO', False), patch.object(m, '_grbl_global', grbl), patch.object(m, 'abortar_job_evento', threading.Event()), patch.object(m, '_job_pausado', False), patch.object(m, '_paradas_em_curso', 0), patch.object(m, 'STATUS_INTERVALO_MIN_S', 0.01):
                self.assertTrue(grbl.conectar('SIMULADO'))
                cfg = m.ConfiguracaoHomeXY.validar(seguranca_confirmada=True)
                def falhar(*args, **kwargs):
                    grbl._home_movimento_pendente = True
                    raise exc
                with patch.object(grbl, '_home_xy_busca_sincronizada', side_effect=falhar), patch.object(grbl, 'parar_grbl', return_value=True) as parar:
                    ok, msg = grbl.executar_home_xy_chaves(**vars(cfg))
                    self.assertFalse(ok)
                    self.assertEqual(msg, str(exc))
                    self.assertEqual(parar.called, espera_parada)
                    self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)

    def test_home_movimento_rejeita_troca_de_sessao(self):
        import threading
        grbl = m.ControladorGRBL()
        with patch.object(m, 'SIMULADO', False), patch.object(m, '_grbl_global', grbl), patch.object(m, 'abortar_job_evento', threading.Event()), patch.object(m, '_job_pausado', False), patch.object(m, '_paradas_em_curso', 0), patch.object(m, 'STATUS_INTERVALO_MIN_S', 0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            def ler(**kwargs):
                with grbl._write_lock:
                    grbl._nova_sessao_serial_nolock(sincronizada=True)
                    status = "<Jog|MPos:1,2,0>"
                    self.assertTrue(grbl._parse_status(status))
                return status
            with patch.object(grbl, 'ler_status_grbl', side_effect=ler), patch.object(grbl, 'recuperar_perda_status_home') as recuperar:
                with self.assertRaisesRegex(RuntimeError, "sessao serial mudou"):
                    grbl._status_home_xy()
                recuperar.assert_not_called()

    def test_perda_status_home_recupera_idle_e_continua_busca(self):
        # Falhas deliberadas no simulador usam prazo curto apenas neste teste.
        prazo_teste = patch.object(m, 'TIMEOUT_STATUS_PARADO_S', 3.0)
        prazo_teste.start()
        self.addCleanup(prazo_teste.stop)
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'_grbl_global',grbl), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01), patch.object(m,'TIMEOUT_STATUS_HOME_MOV_S',3.0), patch.object(m,'JANELA_TENTATIVA_STATUS_HOME_S',0.15), patch.object(m,'JANELA_STATUS_ATRASADO_S',0.02):
            self.assertTrue(grbl.conectar('SIMULADO'))
            porta=grbl.ser
            porta.home_simulado_x=-6.0
            porta.home_simulado_y=-8.0
            enviados=[]
            original=porta.write
            def escrever(dado):
                primeira_busca = dado.startswith(b'$J=') and not any(d.startswith(b'$J=') for d in enviados)
                enviados.append(dado)
                if primeira_busca:
                    porta.perder_proximos_status=1
                return original(dado)
            porta.write=escrever
            ok,msg=grbl.executar_home_xy_chaves(seguranca_confirmada=True)
            self.assertTrue(ok,msg)
            self.assertIn(b'\x85',enviados)
            self.assertNotIn(b'\x18',enviados)
            self.assertTrue(grbl.capturar_posicao().home_xy_referenciado)
            self.assertEqual(grbl.home_xy_estado['chaves_encontradas'],['X','Y'])

    def test_cadencia_status_centralizada(self):
        import time, threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'_grbl_global',grbl), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0):
            self.assertTrue(grbl.conectar('SIMULADO'))
            tempos=[]
            porta=grbl.ser
            original=porta.write
            def escrever(dado):
                if dado == b'?':
                    tempos.append(time.perf_counter())
                return original(dado)
            porta.write=escrever
            for _ in range(3):
                self.assertTrue(grbl.ler_status_grbl(timeout=.7))
            self.assertEqual(len(tempos),3)
            self.assertTrue(all(b-a >= m.STATUS_INTERVALO_MIN_S-.005 for a,b in zip(tempos,tempos[1:])))

    def test_perda_ack_nao_usa_recuperacao_de_status(self):
        from unittest.mock import Mock
        grbl=m.ControladorGRBL()
        grbl.ser=Mock()
        grbl._serial_sincronizada=True
        grbl._status_pendente=True
        grbl._comando_pendente='G1 X1 Y1'
        with grbl.lock:
            self.assertFalse(grbl._recuperar_status_parado_nolock(grbl._serial_epoch, cancelar_jog=True))
        grbl.ser.write.assert_not_called()

    def test_home_aguarda_jog_transitorio_sem_novo_movimento(self):
        import threading, time
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'_grbl_global',grbl), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            grbl.ser.tipo_movimento='Jog'
            grbl.ser.ocupado_ate=time.perf_counter()+0.20
            with patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                self.assertTrue(grbl._aguardar_idle_home().startswith('<Idle|'))
                dados=[c.args[0] for c in escrever.call_args_list]
                self.assertGreaterEqual(len(dados),2)
                self.assertTrue(all(d == b'?' for d in dados))

    def test_home_alarm_bloqueia_antes_de_modais(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'_grbl_global',grbl), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            grbl.ser.estado='Alarm'
            cfg=m.ConfiguracaoHomeXY.validar(seguranca_confirmada=True)
            with patch.object(grbl,'enviar_comando',wraps=grbl.enviar_comando) as enviar:
                ok,msg=grbl.executar_home_xy_chaves(**vars(cfg))
                self.assertFalse(ok)
                self.assertIn('GRBL em Alarm',msg)
                enviar.assert_not_called()
            self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)
            self.assertTrue(grbl._serial_sincronizada)

    def test_recuperacao_status_idle_preserva_home_com_wco_confirmado(self):
        import threading
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_tipo_operacao','manual'), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01), patch.object(m,'TIMEOUT_STATUS_PARADO_S',0.08):
            grbl = self._grbl_xy_confirmado()
            grbl.ser.perder_proximos_status = 1
            self.assertFalse(grbl.ler_status_grbl(timeout=0.02))
            ok,msg = grbl.consultar_status_diagnostico()
            self.assertTrue(ok,msg)
            self.assertTrue(grbl.capturar_posicao().home_xy_referenciado)
            self.assertTrue(grbl.posicao_trabalho_confirmada())

    def test_diagnostico_recupera_status_perdido_em_alarm_sem_unlock(self):
        # Falhas deliberadas no simulador usam prazo curto apenas neste teste.
        prazo_teste = patch.object(m, 'TIMEOUT_STATUS_PARADO_S', 3.0)
        prazo_teste.start()
        self.addCleanup(prazo_teste.stop)
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'_grbl_global',grbl), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'_tipo_operacao','manual'), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            porta=grbl.ser
            porta.estado='Alarm'
            self.assertTrue(grbl.ler_status_grbl().startswith('<Alarm'))
            porta.perder_proximos_status=1
            self.assertEqual(grbl.ler_status_grbl(.03),'')
            with patch.object(porta,'write',wraps=porta.write) as escrever:
                ok,msg=grbl.consultar_status_diagnostico()
                self.assertTrue(ok,msg)
                self.assertIn('<Alarm',msg)
                dados=[c.args[0] for c in escrever.call_args_list]
                self.assertIn(b'$G\n',dados)
                self.assertEqual(dados.count(b'?'),2)
                self.assertTrue(all(d in (b'$G\n',b'?') for d in dados))
            self.assertTrue(grbl._serial_sincronizada)
            self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)
            self.assertEqual(porta.estado,'Alarm')
            self.assertTrue(grbl.consultar_configuracoes_grbl()[0])

    def test_terminal_diagnostico_bruto_nao_libera_serial_incerta(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'_grbl_global',grbl), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'_tipo_operacao','manual'), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            grbl._falha_protocolo_nolock('ACK de movimento incerto')
            grbl.ser.estado='Alarm'
            with patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                res=m.executar_comando_terminal_integrado('?',grbl)
                self.assertTrue(res['ok'],res)
                self.assertIn('diagnostico bruto',res['resposta'])
                self.assertIn('<Alarm',res['resposta'])
                self.assertFalse(grbl.enviar_comando('$X')[0])
                self.assertFalse(grbl.enviar_comando('G1 X1 Y1')[0])
                self.assertEqual([c.args[0] for c in escrever.call_args_list],[b'?'])
            self.assertFalse(grbl._serial_sincronizada)
            self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)

    def test_polling_nao_repete_espera_de_status_perdido(self):
        # Falhas deliberadas no simulador usam prazo curto apenas neste teste.
        prazo_teste = patch.object(m, 'TIMEOUT_STATUS_PARADO_S', 3.0)
        prazo_teste.start()
        self.addCleanup(prazo_teste.stop)
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'_grbl_global',grbl), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'_tipo_operacao',None), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            grbl.ser.perder_proximos_status=1
            self.assertFalse(grbl.ler_status_grbl(.05))
            with patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                for _ in range(5):
                    grbl.atualizar_status()
                escrever.assert_not_called()
                self.assertTrue(grbl._serial_sincronizada)
                self.assertFalse(grbl.capturar_posicao().status_valido)
                ok,msg=grbl.consultar_status_diagnostico()
                self.assertTrue(ok,msg)
                dados=[c.args[0] for c in escrever.call_args_list]
                self.assertEqual(dados,[b'$G\n',b'?',b'?'])

    def test_polling_perdido_nao_prende_pre_home_por_60s(self):
        import threading,time
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'_tipo_operacao',None), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01), patch.object(m,'JANELA_TENTATIVA_STATUS_HOME_S',0.10), patch.object(m,'JANELA_STATUS_ATRASADO_S',0.02):
            self.assertTrue(grbl.conectar('SIMULADO'))
            grbl.ser.perder_proximos_status=1
            inicio=time.monotonic()
            grbl.atualizar_status()
            self.assertLess(time.monotonic()-inicio,1)
            self.assertTrue(grbl._status_pendente)
            with patch.object(m,'_tipo_operacao','home'), patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                self.assertTrue(grbl._aguardar_idle_home().startswith('<Idle|'))
                dados=[c.args[0] for c in escrever.call_args_list]
                self.assertGreaterEqual(dados.count(b'?'),2)
                self.assertTrue(all(d==b'?' for d in dados),dados)
            self.assertLess(time.monotonic()-inicio,2)
            self.assertEqual(m.TIMEOUT_STATUS_HOME_IDLE_S,60.0)

    def test_pre_home_recupera_report_perdido_parado(self):
        # Falhas deliberadas no simulador usam prazo curto apenas neste teste.
        prazo_teste = patch.object(m, 'TIMEOUT_STATUS_PARADO_S', 3.0)
        prazo_teste.start()
        self.addCleanup(prazo_teste.stop)
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'_grbl_global',grbl), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'_tipo_operacao','home'), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            grbl.home_xy_estado['ativo']=True
            grbl.ser.perder_proximos_status=1
            self.assertFalse(grbl.ler_status_grbl(.05))
            with patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                self.assertTrue(grbl.status_pre_home().startswith('<Idle'))
                dados=[c.args[0] for c in escrever.call_args_list]
                self.assertGreaterEqual(dados.count(b'?'),2)
                self.assertTrue(all(d==b'?' for d in dados),dados)
            self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)
            self.assertTrue(grbl._serial_sincronizada)

    def test_terminal_ajuste_recupera_status_sem_repetir_gravacao(self):
        import threading
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_tipo_operacao','manual'), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01), patch.object(m,'JANELA_TENTATIVA_STATUS_XY_S',0.10), patch.object(m,'JANELA_STATUS_ATRASADO_S',0.02):
            grbl=self._grbl_xy_confirmado()
            grbl.ser.perder_proximos_status=1
            with patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever, patch.object(grbl,'_ler_status_nolock',wraps=grbl._ler_status_nolock) as consultar:
                res=m.executar_comando_terminal_integrado('$120=100',grbl)
                self.assertTrue(res['ok'],res)
                dados=[c.args[0] for c in escrever.call_args_list]
                self.assertEqual(dados.count(b'$120=100\n'),1)
                self.assertGreaterEqual(dados.count(b'?'),2)
                self.assertTrue(all(d==b'?' or d==b'$120=100\n' for d in dados),dados)
                for chamada in consultar.call_args_list:
                    self.assertLessEqual(chamada.args[0],0.10)

    def test_terminal_calibracao_xy_aceita_decimal_e_invalida_home(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'_grbl_global',grbl), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'_tipo_operacao','manual'), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            grbl._atualizar_posicao(home_xy_referenciado=True,wco_home_xy=tuple(grbl.capturar_posicao().wco[:2]))
            self.assertTrue(grbl.capturar_posicao().home_xy_referenciado)
            with patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                res=m.executar_comando_terminal_integrado('$101=38,632',grbl)
                self.assertTrue(res['ok'],res)
                self.assertIn(b'$101=38.632\n',[c.args[0] for c in escrever.call_args_list])
                self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)
                for cmd in ('$100=0','$101=-1','$110=nan','$120=inf','$21=0\nG1 X1'):
                    escrever.reset_mock()
                    self.assertFalse(m.executar_comando_terminal_integrado(cmd,grbl)['ok'],cmd)
                    escrever.assert_not_called()
                with patch.object(grbl,'_consultar_status_xy_nolock',return_value='<Run|MPos:0,0,0>'):
                    escrever.reset_mock()
                    self.assertFalse(m.executar_comando_terminal_integrado('$110=300',grbl)['ok'])
                    escrever.assert_not_called()
                for cmd in ('$100=50.994','$110=300','$111=300','$120=10','$121=10','$102=80','$3=0','$21=0','$22=0','$130=300'):
                    self.assertTrue(m.executar_comando_terminal_integrado(cmd,grbl)['ok'],cmd)
                    self.assertIn((cmd+"\n").encode(),[c.args[0] for c in escrever.call_args_list])
                    codigo, valor = cmd.split("=")
                    self.assertEqual(grbl.config_eeprom[codigo], valor)
                with patch.object(grbl,'_consultar_status_xy_nolock',return_value='<Run|MPos:0,0,0>'):
                    escrever.reset_mock()
                    self.assertFalse(m.executar_comando_terminal_integrado('$21=1',grbl)['ok'])
                    escrever.assert_not_called()

    def test_consultas_terminal_nao_geram_polling_extra(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'_grbl_global',grbl), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            with patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                for consulta in ('$$','$G','$#'):
                    self.assertTrue(m.executar_comando_terminal_integrado(consulta,grbl)['ok'])
                self.assertEqual([c.args[0] for c in escrever.call_args_list],[b'$$\n',b'$G\n',b'$#\n'])

    def test_recuperacao_aceita_status_intercalado_com_modal(self):
        # Falhas deliberadas no simulador usam prazo curto apenas neste teste.
        prazo_teste = patch.object(m, 'TIMEOUT_STATUS_PARADO_S', 3.0)
        prazo_teste.start()
        self.addCleanup(prazo_teste.stop)
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'_grbl_global',grbl), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'_tipo_operacao','manual'), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            porta=grbl.ser
            porta.estado='Alarm'
            self.assertTrue(grbl.ler_status_grbl().startswith('<Alarm'))
            porta.perder_proximos_status=1
            self.assertFalse(grbl.ler_status_grbl(.05))
            original=porta.write
            def escrever(dado):
                if dado==b'$G\n':
                    porta.fila.append(('<Alarm|MPos:0,0,0|FS:0,0>',0))
                    original(dado)
                    porta.fila.insert(len(porta.fila)-1,('<Alarm|MPos:0,0,0|FS:0,0>',0))
                    return len(dado)
                return original(dado)
            porta.write=escrever
            ok,msg=grbl.consultar_status_diagnostico()
            self.assertTrue(ok,msg)
            self.assertIn('<Alarm',msg)
            self.assertTrue(grbl._serial_sincronizada)
            self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)

    def test_reset_sem_banner_sem_ack_incerto_recupera_alarm(self):
        # Falhas deliberadas no simulador usam prazo curto apenas neste teste.
        prazo_teste = patch.object(m, 'TIMEOUT_STATUS_PARADO_S', 3.0)
        prazo_teste.start()
        self.addCleanup(prazo_teste.stop)
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'_grbl_global',grbl), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'_tipo_operacao',None), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            porta=grbl.ser
            original=porta.write
            def escrever(dado):
                if dado==b'\x18':
                    porta.estado='Alarm'
                    return len(dado)
                return original(dado)
            porta.write=escrever
            self.assertTrue(grbl.parar_grbl())
            self.assertTrue(m.reservar_operacao('manual'))
            try:
                ok,msg=grbl.consultar_status_diagnostico()
                self.assertTrue(ok,msg)
                self.assertIn('<Alarm',msg)
                self.assertTrue(grbl._serial_sincronizada)
                self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)
                self.assertEqual(porta.estado,'Alarm')
            finally:
                m.liberar_operacao()

    def test_home_idle_timeout_longo_somente_com_idle_confirmado(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'_grbl_global',grbl), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            with patch.object(grbl,'_ler_status_nolock',wraps=grbl._ler_status_nolock) as ler:
                self.assertTrue(grbl.status_pre_home().startswith('<Idle|'))
                self.assertLessEqual(ler.call_args.args[0],m.JANELA_TENTATIVA_STATUS_HOME_S)
                self.assertGreaterEqual(m.TIMEOUT_STATUS_HOME_IDLE_S,m.TIMEOUT_STATUS_PARADO_S)
                self.assertTrue(grbl._status_home_xy().startswith('<Idle|'))
                self.assertLessEqual(ler.call_args.args[0],m.JANELA_TENTATIVA_STATUS_HOME_S)
                self.assertGreaterEqual(m.TIMEOUT_STATUS_HOME_MOV_S,60.0)

    def test_z_reutiliza_xy_confirmado_e_reserva_serial(self):
        import threading
        from unittest.mock import Mock
        grbl=m.ControladorGRBL()
        grbl.ser=Mock()
        grbl.conexao_real=True
        grbl.modo_simulacao=False
        grbl.porta_atual='TESTE_FISICO_VIRTUAL'
        grbl._serial_sincronizada=True
        self.assertTrue(grbl._parse_status('<Idle|MPos:150,48,0,0|WCO:0,0,0,0>'))
        grbl._atualizar_posicao(home_xy_referenciado=True,wco_home_xy=(0.0,0.0))
        reles=[Mock() for _ in m.PINOS_GPIO_Z]
        def tentar_mover():
            self.assertTrue(m.z_em_execucao.is_set())
            ok,msg=grbl.enviar_comando('G21 G54 G90 G1 X124 Y44.7 F300')
            self.assertFalse(ok)
            self.assertIn('Z esta em acionamento',msg)
        reles[0].on.side_effect=tentar_mover
        with patch.object(m,'_grbl_global',grbl), patch.object(m,'SIMULADO',False), patch.object(m,'GPIO_DISPONIVEL',True), patch.object(m,'MODO_Z_FISICO_HABILITADO',True), patch.object(m,'reles_z',reles), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'consultar_status_para_z',side_effect=AssertionError('consulta redundante')):
            ok,info=m.acionar_eixo_z(1,pulsos_override=5,on_ms_override=1,off_ms_override=1,alvo_xy=(-150,48))
            self.assertTrue(ok,info)
            self.assertEqual(info['pulsos'],5)
            self.assertEqual(reles[0].on.call_count,5)
            self.assertFalse(m.z_em_execucao.is_set())
            grbl.ser.write.assert_not_called()
            with patch.object(m, '_tipo_operacao', None):
                ok,info=m.acionar_eixo_z(1,pulsos_override=2,on_ms_override=1,off_ms_override=1)
                self.assertTrue(ok,info)
                self.assertEqual(info['pulsos'],2)
                self.assertEqual(reles[0].on.call_count,7)
                ok,info=m.acionar_eixo_z(1,pulsos_override=2,on_ms_override=1,off_ms_override=1,alvo_xy=(-150,48))
                self.assertTrue(ok,info)
                self.assertEqual(reles[0].on.call_count,9)
                ok,info=m.acionar_eixo_z(1,pulsos_override=2,on_ms_override=1,off_ms_override=1,alvo_xy=(-147,48))
                self.assertFalse(ok)
                self.assertIn('Posicao divergente',info['erro'])
                self.assertEqual(reles[0].on.call_count,9)
                grbl._atualizar_posicao(home_xy_referenciado=False)
                ok,info=m.acionar_eixo_z(1,pulsos_override=2,on_ms_override=1,off_ms_override=1,alvo_xy=(-150,48))
                self.assertFalse(ok)
                self.assertIn('Home XY nao referenciado',info['erro'])
                self.assertEqual(reles[0].on.call_count,9)
                self.assertFalse(m.z_em_execucao.is_set())
                grbl.ser.write.assert_not_called()

    def test_z_manual_prepara_gpio_sem_armar_plotagem(self):
        import threading
        from unittest.mock import Mock
        grbl=m.ControladorGRBL()
        grbl.ser=Mock()
        grbl.conexao_real=True
        grbl.modo_simulacao=False
        grbl.porta_atual='TESTE_FISICO_VIRTUAL'
        grbl._serial_sincronizada=True
        self.assertTrue(grbl._parse_status('<Idle|MPos:150,48,0,0|WCO:0,0,0,0>'))
        grbl._atualizar_posicao(home_xy_referenciado=True,wco_home_xy=(0.0,0.0))
        reles=[Mock() for _ in m.PINOS_GPIO_Z]
        fabricante=Mock(side_effect=reles)
        with patch.object(m,'_grbl_global',grbl), patch.object(m,'SIMULADO',False), patch.object(m,'GPIO_DISPONIVEL',True), patch.object(m,'OutputDevice',fabricante,create=True), patch.object(m,'MODO_Z_FISICO_HABILITADO',False), patch.object(m,'reles_z',[]), patch.object(m, '_tipo_operacao', None), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'consultar_status_para_z',side_effect=AssertionError('consulta redundante')):
            ok,info=m.acionar_eixo_z(1,pulsos_override=2,on_ms_override=1,off_ms_override=1)
            self.assertTrue(ok,info)
            self.assertEqual(info['pulsos'],2)
            self.assertEqual(reles[0].on.call_count,2)
            self.assertEqual(fabricante.call_count,len(m.PINOS_GPIO_Z))
            for rele in reles:
                rele.off.assert_called()
                rele.close.assert_called_once()
            self.assertEqual(m.reles_z,[])
            self.assertFalse(m.MODO_Z_FISICO_HABILITADO)
            self.assertFalse(m.z_em_execucao.is_set())
            grbl.ser.write.assert_not_called()
            ok,info=m.acionar_eixo_z(1,alvo_xy=(-150,48))
            self.assertFalse(ok)
            self.assertEqual(reles[0].on.call_count,2)
            self.assertEqual(fabricante.call_count,len(m.PINOS_GPIO_Z))

    def test_gpio_eletrico_isolado_fora_da_geometria_de_plotagem(self):
        import threading
        from unittest.mock import Mock
        grbl=m.ControladorGRBL()
        grbl.ser=Mock()
        grbl.conexao_real=True
        grbl.modo_simulacao=False
        grbl.porta_atual='TESTE_FISICO_VIRTUAL'
        grbl._serial_sincronizada=True
        self.assertTrue(grbl._parse_status('<Idle|MPos:120,3,0,0|WCO:0,0,0,0>'))
        grbl._atualizar_posicao(home_xy_referenciado=True,wco_home_xy=(0.0,0.0))
        reles=[Mock() for _ in m.PINOS_GPIO_Z]
        with patch.object(m,'_grbl_global',grbl), patch.object(m,'SIMULADO',False), patch.object(m,'GPIO_DISPONIVEL',True), patch.object(m,'MODO_Z_FISICO_HABILITADO',True), patch.object(m,'reles_z',reles), patch.object(m, '_tipo_operacao', None), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'consultar_status_para_z',side_effect=AssertionError('consulta redundante')):
            ok,info=m.acionar_eixo_z(1,pulsos_override=1,on_ms_override=1,off_ms_override=1)
            self.assertFalse(ok)
            self.assertIn('fora da area',info['erro'])
            reles[0].on.assert_not_called()
            ok,info=m.acionar_eixo_z(1,pulsos_override=1,on_ms_override=1,off_ms_override=1,teste_eletrico=True)
            self.assertTrue(ok,info)
            reles[0].on.assert_called_once()
            with patch.object(m, '_tipo_operacao', 'job'):
                ok,info=m.acionar_eixo_z(1,pulsos_override=1,on_ms_override=1,off_ms_override=1,teste_eletrico=True)
                self.assertFalse(ok)
                self.assertIn('fora da area',info['erro'])
            reles[0].on.assert_called_once()

    def test_z_manual_sem_home_mas_plotagem_bloqueada(self):
        import threading
        from unittest.mock import Mock
        grbl=m.ControladorGRBL()
        grbl.ser=Mock()
        grbl.conexao_real=True
        grbl.modo_simulacao=False
        grbl.porta_atual='TESTE_FISICO_VIRTUAL'
        grbl._serial_sincronizada=True
        self.assertTrue(grbl._parse_status('<Idle|MPos:120,3,0,0>'))
        reles=[Mock() for _ in m.PINOS_GPIO_Z]
        with patch.object(m,'_grbl_global',grbl), patch.object(m,'SIMULADO',False), patch.object(m,'GPIO_DISPONIVEL',True), patch.object(m,'OutputDevice',Mock(side_effect=reles),create=True), patch.object(m,'MODO_Z_FISICO_HABILITADO',False), patch.object(m,'reles_z',[]), patch.object(m,'_tipo_operacao',None), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False):
            ok,info=m.acionar_eixo_z(1,pulsos_override=1,on_ms_override=1,off_ms_override=1,teste_eletrico=True)
            self.assertTrue(ok,info)
            reles[0].on.assert_called_once()
            self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)
            self.assertFalse(m.MODO_Z_FISICO_HABILITADO)
            self.assertFalse(m.habilitar_z_fisico()[0])
            self.assertFalse(m.acionar_eixo_z(1,alvo_xy=(-150,48))[0])
            self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)
            grbl.ser.write.assert_not_called()

    def test_z_leitura_expirada_exige_atualizacao(self):
        import time
        from unittest.mock import Mock
        grbl=m.ControladorGRBL()
        grbl._serial_sincronizada=True
        self.assertTrue(grbl._parse_status('<Idle|MPos:150,48,0,0|WCO:0,0,0,0>'))
        grbl._atualizar_posicao(home_xy_referenciado=True,wco_home_xy=(0.0,0.0),ultimo_status_ts=time.monotonic()-4.0)
        with patch.object(m,'consultar_status_para_z',return_value=('',grbl.capturar_posicao())) as consulta:
            status,_=m.obter_status_xy_para_z(grbl)
            self.assertEqual(status,'')
            consulta.assert_called_once_with(grbl)

    def test_renovacao_z_usa_rotina_sem_reentrada_da_trava(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'_tipo_operacao','manual'), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01), patch.object(m,'JANELA_TENTATIVA_STATUS_Z_S',0.10), patch.object(m,'JANELA_STATUS_ATRASADO_S',0.02):
            self.assertTrue(grbl.conectar('SIMULADO'))
            grbl.ser.perder_proximos_status=1
            with patch.object(grbl,'renovar_consulta_status_home',side_effect=AssertionError('nao readquirir lock serial')), patch.object(grbl,'_renovar_consulta_status_nolock',wraps=grbl._renovar_consulta_status_nolock) as renovar:
                status,leitura=m.consultar_status_para_z(grbl)
                self.assertTrue(m.leitura_idle_z(grbl,status,leitura))
                self.assertGreaterEqual(renovar.call_count,1)

    def test_z_manual_recupera_status_perdido_sem_movimento(self):
        import threading,time
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'_grbl_global',grbl), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'_tipo_operacao','manual'), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01), patch.object(m,'JANELA_TENTATIVA_STATUS_Z_S',0.10), patch.object(m,'JANELA_STATUS_ATRASADO_S',0.02):
            self.assertTrue(grbl.conectar('SIMULADO'))
            grbl.ser.perder_proximos_status=1
            inicio=time.monotonic()
            with patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                status,leitura=m.consultar_status_para_z(grbl)
                self.assertTrue(m.leitura_idle_z(grbl,status,leitura))
                dados=[c.args[0] for c in escrever.call_args_list]
                self.assertGreaterEqual(dados.count(b'?'),2)
                self.assertTrue(all(d==b'?' for d in dados),dados)
            self.assertLess(time.monotonic()-inicio,2)

    def test_z_manual_sem_idle_nao_aceita_pulso(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'_tipo_operacao','manual'), patch.object(m,'TIMEOUT_STATUS_PARADO_S',0.12):
            self.assertTrue(grbl.conectar('SIMULADO'))
            report='<Jog|MPos:0,0,0>'
            def ler(*args,**kwargs):
                grbl._parse_status(report)
                return report
            with patch.object(grbl,'_ler_status_nolock',side_effect=ler):
                status,leitura=m.consultar_status_para_z(grbl)
                self.assertFalse(m.leitura_idle_z(grbl,status,leitura))
                self.assertEqual(status,'')

    def test_consulta_z_sem_campo_pn_com_status_valido(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'_grbl_global',grbl), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'_tipo_operacao','manual'):
            self.assertTrue(grbl.conectar('SIMULADO'))
            grbl.ser.atraso_proximo_status_s=0.8
            status,leitura=m.consultar_status_para_z(grbl)
            self.assertTrue(status.startswith('<Idle|'))
            self.assertNotIn('Pn:',status)
            self.assertEqual(leitura.pinos_pn,'')
            self.assertTrue(leitura.recente())
            with patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                grbl.atualizar_status()
                escrever.assert_not_called()

    def test_home_consulta_perdida_renovada_sem_esperar_60s(self):
        import threading, time
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01), patch.object(m,'JANELA_TENTATIVA_STATUS_HOME_S',0.10), patch.object(m,'JANELA_STATUS_ATRASADO_S',0.02):
            self.assertTrue(grbl.conectar('SIMULADO'))
            grbl.ser.perder_proximos_status=1
            inicio=time.monotonic()
            with patch.object(grbl.ser,'write',wraps=grbl.ser.write) as escrever:
                self.assertTrue(grbl._status_home_xy().startswith('<Idle|'))
                dados=[c.args[0] for c in escrever.call_args_list]
                self.assertGreaterEqual(dados.count(b'?'),2)
                self.assertTrue(all(d==b'?' for d in dados),dados)
            self.assertLess(time.monotonic()-inicio,2)
            self.assertEqual(m.TIMEOUT_STATUS_HOME_MOV_S,60.0)

    def test_home_status_prazo_contado_apos_envio(self):
        import threading, time
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'_grbl_global',grbl), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'STATUS_INTERVALO_MIN_S',0.20):
            self.assertTrue(grbl.conectar('SIMULADO'))
            grbl._ultimo_envio_status=time.perf_counter()
            grbl.ser.atraso_proximo_status_s=0.35
            self.assertTrue(grbl._status_home_xy().startswith('<Idle|'))
            self.assertFalse(grbl._status_pendente)

    def test_status_atrasado_parado_evitar_recuperacao_modal(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'_grbl_global',grbl), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'_tipo_operacao','manual'), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01):
            self.assertTrue(grbl.conectar('SIMULADO'))
            porta=grbl.ser
            porta.atraso_proximo_status_s=0.15
            self.assertFalse(grbl.ler_status_grbl(.02))
            with patch.object(porta,'write',wraps=porta.write) as escrever:
                ok,msg=grbl.consultar_status_diagnostico()
                self.assertTrue(ok,msg)
                self.assertIn('<Idle',msg)
                self.assertEqual([c.args[0] for c in escrever.call_args_list],[b'?'])
            self.assertTrue(grbl._serial_sincronizada)
            self.assertFalse(grbl._status_pendente)

    def test_recuperacao_parada_toleras_perdas_sem_reenviar_linha(self):
        import threading
        grbl=m.ControladorGRBL()
        with patch.object(m,'SIMULADO',False), patch.object(m,'_grbl_global',grbl), patch.object(m,'abortar_job_evento',threading.Event()), patch.object(m,'_job_pausado',False), patch.object(m,'_paradas_em_curso',0), patch.object(m,'_tipo_operacao','manual'), patch.object(m,'STATUS_INTERVALO_MIN_S',0.01), patch.object(m,'TIMEOUT_STATUS_PARADO_S',0.08):
            self.assertTrue(grbl.conectar('SIMULADO'))
            porta=grbl.ser
            porta.perder_proximos_status=3
            self.assertFalse(grbl.ler_status_grbl(.02))
            with patch.object(porta,'write',wraps=porta.write) as escrever:
                ok,msg=grbl.consultar_status_diagnostico()
                self.assertTrue(ok,msg)
                dados=[c.args[0] for c in escrever.call_args_list]
                self.assertEqual(dados.count(b'$G\n'),1)
                self.assertEqual(dados.count(b'?'),4)
                self.assertTrue(all(d in (b'$G\n',b'?') for d in dados))
            self.assertFalse(grbl.capturar_posicao().home_xy_referenciado)
            self.assertTrue(grbl._serial_sincronizada)

if __name__ == '__main__':
    unittest.main()
