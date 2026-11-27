import unittest
from unittest.mock import patch
import numpy as np
import smartv46 as m

class SmartV46Tests(unittest.TestCase):
    def test_coordenadas(self):
        self.assertEqual(m.xy_logico_grbl(-124, 44.7), (124, 44.7))
        self.assertEqual(m.xy_logico_grbl(124, 44.7), (-124, 44.7))
        self.assertEqual(m.obter_indices_janela_plotagem()[-1], 1276)
        self.assertFalse(m.fora_dos_limites(-124, 44.7))
        self.assertTrue(m.fora_dos_limites(124, 44.7))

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

    def test_interface(self):
        self.assertIn('<html lang="pt-BR">', m.HTML_CONCEITUAL)
        self.assertIn('DOMContentLoaded', m.HTML_CONCEITUAL)

    def test_padroes_removidos(self):
        for nome in ('flor', 'domo', 'usp', '', None):
            with self.subTest(nome=nome), self.assertRaises(ValueError):
                m.gerar_padrao_teste(nome)
        for nome in ('flor', 'domo', 'usp'):
            self.assertNotIn(f"carregarPadrao('{nome}')", m.HTML_CONCEITUAL)
        self.assertIn("carregarPadrao('rampa_x')", m.HTML_CONCEITUAL)
        rampa = m.gerar_padrao_teste('rampa_x')
        self.assertEqual(rampa.shape, m.TAMANHO_MATRIZ)
        self.assertEqual(int(rampa.max()), m.NIVEIS_MAX)
        with patch.object(m, 'Image', None):
            with self.assertRaises(RuntimeError):
                m.processar_imagem_para_matriz(None)

if __name__ == '__main__':
    unittest.main()
