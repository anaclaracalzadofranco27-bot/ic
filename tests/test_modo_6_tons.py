import unittest
from unittest.mock import Mock, patch

import numpy as np
from PIL import Image
import smartv46 as m


class TestModoSeisTons(unittest.TestCase):
    def test_mapeamento_preserva_fundo_e_niveis_fisicos(self):
        np.testing.assert_array_equal(m.mapear_alturas_imagem(np.arange(7, dtype=np.uint8), 6),
                                      [0, 3, 4, 5, 6, 7, 8])
        np.testing.assert_array_equal(m.mapear_alturas_imagem(np.arange(9, dtype=np.uint8), 8),
                                      np.arange(9))
        with self.assertRaises(ValueError):
            m.mapear_alturas_imagem(np.array([7]), 6)

    def test_cinza_e_gcode_fisico(self):
        imagem = Image.fromarray(np.tile(np.array([0, 43, 85, 128, 170, 213, 255], dtype=np.uint8), (4, 1)))
        matriz, _ = m.processar_imagem_com_alturas(imagem, "cinza", 6)
        self.assertEqual(set(np.unique(matriz)), {0, 3, 4, 5, 6, 7, 8})
        normal, _ = m.processar_imagem_com_alturas(imagem, "cinza", 8)
        original, _ = m.processar_imagem_cinza_para_matriz(imagem)
        np.testing.assert_array_equal(normal, original)
        linhas, pontos, _ = m.compilar_matriz_para_estudio(m.aplicar_janela_na_matriz(matriz))
        self.assertTrue(pontos)
        self.assertTrue(all(3 <= p["nivel"] <= 8 and p["gpio"] == m.PINOS_GPIO_Z[p["nivel"]-1]
                            for p in pontos))
        self.assertFalse(any(l.startswith(("Z1 ", "Z2 ")) for l in linhas))
        vazia, _ = m.processar_imagem_com_alturas(Image.new("RGBA", (4, 4), (255, 255, 255, 0)), "cinza", 6)
        self.assertFalse(np.any(vazia))

    def test_ia_quantiza_seis_antes_de_mapear(self):
        with patch.object(m, "processar_imagem_para_matriz", return_value=(np.array([[0, 1, 6]], dtype=np.uint8), 0)) as ia:
            matriz, _ = m.processar_imagem_com_alturas(None, "ia", 6, "distancia")
        ia.assert_called_once_with(None, modo_profundidade="distancia", niveis_max=6)
        np.testing.assert_array_equal(matriz, [[0, 3, 8]])

    def test_troca_modo_reprocessa_original_sem_alterar_gcode_importado(self):
        handler = Mock()
        imagem = Image.new("L", (2, 2), 43)
        with patch.object(m, "_niveis_imagem", 8), patch.object(m, "_imagem_origem", imagem), patch.object(m, "_modo_operacao_atual", "Imagem em tons de cinza (sem IA)"), patch.object(m._repositorio_projeto, "fonte_ativa", return_value="matriz"), patch.object(m, "atualizar_matriz_global") as publicar:
            m.StudioRequestHandler._executar_acao_POST(handler, "mudar_niveis_imagem", {"niveis": 6})
            self.assertEqual(m._niveis_imagem, 6)
            self.assertEqual(set(np.unique(publicar.call_args.args[0])), {3})
            m.StudioRequestHandler._executar_acao_POST(handler, "mudar_niveis_imagem", {"niveis": 8})
            self.assertEqual(set(np.unique(publicar.call_args.args[0])), {1})
            publicar.reset_mock()
            with patch.object(m._repositorio_projeto, "fonte_ativa", return_value="gcode"):
                m.StudioRequestHandler._executar_acao_POST(handler, "mudar_niveis_imagem", {"niveis": 6})
            publicar.assert_not_called()

if __name__ == "__main__":
    unittest.main()
