import unittest
from unittest.mock import Mock, patch
import base64
import io
import numpy as np
from PIL import Image
import smartv46 as m


class NiveisCinzaTests(unittest.TestCase):
    def test_seis_tons_toda_luminancia_e_fundo(self):
        imagem = Image.fromarray(np.arange(256, dtype=np.uint8).reshape(16, 16))
        seis, _ = m.processar_imagem_cinza_para_matriz(imagem, nivel_min=3)
        oito, _ = m.processar_imagem_cinza_para_matriz(imagem)
        self.assertEqual(set(np.unique(seis)), {0, 3, 4, 5, 6, 7, 8})
        self.assertEqual(set(np.unique(oito)), set(range(9)))
        self.assertEqual((seis[0, 0], seis[-1, -1]), (0, 8))
        pixels = np.asarray(imagem.resize((100, 100), Image.Resampling.NEAREST), dtype=np.uint16)
        tons = (pixels * 6 + 127) // 255
        np.testing.assert_array_equal(seis, np.where(tons > 0, tons + 2, 0))
        for rgba in ((255, 255, 255, 0), (0, 0, 0, 255)):
            vazia, _ = m.processar_imagem_cinza_para_matriz(Image.new("RGBA", (4, 4), rgba), nivel_min=3)
            self.assertFalse(np.any(vazia))

    def test_compilacao_usa_bobinas_fisicas_3_a_8(self):
        imagem = Image.fromarray(np.tile(np.arange(256, dtype=np.uint8), (100, 1)))
        matriz, _ = m.processar_imagem_cinza_para_matriz(imagem, nivel_min=3)
        linhas, pontos, _ = m.compilar_matriz_para_estudio(m.aplicar_janela_na_matriz(matriz))
        self.assertTrue(pontos)
        for ponto in pontos:
            self.assertIn(ponto["nivel"], range(3, 9))
            self.assertEqual(ponto["gpio"], m.PINOS_GPIO_Z[ponto["nivel"] - 1])
        z = [linha.split()[0] for linha in linhas if linha.startswith("Z")]
        self.assertTrue(z)
        self.assertTrue(set(z) <= {"Z3", "Z4", "Z5", "Z6", "Z7", "Z8"})

    def test_upload_e_reprocessamento_sem_ia(self):
        imagem = Image.fromarray(np.arange(256, dtype=np.uint8).reshape(16, 16))
        buf = io.BytesIO()
        imagem.save(buf, format="PNG")
        dados = {"processamento": "cinza", "imagem_b64": base64.b64encode(buf.getvalue()).decode(), "niveis_cinza": 6, "nome": "teste.png"}
        handler = Mock()
        with patch.object(m, "_imagem_origem", None), patch.object(m, "_niveis_cinza_atual", 8), patch.object(m, "_modo_operacao_atual", "Imagem em tons de cinza (sem IA)"), patch.object(m, "_repositorio_projeto") as repo, patch.object(m, "atualizar_matriz_global") as publicar, patch.object(m, "processar_imagem_para_matriz", side_effect=AssertionError("Nao usar IA")):
            repo.fonte_ativa.return_value = "matriz"
            m.StudioRequestHandler._executar_acao_POST(handler, "upload_imagem", dados)
            self.assertEqual(m._niveis_cinza_atual, 6)
            self.assertEqual(set(np.unique(publicar.call_args.args[0])), {0, 3, 4, 5, 6, 7, 8})
            self.assertEqual(publicar.call_args.kwargs["nome_imagem"], "teste.png")
            m.StudioRequestHandler._executar_acao_POST(handler, "mudar_niveis_cinza", {"niveis_cinza": 8})
            self.assertEqual(m._niveis_cinza_atual, 8)
            self.assertEqual(set(np.unique(publicar.call_args.args[0])), set(range(9)))
            self.assertEqual(publicar.call_args.kwargs, {})
            with self.assertRaises(ValueError):
                m.StudioRequestHandler._executar_acao_POST(handler, "mudar_niveis_cinza", {"niveis_cinza": 7})
            repo.fonte_ativa.return_value = "gcode"
            publicar.reset_mock()
            m.StudioRequestHandler._executar_acao_POST(handler, "mudar_niveis_cinza", {"niveis_cinza": 6})
            publicar.assert_not_called()
            self.assertEqual(handler._enviar_json.call_args.args[1], 409)
        self.assertIn('id="sel-niveis-cinza"', m.HTML_CONCEITUAL)
