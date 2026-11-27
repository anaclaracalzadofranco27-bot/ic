#!/usr/bin/env python3
"""Reconstroi a V46 sem alterar o codigo dos fragmentos."""
from pathlib import Path
import argparse

ROOT = Path(__file__).resolve().parents[1]
PARTES = [
    "smartv46_src/01_base/config.pyfrag",
    "smartv46_src/01_base/telemetria.pyfrag",
    "smartv46_src/02_controle/gpio_z.pyfrag",
    "smartv46_src/02_controle/grbl/diagnostico.pyfrag",
    "smartv46_src/02_controle/grbl/simulador.pyfrag",
    "smartv46_src/02_controle/grbl/serial_grbl.pyfrag",
    "smartv46_src/02_controle/grbl/coordenadas_grbl.pyfrag",
    "smartv46_src/02_controle/grbl/comandos_grbl.pyfrag",
    "smartv46_src/02_controle/grbl/movimento_xy.pyfrag",
    "smartv46_src/02_controle/grbl/home_xy.pyfrag",
    "smartv46_src/02_controle/grbl/compatibilidade_grbl.pyfrag",
    "smartv46_src/02_controle/grbl/terminal_grbl.pyfrag",
    "smartv46_src/02_controle/grbl/home_worker.pyfrag",
    "smartv46_src/02_controle/reset_arduino.pyfrag",
    "smartv46_src/03_processamento/visao.pyfrag",
    "smartv46_src/03_processamento/trajetoria.pyfrag",
    "smartv46_src/02_controle/execucao/estado_maquina.pyfrag",
    "smartv46_src/02_controle/execucao/compatibilidade_executor.pyfrag",
    "smartv46_src/02_controle/execucao/gcode.pyfrag",
    "smartv46_src/02_controle/execucao/executor.pyfrag",
    "smartv46_src/04_interface/web.pyfrag",
    "smartv46_src/04_interface/projeto.pyfrag",
    "smartv46_src/04_interface/servidor.pyfrag"
]
DESTINOS = ("smartv46.py", "smartv42.py")


def gerar():
    trechos = [(ROOT / p).read_bytes() for p in PARTES]
    if any(not t.endswith(b"\n") for t in trechos):
        raise ValueError("Cada fragmento deve terminar com uma quebra de linha.")
    codigo = b"".join(trechos)
    compile(codigo, DESTINOS[0], "exec")
    return codigo


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    codigo = gerar()
    for nome in DESTINOS:
        destino = ROOT / nome
        if args.check:
            if not destino.exists() or destino.read_bytes() != codigo:
                parser.exit(1, f"{nome} desatualizado; execute python tools/build_smartv46.py\n")
        else:
            destino.write_bytes(codigo)
    print("SmartV46: arquivos sincronizados.")


if __name__ == "__main__":
    main()
