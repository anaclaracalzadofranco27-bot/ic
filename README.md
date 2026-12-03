# Smart Matrix Studio V46

Controle da matriz de pinos pela Raspberry Pi: GRBL (XY), GPIO (Z discreto) e interface web local.

## Executar

Na raiz do repositorio, instale as dependencias de simulacao em um ambiente Python adequado:

```sh
python -m pip install numpy Pillow
python smartv46.py --simulado
```

O navegador abre a interface local; o terminal informa a URL. Para hardware real, configure as dependencias da bancada (pyserial, gpiozero e demais bibliotecas opcionais), portas e protecoes antes de iniciar. O arquivo utiliza /dev/ttyACM0 por padrao (prensa em /dev/ttyACM1) e permite --porta. O modelo ONNX e dependencias de IA sao opcionais e nao estao inclusos no repositorio.

## Diagnostico de simulacao

Ao executar `python smartv46.py --simulado`, a area inicial usa os mesmos limites da area fisica de testes: X de -211,6 a -124 mm e Y de 44,7 a 177,7 mm. O envelope XY e a origem Home permanecem inalterados. Abra a aba **Simulacao**. Com a porta virtual, mostra a operacao reservada, geracao, abortamento, pausa, estado GRBL, fase do Home e sensores virtuais. O historico TX/RX registra os ultimos 400 eventos reais da porta simulada; marque "Incluir consultas ?" para ver os reports periodicos. Os controles permitem forcar X/Y livre ou acionada, descartar 1 ou 3 reports e atrasar o proximo report em 1 ou 3 segundos. A telemetria ociosa tambem pode consumir uma falha de comunicacao. "Restaurar simulacao normal" restaura as chaves e cancela falhas ainda pendentes, sem alterar a referencia nem reiniciar a maquina. Se o Home for invalidado, inicie um novo Home. As falhas nao sao persistidas nem enviadas ao hardware. A simulacao nao reproduz inercia, tempo fisico, perda de passos ou comportamento eletrico da CNC.

## Estrutura de manutencao

| Pasta | Arquivos | Responsabilidade |
|---|---|---|
| 01_base | config, telemetria | Parametros, coordenadas, logs e estado compartilhado |
| 02_controle | grbl/, execucao/, gpio_z | Comunicacao, Home, pulsos, interpretador e execucao |
| 03_processamento | visao, trajetoria | Imagem, niveis e geracao de G-code |
| 04_interface | web, projeto, servidor | Interface, fontes de trabalho, API e inicializacao |

Todos os arquivos fonte estao em smartv46_src/. Edite o fragmento correspondente e reconstrua:

```sh
python tools/build_smartv46.py
python tools/build_smartv46.py --check
python -m unittest discover -s tests -v
```

O gerador concatena os 21 fragmentos em ordem explicita (o executor vem apos a trajetoria) e valida a sintaxe. O resultado e um script autocontido, preservando o namespace compartilhado e o comportamento do arquivo V46 enviado. Nao sao modulos Python independentes. Nao edite diretamente o arquivo gerado. O nome smartv42.py continua disponivel como copia identica para chamadas antigas; ambos executam a V46.

## Organizacao interna do controle

| Caminho em 02_controle/ | Responsabilidade |
|---|---|
| grbl/diagnostico.pyfrag | Alarmes, erros, chaves e limites |
| grbl/simulador.pyfrag | PortaSimulada: protocolo virtual para testes |
| grbl/serial_grbl.pyfrag | Inicio da classe ControladorGRBL, conexao e leitura serial |
| grbl/coordenadas_grbl.pyfrag | Validade do status, MPos, WCO, WPos e parser |
| grbl/comandos_grbl.pyfrag | Envio de comandos, configuracoes, reset e parada |
| grbl/movimento_xy.pyfrag | Jog, movimentos XY, chegada e retorno ao Home |
| grbl/home_xy.pyfrag | Busca das chaves, recuo, G54 e validacao de Home |
| grbl/terminal_grbl.pyfrag | Interpretacao dos comandos do terminal |
| grbl/home_worker.pyfrag | Reserva da maquina e thread do Home |
| execucao/estado_maquina.pyfrag | Estado compartilhado e reserva de operacoes |
| execucao/gcode.pyfrag | Parser, previa e validacao do programa |
| execucao/executor.pyfrag | Snapshot de parametros e motor unificado XY/Z |
| gpio_z.pyfrag | Relés, pulsos e intertravamentos Z |

Os fragmentos de metodos de ControladorGRBL continuam formando **uma unica classe**, na ordem explicita de tools/build_smartv46.py; nao sao arquivos importaveis separadamente. A divisao inicial preserva integralmente o codigo executavel (concatenacao identica byte a byte). Nao corrige ainda os problemas de comportamento apontados na auditoria. Os dois fragmentos de compatibilidade obsoletos foram retirados da versao ativa na etapa 5. O historico anterior continua disponivel no Git e em legacy_v42.

## Atualizacao automatica pelo ChatGPT ou Codex

Ao solicitar uma alteracao no projeto com o GitHub conectado, o assistente pode editar e publicar os fragmentos em smartv46_src/ diretamente na main. O bot GitHub Actions inicia automaticamente a cada push na main, reconstrui smartv46.py e smartv42.py, valida a sintaxe e executa os testes sem hardware. Se houver mudancas nos arquivos finais e todos os testes passarem, publica um commit automatico. Nao e necessario executar o gerador manualmente.

Edicoes apenas no texto de uma conversa, sem commit no GitHub, nao acionam o bot. Caso uma verificacao falhe, o bot nao publica os arquivos gerados. Consulte a aba [Actions](https://github.com/anaclaracalzadofranco27-bot/ic/actions) para acompanhar o resultado; a execucao manual do workflow na main tambem permite resincronizar. Uma atualizacao no GitHub nao instala automaticamente o codigo na Raspberry Pi.

## Importar imagem em tons de cinza (sem IA)

Use o botao "Carregar imagem em tons de cinza" para converter diretamente a luminancia em niveis discretos. O seletor "Tons de cinza" oferece 8 tons (Z1–Z8, padrao) ou 6 tons (Z3–Z8, sem acionar bobinas 1 e 2). Em ambos, preto = Z0 (nao plotar), branco = Z8 e os valores intermediarios sao quantizados por arredondamento em 0..8 ou 0..6; no modo de 6 tons os niveis positivos sao deslocados para Z3–Z8. Tons muito escuros podem arredondar para Z0. Ao mudar o seletor com uma imagem em cinza ativa, a imagem original e reprocessada e o mapa e G-code sao atualizados; caso contrario, a escolha vale para a proxima importacao em cinza. O modo nao altera a IA, o G-code importado nem os testes manuais das bobinas. Pixels transparentes sao tratados como fundo preto. A imagem mantem a proporcao e passa pelo encaixe na janela fisica existente, sem segmentacao, ONNX ou normalizacao de contraste. O compilador ignora todos os pontos de nivel zero. O seletor de profundidade permanece disponivel para escolher o modo da proxima imagem IA; nao modifica a imagem em tons de cinza nem o G-code ativo. Ao carregar uma imagem IA, o seletor reprocessa a imagem atual. O G-code importado pela interface usa os tempos e pulsos Z configurados no painel, preservando os niveis Z do arquivo.

## Execucao e formato do G-code

O compilador gera G21/G90/G54, movimentos XY e Z1..Z8. O formato legado M42 P1 com Z_LEVEL continua aceito; GPIO informado deve corresponder ao mapa, mas tempos e pulsos do comentario nao comandam a maquina. Os marcadores M3 S1000, M5 e G4 P0 sao aceitos e ignorados. A configuracao Z do painel e congelada no inicio do trabalho. A validacao integral da trajetoria ocorre uma vez apos preparar o GRBL, antes do primeiro movimento; as verificacoes de chegada, Home, geometria, Z e abortamento durante execucao permanecem. O tracejado amarelo indica o primeiro deslocamento previsto, partindo da posicao confirmada ao carregar a previa ou do Home estimado. Nao e uma animacao fisica.

## Trabalho atual

A ultima importacao bem-sucedida (imagem IA, imagem em tons de cinza ou G-code) passa a ser o trabalho ativo automaticamente. A interface mostra apenas o tipo e nome do arquivo. Ao carregar uma nova imagem, o G-code anterior deixa de estar disponivel; para usa-lo novamente, importe o arquivo. A confirmacao de inicio e a verificacao da revisao continuam obrigatorias. O teste XY de matriz nao pode executar uma matriz antiga enquanto houver G-code ativo.

## Visualizacao e diagnostico

O mapa 2D/3D ocupa a maior parte do painel direito, com proporcao quadrada preservada. O botao Ver G-code abre uma janela de somente leitura com todas as linhas do trabalho atual, sem executar comandos. O Historico de operacoes permanece visivel e o botao Abrir Terminal continua disponivel para diagnostico. A quantidade de pinos fica no cabecalho do mapa.

## Painel de operacao

Nao ha barra lateral: a tela mostra diretamente o painel de Operacao, que reune area de plotagem, movimentacao manual, mover para coordenadas XY, teste e velocidade XY, e cabecote Z em uma lista de secoes com rolagem. Posicao, Home XY, desbloqueio de alarme, reinicio GRBL e comandos de plotagem ficam no painel fixo compartilhado, inclusive durante diagnosticos virtuais. Teste XY e velocidade ficam na aba Operacao. Consulte os parametros GRBL pelo terminal. O bloco de simulacao e separado do painel de operacao. As selecoes fixas G54 e encaixe obrigatorio nao precisam de controles visuais. Os parametros e protecoes fisicas permanecem inalterados. Os passos da movimentacao manual sao 3, 5 e 10 mm (padrao 3 mm, o passo da grade de pinos).

## Referencia de posicao

A placa pode conservar G54 antigo na EEPROM mesmo com MPos zerado. O programa invalida a referencia e o cache de WCO ao reconectar/resetar, aceita relatorios de tres ou quatro eixos, e exige MPos/WCO/WPos coerentes apos G10 L20 P1 X0 Y0. XY e Z dependem de leitura confirmada, Home e intertravamentos existentes. A interface distingue a posicao bruta do GRBL da posicao fisica referenciada; nao desenha cabecote sem posicao valida. A origem Home (0,0) coincide com o pino inferior direito da grade de 3 mm. A serpentina parte da coluna ativa mais a direita, de baixo para cima, ignorando Z0. Nao altera parametros EEPROM nem sentidos de Home; o operador pode editar os recuos. Confirme alimentacao dos drivers antes do Home: o GRBL nao mede deslocamento real por encoder.

A posicao XY reportada nao e arredondada para um pino: o indice da grade e continuo, sem clamp ou espelhamento, e fica ausente fora dos centros extremos. A proximidade a um centro continua sendo calculada separadamente apenas para os intertravamentos Z; a tolerancia existente nao desloca o alvo. A previa 2D/3D do G-code usa as coordenadas continuas dos acionamentos. Home e primeiro pino aparecem como um unico marcador. A grade continua com passo de 3 mm.

## Parada e retomada

Abortar (inclusive durante jog) e Reiniciar GRBL solicitam a mesma parada: ativam o evento de interrupcao, invalidam Home e enviam Hold + Ctrl+X sem esperar pelo lock de leitura serial. O Jog manual usa G1, portanto 0x85 sozinho nao o cancela; 0x85 permanece interno ao Home por $J. A nova operacao so limpa o abortamento apos o worker anterior e o envio da parada terminarem. O preflight ja ocorre com reserva. Pausar/Retomar e terminal compartilham o estado; Hold durante Home interrompe a referencia. Retomada apos abortamento nao e permitida. Escritas GRBL possuem timeout de 0,3 s. A parada por software nao confirma parada fisica. Use E-stop eletrico independente.

## Protocolo serial GRBL

O leitor conserva bytes parciais entre consultas e separa linhas LF/CRLF, inclusive varios reports num mesmo pacote. Existe uma unica transacao de comando por vez. Timeout, escrita parcial, erro de transporte ou ACK inesperado invalida a sessao e o Home; nao se repete movimento automaticamente. Apos reset, ACK de linha incerto exige banner GRBL antes de novos comandos. Quando nao havia ACK incerto e o reset foi escrito integralmente, aceita diagnostico $G com resposta modal/ok e dois reports parados, mesmo sem banner. Alarm permanece bloqueado para movimento. Na abertura inicial sem transacao incerta, se o firmware nao emitir banner, o programa consulta ? e $G, exige status Idle/Alarm com coordenadas validas e resposta modal seguida de ok. Esse diagnostico nao confirma Home nem envia movimentos. Apos timeout de comando de linha ou falha de protocolo, permanece obrigatorio o novo banner; reconectar nao elimina essa exigencia. Inicializacao e recuperacao compartilham a mesma sondagem, que distingue status intercalado de ACK e nao publica posicoes intermediarias. Uma falha do diagnostico inicial tambem exige reset/banner. Uma consulta ? pendente nao e reenviada: a resposta atrasada e descartada e uma nova consulta confirma a posicao. Consultas normais respeitam intervalo minimo de 200 ms. Durante Home, a primeira perda de report interrompe a busca, cancela Jog, invalida Home e tenta recuperar somente diagnosticos ($G e dois Idle estaveis); nao retoma movimento. Em movimento, o report deve pertencer a mesma sessao serial e ter MPos confirmada. A recuperacao confirmada possui resultado tipado (HomeStatusRecuperado), independente do texto da mensagem. O erro informa motivo, consulta, espera total, prazo, pendencia, sessao e buffer. Os prazos permanecem 0,5 s apos '?' em movimento, cadencia minima de 0,2 s; em repouso, diagnostico 3 s e ate 10 s no caminho de Home com ultimo Idle e sem report/comando pendente. A parada conserva as duas invalidacoes: antes do lock de escrita e depois da troca de sessao, para publicar posicao invalida na nova sessao. Se falhar, solicita Hold + reset. Durante G1, uma leitura ausente solicita parada. Fora de movimento, perda de report com ultimo estado Idle ou Alarm pode recuperar comunicacao por $G e dois reports estaveis sem cancelar Jog nem desbloquear Alarm. Home aguarda automaticamente a transicao Jog/Run para Idle antes de consultar $, sem emitir novo movimento nesse intervalo; os modais iniciais redundantes foram removidos (jogs possuem G91/G21). G21/G90/G54 sao definidos na gravacao da origem. O terminal permite ? explicito em sessao dessincronizada como diagnostico bruto, sem publicar posicao ou autorizar movimento; ACK incerto continua exigindo reset/banner antes de qualquer comando de linha (inclusive $X). Consultas $$/$G/$# podem funcionar em Alarm sincronizado, inclusive apos recuperacao de status, sem desbloqueio automatico. Polling de interface nao disputa lock serial, nao acumula esperas sobre report pendente e nao envia consulta extra apos leitura de linha. Terminal e preflight Home usam um caminho unico de recuperacao de report perdido parado, sem reset desnecessario; durante movimento mantem cancelamento e validacao dos sensores. A consulta $$ completa por Home permanece obrigatoria para confirmar configuracao real. Consultas explicitas e polling parado aguardam ate 3 s apos escrever ?, drenam report atrasado por ate 250 ms e tentam report novo antes de $G. Na recuperacao sem movimento autorizado, cada amostra pode ser consultada ate cinco vezes; somente ? e repetido, nunca G-code. Uma resposta atrasada seguida de report fresco na mesma sessao nao exige novo Home se a referencia continuar valida. Durante busca XY permanece o prazo de 500 ms: perda cancela jog, tenta recuperar somente diagnosticos e exige novo Home solicitado pelo operador; nao continua busca sem leitura de chaves. A recuperacao nao certifica parada mecanica, e o novo Home deve ser iniciado pelo operador. O cache $$ e substituido por uma consulta completa bem-sucedida; consultas falhas nao retornam cache antigo como sucesso. A interface informa sincronismo da porta. A validacao do posicionamento, Home e Z continua obrigatoria. Nao altera EEPROM, direcoes, recuos, geometria ou firmware GRBL.

## Estado unico de posicionamento

EstadoPosicaoGRBL e um registro imutavel por publicacao: MPos, WPos logico, WCO, chaves, estado, revisao, sessao e validade da referencia. WPos nativo e interpretado temporariamente, sem armazenamento duplicado. Campos FS/Ov sao aceitos no report, mas nao armazenados porque nao possuem consumidores. A API de status nao envia mais MPos/WCO/WPos nativo, indicadores de validade individuais, revisao/sessao ou WCS sem consumidores na interface; mantem posicao logica, estado, chaves e diagnostico virtual com report bruto. Os dados internos de MPos/WCO, revisao/sessao e validade permanecem para validacao. O parser calcula os vetores antes de publicar; WCO periodico so pode ser reaproveitado dentro da mesma sessao. A API, validacoes XY/Z, preflight e confirmacao de Home usam uma leitura unica, sem arredondar valores aos pinos. Os consumidores acessam exclusivamente capturar_posicao(); as propriedades antigas de compatibilidade foram removidas. O interpretador de reports e compartilhado entre a leitura normal e a sondagem serial, sem publicar dados por si so. A confirmacao G54 usa a mesma validacao geometrica na espera e na confirmacao final sob lock; nenhuma tolerancia ou prazo foi alterado. A interface recebe null para coordenadas nao confirmadas, em vez de confundir zero com posicao desconhecida. Registro anterior nao pode autorizar nova operacao apos invalidacao. O estado do job, progresso e informacoes auxiliares de interface ainda usam estruturas existentes e serao revisados nas proximas etapas; nao sao parte do snapshot de posicao. Nenhum parametro fisico, firmware, percurso ou tolerancia foi alterado.

## Prensa de reset dos pinos

A prensa e controlada por um Arduino Mega separado, com o firmware proprio ja gravado (9600 baud): `I` + Enter inicia o ciclo e qualquer caractere durante o ciclo aborta (a chapa sobe e o carro volta ao Home da prensa). Nao e necessario instalar a IDE do Arduino no Raspberry.

- Porta padrao `/dev/ttyACM1` (GRBL em `/dev/ttyACM0`). Altere com `--porta-prensa` ou `SMART_MATRIX_PORTA_PRENSA`. O GRBL nunca abre a porta da prensa, e a prensa recusa a porta do GRBL.
- Botao **Resetar pinos (prensa)** no Controle de plotagem, somente manual, com confirmacao. Exige Home valido: o cabecote vai primeiro para a origem (0,0) e so entao o ciclo comeca. Depois de Abortar, faca Home XY (ele termina na origem) e acione a prensa.
- Durante o ciclo a maquina fica reservada (sem plotagem, Home, jog ou Z) e o programa so escuta o Arduino. A tela mostra ciclo, etapa e tempo.
- Abortar interrompe a prensa. Prazo do ciclo: 5 minutos (`PRENSA_PRAZO_CICLO_S`); acima disso o abortar e enviado automaticamente.
- Abrir ou fechar a USB do Mega o reinicia (relés desligados). Ao fechar o programa durante um ciclo, ele aborta e espera ate 20 s pelo recolhimento antes de fechar a porta.
- Com dois Arduinos, `ttyACM0` e `ttyACM1` podem trocar depois de reiniciar o Raspberry. Se a porta da prensa responder como GRBL, o programa avisa e bloqueia o botao. Para nomes fixos, use os caminhos de `/dev/serial/by-id/`.

## Valores vigentes de prazos e Home

Os valores abaixo vem de `smartv46_src/01_base/config.pyfrag` e prevalecem sobre numeros citados nas secoes de historico mais abaixo.

| Parametro | Valor |
|---|---|
| Prazo de resposta GRBL (ACK, status em movimento/repouso, transicao de pausa, banner, liberacao das chaves) | 60 s |
| Janela por consulta `?` (movimento XY, Home, Z) | 0,5 s dentro do prazo total |
| Espera por report atrasado (drenagem) | 0,25 s |
| Intervalo minimo entre consultas `?` | 0,2 s |
| Validade do ultimo report para reutilizacao | 3 s |
| Home: feed de busca e recuo | 300 mm/min |
| Home: trecho de busca | 100 mm |
| Home: curso maximo por eixo | 300 mm |
| Home: recuo padrao | X=14 mm, Y=7,3 mm |
| Abortar repetido sem reenviar Ctrl+X | 1 s |

Na busca do Home, leituras de status perdidas nao cancelam o Jog antes do prazo do trecho. Isso e intencional: cancelar na primeira perda interrompia o Home com frequencia na bancada.

## Home XY consolidado

O botao Home usa uma unica configuracao nominal e uma unica reserva (nomes antigos da API convergem para a mesma rotina). Busca nativa X-/Y-, curso maximo 300 mm por eixo, trecho de 100 mm, feed 300 mm/min (perfil V46.5 informado como funcional na bancada), recuos editaveis de 0,1 a 100 mm por eixo (padrao X=14 mm e Y=7,3 mm). O botao Home inicia sem janela de confirmacao, com orientacao fixa de seguranca na interface. Os ultimos recuos aceitos ficam salvos no navegador. Sentido ou recuo invalido e rejeitado antes de movimentar. O limite de 100 mm e de software, nao confirma curso fisico livre: confira a folga real e a referencia da grade antes de usar recuos longos. A busca por chaves inicia com um jog conjunto X/Y. Ao detectar contato, cancela a fila de ambos, confirma Idle e a chave, recua o eixo localizado e continua somente com os eixos pendentes, descontando o curso ja percorrido. Registra cada contato individualmente; nao exige que ambas as chaves fiquem pressionadas ao mesmo tempo. Em fases comprovadamente paradas, com ultimo Idle e sem consulta/comando pendente, aguarda ate 10 s por resposta; a recuperacao serial e a consulta sem Idle confirmado conservam 3 s. Durante movimento preserva o cancelamento por falta de leitura (500 ms apos envio de nova consulta, mais a cadencia normal de ate 200 ms; report pendente nao ganha prazo extra). O log de falta de status informa o tempo desde o envio de ?. Apos liberar ambas as chaves, duas leituras Idle confirmam a liberacao; G54 e gravado somente apos essa etapa. O programa consulta $# (G54 XY deve corresponder ao MPos final e G92 XY deve estar zerado), $G (G54/G21/G90) e um novo status coerente antes de confirmar a referencia. Falha apos inicio da busca usa a rotina unificada de parada e exige novo Home; nao repete movimentos. Nenhum ajuste de EEPROM, NC ou de geometria da grade e feito. O operador deve confirmar alimentacao e identificar a chave de origem Y: se as duas chaves Y compartilham Pn:Y, o software nao consegue distinguir qual foi acionada. Nao foi adicionada segunda aproximacao lenta nesta etapa porque a mecanica precisa ser validada na bancada. O simulador tem chaves fixas e relatorio G92 coerente com o Home.

## Limpeza de codigo obsoleto

Foram removidos os dois fragmentos de compatibilidade, a calibracao ABCD/Y2, espelhamentos e inversoes sem efeito, fila sem produtores, parsers de coordenadas antigos, persistencia de calibracao desativada, comandos e controles de interface sem caminho ativo. O terminal mantem a lista restrita de comandos; comandos desconhecidos sao rejeitados, nao enviados a placa. O simulador conserva os recursos de protocolo para testes. O executavel smartv42.py continua como alias identico de smartv46.py. A geometria continua usando a unica conversao XY, Home (0,0), pino de referencia independente e passo de 3 mm; a tolerancia de distancia ao centro nao foi alterada. Nenhum comando de Home, abortamento, GPIO Z ou parametro de placa foi alterado.

## Coordenadas e protecoes

X logico negativo corresponde a X nativo GRBL positivo; Y nao muda. O envelope XY vai de X -211,6 a 0 e Y 0 a 177,7 mm. A janela inicial Z de testes informada pelo operador e X -211,6 a -124 e Y 44,7 a 177,7 mm, tanto na maquina real como no simulador. Os quatro valores sao editaveis na interface em Area de plotagem > Aplicar, dentro do envelope XY. A nova janela determina onde os acionamentos normais de Z sao permitidos e recompila a matriz carregada. A mudanca vale na sessao atual; ao reiniciar, voltam os valores iniciais. Antes de mudar a janela na maquina real, confirme a area de pinos e o percurso fisico com Z desligado. O passo dos pinos e 3 mm. Home pelas chaves, grade com origem no Home, GPIOs em repouso fora de operacao e verificacoes de chegada permanecem. Nao envie o G-code hibrido diretamente ao GRBL.

A reorganizacao nao altera firmware nem parametros de movimento, e nao constitui validacao de seguranca mecanica. Teste primeiro em simulacao e valide a bancada com protecoes fisicas independentes antes da operacao real.

## Historico

A pasta legacy_v42 conserva os fontes, documentacao e testes anteriores para consulta. A suite ativa e especifica da V46 e contem testes iniciais sem hardware; nao substitui validacao de regressao completa nem testes na CNC.

### Coordenacao XY e GPIO Z

O GRBL confirma a chegada XY. O controle dos pulsos Z usa a ultima publicacao Idle com Home e coordenadas validos (janela de atualidade existente de 3 s); nao envia uma nova consulta `?` a cada pulso quando a leitura permanece valida. Se a leitura expirar ou for invalidada, atualiza antes do proximo pulso. A reserva de operacao e a fase Z impedem comandos de movimento concorrentes, sem bloquear Abortar. Os reles sao desligados ao final da sequencia e a espera pos-Z do ciclo permanece. Nao confundir esta coordenacao por software com um intertravamento eletrico ou sensor fisico de retorno do cabecote.

### Teste manual dos GPIOs Z

Os testes manuais Z1 a Z8 e a sequencia de reles, assim como a plotagem automatica, usam a referencia obtida pelo Home XY, sem confirmacao visual adicional. O teste manual continua exigindo XY referenciado e parado, posicao valida dentro da area Z e alinhamento com o centro nominal de um pino; o operador deve verificar fisicamente o alinhamento e a area livre antes de acionar. O teste nao altera a calibracao.

### Teste direto de Z sem preparar o modo de plotagem

O comando manual Z1 a Z8 ou teste de reles prepara temporariamente os GPIOs em repouso se a plotagem estiver configurada somente XY. Ao finalizar, desliga e libera os GPIOs, sem habilitar Z na proxima plotagem. A confirmacao da grade nao e solicitada no teste manual. A validacao de repouso XY e posicao dentro da area/centro nominal continua, bem como Abortar, reserva de movimento e separacao fisico/simulado. Nao existem botoes de permissao na secao Cabecote Z. A plotagem completa prepara Z automaticamente quando o programa contem pulsos; o teste de trajetoria XY continua separado. O clique de teste na maquina real solicita acionamento fisico, portanto deve ser usado somente com cabeçote em condicao segura.

A interface nao possui comando para redefinir a origem da grade pela posicao atual. A grade tem origem unica no Home. Os GPIOs sao preparados pelo comando direto de teste ou pelo inicio de uma plotagem com Z e liberados ao final da operacao. A referencia da grade e estabelecida automaticamente ao concluir o Home XY, sem depender da visao do usuario.

### Diagnostico eletrico isolado dos GPIOs

Os botoes individuais GPIO 1 a 8 da secao Cabecote Z solicitam `testar_gpio_isolado`, sem exigir a janela de plotagem nem o centro de um pino. Use exclusivamente com a alimentacao dos atuadores fisicamente isolada; o programa nao possui sensor que comprove essa condicao. O teste aciona a saida eletrica real, nao e simulacao. O controle XY parado, abortamento, modo real/simulado e limites dos pulsos permanecem. O teste fisico `testar_z` continua sujeito a geometria; nenhuma flag dispensa geometria em um job de plotagem. O terminal integrado nao aciona Z: Z1..Z8, TESTE_Z, T e SEQ_Z sao recusados e o acionamento fica somente nos botoes da secao Cabecote Z.

O servidor aceita POST somente em `/api/action`, com `Content-Type: application/json`, `Host` igual a `127.0.0.1:<porta>` ou `localhost:<porta>` e, quando enviado, `Origin` da mesma origem. Outra pagina aberta no navegador nao consegue enviar comandos para a maquina.

Recuos padrao do Home: X=14 mm e Y=7,3 mm. A origem G54 continua sendo definida depois dos recuos e da liberacao das chaves. Na calibracao da bancada, ajuste os recuos para centralizar o primeiro pino.

### Calibracao GRBL pelo terminal

O terminal integrado aceita ajustes $100/$101 (passos/mm), $110/$111 (velocidade maxima) e $120/$121 (aceleracao), com valores positivos e finitos, ponto ou virgula decimal. O comando e enviado apenas com GRBL em Idle, sem job/Home ou parada em andamento; nenhum ajuste e repetido automaticamente. A gravacao de passos/mm invalida a referencia XY, exigindo novo Home. Consulte $$ para confirmar os valores na placa. Nao ha gravacao automatica de valores calculados ao iniciar o programa. Os recuos padrao do Home sao X=14 mm e Y=7,3 mm, editaveis na interface; a liberacao das chaves permanece obrigatoria. Confira o deslocamento fisico e a grade apos calibrar.

### Painel Cabeçote Z

Testes elétricos individuais Z1–Z8 (isolar alimentação dos atuadores) e sequência física Z1–Z8, tempos ligado/desligado/pausa e pulsos por nível. O ajuste de Feed fica na aba Operação, na mesma linha do botão Testar imagem somente XY, de 50 a 20000 mm/min, padrão 900. Aplica-se à plotagem da matriz, jog e retorno à origem. Home permanece em 300 mm/min, mover para XY e teste XY conservam seus feeds reduzidos. O limite do campo não é garantia de velocidade fisicamente segura. O prazo de movimento considera F e os limites e acelerações conhecidos do cache GRBL. No terminal, $$ consulta a configuração GRBL; $110/$111 definem os limites máximos de velocidade X/Y e $120/$121 as acelerações. Esses limites não substituem o F dos comandos de movimento. G-code importado conserva feeds explícitos. Nenhum parâmetro EEPROM é alterado automaticamente.

### Origem única Home / primeiro pino

O pixel (99,99) corresponde a G54 (0,0), e (0,0) da imagem corresponde a X-297 Y297. O envelope XY anterior não foi ampliado. A área Z de testes de 87,6 × 133 mm está em X -211,6 a -124 e Y 44,7 a 177,7 mm, conforme informado pelo operador. Home (0,0) fica fora dessa janela de testes. A origem da grade não mudou; confira fisicamente com Z desligado antes de plotar. Os recuos continuam configuráveis. A conclusão do Home físico, com chaves liberadas e coordenadas validadas, estabelece a referência automaticamente, sem botão de confirmação visual. Home sozinho não mede alinhamento mecânico. G-code gerado pela versão anterior com marcador Smart Matrix é recusado; recompile a imagem. Arquivos externos sem marcador devem ser revisados nas novas coordenadas, sem conversão automática.

## Movimentos XY

O Jog relativo, o deslocamento absoluto e o retorno a origem compartilham o mesmo executor. O alvo relativo e calculado a partir de um report Idle atual, revalidado antes da escrita do G1. O retorno a origem usa o timeout calculado a partir desse mesmo report. Os controles de movimento manual sem feed explicito usam FEED_RATE; confirme a velocidade configurada antes de mover hardware real. Em movimento, o prazo de 0,5 s de resposta conta apos o envio de ?, com cadencia minima de 0,2 s. A sessao e a referencia devem permanecer validas; estado inesperado, chave XY ativa, report perdido ou posicao invalida solicita parada. Tres Idle validos e divergentes confirmam falha de chegada. A pausa suspende o prazo geral pela duracao efetiva; o limite do alvo e a tolerancia de chegada nao mudaram.

### Pausa e confirmacao do movimento XY

Uma rejeicao tipada antes da escrita do G1 permite releitura e recalculo do alvo (uma revalidacao), sem repetir comandos transmitidos. Em movimento, o executor continua consultando status inclusive durante a pausa, distingue Hold inesperado de pausa/retomada solicitada, e verifica a posicao reportada contra o envelope com a tolerancia existente. A transicao Hold tem prazo de 2 s, mantendo o prazo de resposta de 0,5 s por consulta e a parada por perda de report. Nenhuma retomada e enviada automaticamente. O G1 normal trata tambem Pn:X/Y recebido durante o ACK, sem mudar a busca do Home. Coordenadas/feed efetivamente arredondados e timeout finito sao validados antes da escrita. A parada geral, a dupla invalidacao e os limites fisicos permanecem.

O executor XY separa preparacao, transmissao e monitoramento sem caminhos paralelos. O resultado da escrita diferencia rejeicao local, releitura segura, error explicito e falha de protocolo. Uma transacao anterior pendente continua exigindo parada; nenhum G1 incerto e repetido. Pausas duplicadas nao enviam outro Hold. O registro imutavel da pausa acumula a duracao de todos os ciclos, inclusive transicoes entre reports. Somente Idle ou Hold:0 confirmam repouso (Hold:1 indica desaceleracao; Hold sem subestado nao confirma). O simulador reporta Hold:0; a compatibilidade do firmware fisico deve ser confirmada antes de uso real.

### Home XY: busca e recuo consolidados

Os defaults vem de ConfiguracaoHomeXY: 300 mm/min, trecho 100 mm, cursos 300 mm, recuos X=14/Y=7,3 mm (editaveis). A busca controla a fila por eixo com capacidade nominal de 1,5 trecho, monitora sentido/curso e cancela o Jog ao detectar contato inclusive no ACK. Recuo de um ou dois eixos usa o mesmo executor; duas amostras Idle consecutivas confirmam a liberacao. A sessao serial permanece a mesma do diagnostico inicial ate a confirmacao de G54. A origem e fixa (0,0); entradas antigas de origem zero sao aceitas, offsets diferentes rejeitados. Pn:Y inicialmente ativo nao identifica a extremidade: o programa bloqueia o Home sem Jog e sem reset automatico, ate que exista identificacao confiavel/liberacao segura. Nao mova manualmente a maquina. A simulacao de Jog interpola segmentos em tempo acelerado e descarta fila no cancelamento; nao modela desaceleracao, inercia ou deslocamento mecanico real.

### Revisao de supervisao do Home

ACK de Jog tem limite de 0,5 s, com consultas realtime intercaladas quando a resposta de linha atrasa. Nenhum Jog com ACK incerto e reenviado. A reserva exclusiva vale para entrada direta e worker; a flag de movimento pendente e armada imediatamente antes da escrita e so e liberada por repouso confirmado. Falhas em repouso tentam releitura limitada, sem cancelar Jog; se houver movimento/ACK incerto ou estado inesperado, solicita parada. A recuperacao inicial pode sincronizar antes de fixar a sessao, mas reset/troca depois disso invalida o Home. Prazos de fase limitam o leitor serial, sem incluir eventual recuperacao/parada de emergencia. A fila continua limitada a 1,5 trecho, aceita trechos menores e verifica progresso e curso durante cancelamento. A tolerancia de recuo considera a resolucao configurada e a distancia solicitada. Busca/recuo preservam o mesmo feed. A EEPROM e consultada e os parametros relevantes sao validados numericamente e registrados; isto nao confirma a polaridade, sentidos ou calibracao mecanica reais. O simulador aceita escala_tempo_jog=1.0 e atraso_proximo_ack_jog_s para testes; nao modela inercia nem falhas fisicas. A identificacao das duas chaves Y e a protecao eletrica independente continuam pendentes de bancada.

### Conferencia antes da bancada

O comando de diagnostico ? do terminal preserva o evento de abortamento; apos parada, consulta somente status bruto, sem enviar comandos de linha, sem publicar posicao utilizavel e sem autorizar novo movimento. Marcadores de alarme/contato atrasado encerram a verificacao do Home imediatamente. Antes de G10, um report Idle atual com chaves livres deve confirmar MPos estavel em relacao ao ultimo recuo (tolerancia de curso existente); a leitura e revalidada antes da escrita. A validacao automatizada continua obrigatoria antes de usar hardware real.

### Diagnostico fisico XY antes do Home

Com GRBL fisico conectado, abra Simulacao > Diagnostico fisico XY. Com Z isolado, parada eletrica independente testada, percurso livre e ampla folga em todos os sentidos, confirme cada teste. Selecione 0,5/1/2 mm por eixo e 30/60/120 mm/min, ou 10 mm em um unico eixo a 30/60 mm/min. Confirme folga fisica maior que a distancia selecionada. X/Y sao sentidos nativos GRBL, iguais aos utilizados pelo Home. Um unico Jog relativo e supervisionado por consulta de status; contato, perda de status ou erro solicitam parada, sem repetir o movimento. MPos indica passos comandados, nao mede o deslocamento fisico. A referencia permanece invalida e o Home normal continua obrigatorio para operar na malha. O botao Parar utiliza a parada serial existente e nao substitui a emergencia eletrica. Os controles virtuais de injeção de falhas permanecem separados.

No diagnostico fisico, marque a confirmacao de seguranca na propria aba antes de cada teste. A marcacao e consumida ao enviar a solicitacao. A interface mostra a hora, direcao, distancia, velocidade e resultado de cada tentativa, inclusive bloqueios locais; o historico do Python registra as solicitacoes recebidas e seus resultados. A parada serial possui mensagem separada e nao substitui o E-stop. Nao ha janela confirm() do navegador neste diagnostico.
