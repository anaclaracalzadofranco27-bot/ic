# Manutencao SmartV46

- Os fragmentos em smartv46_src/ sao a fonte oficial. Leia a versao atual antes de editar.
- Quando a proprietaria pedir uma alteracao pelo ChatGPT/Codex, publique os fragmentos modificados diretamente no repositorio autorizado, na branch main, se houver acesso de escrita e o pedido autorizar a publicacao. Nao entregue apenas instrucoes de copia manual.
- Nao edite smartv46.py ou smartv42.py isoladamente: ambos sao gerados por tools/build_smartv46.py. O GitHub Actions sincroniza os dois apos commits na main.
- Sempre que o ambiente permitir, execute o gerador, a verificacao --check e os testes sem hardware antes de publicar. Se nao for possivel, informe a limitacao e verifique o resultado do Actions quando acessivel.
- Preserve Home, limites, intertravamentos e comportamento dos atuadores, exceto quando uma alteracao especifica for solicitada e puder ser validada com seguranca. Nunca execute testes fisicos automaticamente.
- Nao use force push, nao sobrescreva mudancas recentes e nao modifique legacy_v42 para implementar funcionalidades atuais.
- Informe o commit e o estado real da sincronizacao; nao declare testes ou publicacao concluidos sem confirmacao.
