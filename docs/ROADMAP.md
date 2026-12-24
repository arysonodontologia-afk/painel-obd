# Planejamento

## Decisões já tomadas
- Plataformas da primeira etapa: **Windows e Android** (celular e central multimídia). iPhone fica para depois.
- Adaptador atual: ELM327 com **Bluetooth clássico** (funciona em Windows e Android; **não** funciona no iPhone).
- Código e versões no GitHub; cada plataforma se atualiza a partir das **Releases**.

## Fases
1. **Feita** – Versão 1 em Python para Windows, com painel estilo launcher, instrumentos, falhas, instalador.
2. **Núcleo compartilhado** – reescrever em TypeScript a comunicação ELM327, sensores e base de falhas, com testes usando um adaptador simulado.
3. **Windows** – empacotar a tela com o núcleo novo e atualização automática pelas Releases.
4. **Android** – app com módulo nativo de Bluetooth clássico; atualização pelo APK da Release; testes no celular e na central.
5. **Botões de apps** (Waze, Google Maps, Spotify, YouTube Music, Android Auto) – configurar um a um.
6. **iPhone** – somente com adaptador BLE ou Wi-Fi e conta Apple Developer.

## Pontos de atenção
- Centrais multimídia variam em versão do Android, tamanho de tela e permissões.
- Chaves de assinatura do Android (keystore) **nunca** entram no repositório (ficam como *secrets* do GitHub).
- A pesquisa de falhas na internet depende de uma página pública e pode precisar de ajuste.
