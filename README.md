# Painel OBD – Honda Fit

Painel de diagnóstico OBD-II para scanners **ELM327 (Bluetooth)**, com visual de painel de carro:
velocímetro, conta-giros, todos os sensores que o veículo informar, leitura de falhas com causas
prováveis e pesquisa na internet, testes de emissões e escolha da imagem do veículo.

> Aviso: use o painel para diagnóstico. Não opere a tela enquanto dirige.

## Status

| Parte | Situação |
|---|---|
| Versão 1 (Python + navegador) para Windows | pronta, pasta `python-v1` |
| Instalador do Windows | gerado automaticamente a cada Release |
| Versão multiplataforma Windows + Android | em planejamento (`docs/ROADMAP.md`) |
| iPhone | adiado (exige adaptador BLE/Wi-Fi e conta Apple) |

## Instalar no Windows

1. Abra a aba **Releases** deste repositório e baixe `Instalar_Painel_OBD.exe`.
2. Execute (se o Windows avisar, clique em *Mais informações > Executar assim mesmo*).
3. Pareie o adaptador ELM327 no Bluetooth do Windows e abra o atalho **Painel OBD Honda Fit**.

## Rodar a partir do código

```
pip install pyserial
python python-v1/obd_dashboard.py          # normal
python python-v1/obd_dashboard.py --demo   # dados simulados, sem carro
```

## Estrutura

```
python-v1/   versão atual (servidor Python + tela web)
windows/     instalador (NSIS) e scripts de instalação
app/         (futuro) tela e lógica compartilhadas Windows/Android
android/     (futuro) projeto Android
docs/        planejamento e decisões
.github/     compilação automática (GitHub Actions)
```

## Publicar uma nova versão

Crie uma **Release** com uma tag no formato `v1.0.1`. O GitHub compila o instalador sozinho e o
anexa à Release (aba **Actions** mostra o andamento).
