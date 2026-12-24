# Pede ao Painel OBD (se estiver aberto) que se encerre, para poder atualizar ou remover os arquivos.
foreach ($port in 8765..8770) {
  try { Invoke-RestMethod -Method Post -Uri ("http://127.0.0.1:" + $port + "/api/quit") -Body '{}' -ContentType 'application/json' -TimeoutSec 2 | Out-Null } catch {}
}
exit 0
