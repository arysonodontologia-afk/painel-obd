param([Parameter(Mandatory=$true)][string]$InstallDir)
# Prepara o ambiente do Painel OBD: encontra/instala o Python, cria o ambiente virtual e instala o pyserial.
$ErrorActionPreference = 'Continue'
$log = Join-Path $env:TEMP 'PainelOBD_instalacao.log'
try { Start-Transcript -Path $log -Force | Out-Null } catch {}
function Fail([string]$msg) {
  Write-Host ("ERRO: " + $msg)
  Write-Host ("Detalhes no arquivo: " + $log)
  try { Stop-Transcript | Out-Null } catch {}
  exit 1
}
try { [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12 } catch {}

function Test-Python([string]$exe) {
  if (-not $exe) { return $false }
  if (-not (Test-Path $exe)) { return $false }
  if ($exe -like '*\WindowsApps\*') { return $false }
  try {
    $v = & $exe -c "import sys; print('%d.%d' % sys.version_info[:2])" 2>$null
    if ($LASTEXITCODE -ne 0) { return $false }
    $p = ([string]($v | Select-Object -First 1)).Trim().Split('.')
    return (([int]$p[0] -eq 3) -and ([int]$p[1] -ge 9))
  } catch { return $false }
}

function Find-Python {
  $c = @()
  foreach ($n in @('python', 'python3')) {
    $g = Get-Command $n -ErrorAction SilentlyContinue
    if ($g -and $g.Source) { $c += $g.Source }
  }
  $c += @(Get-ChildItem "$env:LOCALAPPDATA\Programs\Python\Python3*\python.exe" -ErrorAction SilentlyContinue | Sort-Object FullName -Descending | ForEach-Object { $_.FullName })
  foreach ($pf in @($env:ProgramFiles, ${env:ProgramFiles(x86)})) {
    if ($pf) { $c += @(Get-ChildItem "$pf\Python3*\python.exe" -ErrorAction SilentlyContinue | Sort-Object FullName -Descending | ForEach-Object { $_.FullName }) }
  }
  foreach ($x in $c) { if (Test-Python $x) { return $x } }
  $py = Get-Command py -ErrorAction SilentlyContinue
  if ($py -and $py.Source) {
    try {
      $e = & $py.Source -3 -c "import sys; print(sys.executable)" 2>$null
      if ($LASTEXITCODE -eq 0) { $e = ([string]($e | Select-Object -First 1)).Trim(); if (Test-Python $e) { return $e } }
    } catch {}
  }
  return $null
}

Write-Host "Procurando o Python 3.9 ou mais novo..."
$py = Find-Python
if (-not $py) {
  Write-Host "Python nao encontrado. Baixando o Python 3.12 (cerca de 25 MB)..."
  $arch = ''
  if ([Environment]::Is64BitOperatingSystem) { $arch = '-amd64' }
  $tmp = Join-Path $env:TEMP 'python_instalador_obd.exe'
  $ok = $false
  foreach ($ver in @('3.12.10', '3.12.9', '3.12.8')) {
    $u = "https://www.python.org/ftp/python/$ver/python-$ver$arch.exe"
    try {
      Write-Host ("Baixando " + $u)
      Invoke-WebRequest -Uri $u -OutFile $tmp -UseBasicParsing
      if ((Get-Item $tmp).Length -gt 5MB) { $ok = $true; break }
    } catch { Write-Host ("Falhou: " + $_.Exception.Message) }
  }
  if (-not $ok) { Fail "Nao foi possivel baixar o Python. Verifique a internet, ou instale o Python 3 em python.org (marcando Add python.exe to PATH) e rode este instalador de novo." }
  Write-Host "Instalando o Python (somente para o seu usuario). Aguarde..."
  $proc = Start-Process -FilePath $tmp -ArgumentList @('/quiet', 'InstallAllUsers=0', 'PrependPath=0', 'Include_test=0', 'Include_doc=0', 'Include_launcher=0', 'Include_tcltk=0', 'Shortcuts=0', 'AssociateFiles=0') -Wait -PassThru
  Remove-Item $tmp -Force -ErrorAction SilentlyContinue
  $py = Find-Python
  if (-not $py) { Fail ("O Python foi instalado, mas nao foi localizado (codigo " + $proc.ExitCode + ").") }
}
Write-Host ("Python em uso: " + $py)

$venv = Join-Path $InstallDir 'venv'
if (Test-Path $venv) { Remove-Item $venv -Recurse -Force -ErrorAction SilentlyContinue }
Write-Host "Criando o ambiente do programa..."
& $py -m venv $venv
if (($LASTEXITCODE -ne 0) -or (-not (Test-Path "$venv\Scripts\pythonw.exe"))) { Fail "Nao foi possivel criar o ambiente do programa (venv)." }

$vpy = Join-Path $venv 'Scripts\python.exe'
$wheels = Join-Path $InstallDir 'wheels'
Write-Host "Instalando o componente de comunicacao serial (pyserial)..."
& $vpy -m pip install --disable-pip-version-check --no-index --find-links $wheels pyserial
if ($LASTEXITCODE -ne 0) {
  Write-Host "Tentando baixar o pyserial pela internet..."
  & $vpy -m pip install --disable-pip-version-check pyserial
  if ($LASTEXITCODE -ne 0) { Fail "Nao foi possivel instalar o pyserial." }
}

Push-Location $InstallDir
& $vpy -c "import serial, obd_core; print('Teste final OK - pyserial', serial.__version__)"
$rc = $LASTEXITCODE
Pop-Location
if ($rc -ne 0) { Fail "O teste final de importacao falhou." }

Write-Host "Ambiente pronto."
try { Stop-Transcript | Out-Null } catch {}
exit 0
