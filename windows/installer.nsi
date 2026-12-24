Unicode true
SetCompressor /SOLID lzma
!define APP "Painel OBD Honda Fit"
!ifndef VER
  !define VER "1.0"
!endif
!define UNKEY "Software\Microsoft\Windows\CurrentVersion\Uninstall\PainelOBD"

Name "${APP}"
OutFile "Instalar_Painel_OBD.exe"
InstallDir "$LOCALAPPDATA\PainelOBD"
RequestExecutionLevel user
BrandingText "${APP} ${VER}"

!include "MUI2.nsh"
!include "LogicLib.nsh"
!define MUI_ICON "installer.ico"
!define MUI_UNICON "installer.ico"
!define MUI_ABORTWARNING
!define MUI_WELCOMEPAGE_TITLE "${APP}"
!define MUI_WELCOMEPAGE_TEXT "Este assistente instala o painel de diagnóstico para scanners OBD-II ELM327 (Bluetooth) neste computador.$\r$\n$\r$\nSe o Python não estiver instalado, ele será baixado e instalado automaticamente (é necessária conexão com a internet nesse caso).$\r$\n$\r$\nA instalação é só para o seu usuário e não pede senha de administrador."
!insertmacro MUI_PAGE_WELCOME
!insertmacro MUI_PAGE_INSTFILES
!define MUI_FINISHPAGE_TITLE "Instalação concluída"
!define MUI_FINISHPAGE_TEXT "O painel foi instalado e os atalhos foram criados na Área de Trabalho e no Menu Iniciar.$\r$\n$\r$\nLembre-se de parear o adaptador ELM327 nas configurações de Bluetooth do Windows antes de conectar."
!define MUI_FINISHPAGE_RUN
!define MUI_FINISHPAGE_RUN_TEXT "Abrir o painel agora"
!define MUI_FINISHPAGE_RUN_FUNCTION LaunchApp
!insertmacro MUI_PAGE_FINISH
!insertmacro MUI_UNPAGE_CONFIRM
!insertmacro MUI_UNPAGE_INSTFILES
!insertmacro MUI_LANGUAGE "PortugueseBR"

Function LaunchApp
  SetOutPath "$INSTDIR"
  Exec '"$INSTDIR\venv\Scripts\pythonw.exe" "$INSTDIR\obd_dashboard.py"'
FunctionEnd

Section "Instalar"
  SetOutPath "$INSTDIR"
  IfFileExists "$INSTDIR\parar.ps1" 0 sem_parar
    nsExec::Exec 'powershell -NoProfile -ExecutionPolicy Bypass -File "$INSTDIR\parar.ps1"'
    Pop $0
    Sleep 1500
  sem_parar:

  File "app\obd_dashboard.py"
  File "app\obd_core.py"
  File "app\painel_obd.ico"
  File "app\setup_python.ps1"
  File "app\parar.ps1"
  File "app\LEIA-ME.txt"
  SetOutPath "$INSTDIR\wheels"
  File "app\wheels\*.whl"
  SetOutPath "$INSTDIR\veiculos"
  File "app\veiculos\*.png"
  SetOutPath "$INSTDIR"

  DetailPrint "Preparando o Python e o ambiente do programa (pode levar alguns minutos)..."
  nsExec::ExecToLog 'powershell -NoProfile -ExecutionPolicy Bypass -File "$INSTDIR\setup_python.ps1" -InstallDir "$INSTDIR"'
  Pop $0
  ${If} $0 != "0"
    MessageBox MB_OK|MB_ICONSTOP "Não foi possível concluir a instalação.$\r$\n$\r$\nVeja os detalhes no arquivo:$\r$\n%TEMP%\PainelOBD_instalacao.log"
    Abort "Falha ao preparar o Python."
  ${EndIf}

  CreateShortCut "$DESKTOP\${APP}.lnk" "$INSTDIR\venv\Scripts\pythonw.exe" '"$INSTDIR\obd_dashboard.py"' "$INSTDIR\painel_obd.ico" 0
  CreateDirectory "$SMPROGRAMS\${APP}"
  CreateShortCut "$SMPROGRAMS\${APP}\${APP}.lnk" "$INSTDIR\venv\Scripts\pythonw.exe" '"$INSTDIR\obd_dashboard.py"' "$INSTDIR\painel_obd.ico" 0
  CreateShortCut "$SMPROGRAMS\${APP}\Desinstalar.lnk" "$INSTDIR\Desinstalar.exe"

  WriteUninstaller "$INSTDIR\Desinstalar.exe"
  WriteRegStr HKCU "${UNKEY}" "DisplayName" "${APP}"
  WriteRegStr HKCU "${UNKEY}" "DisplayVersion" "${VER}"
  WriteRegStr HKCU "${UNKEY}" "UninstallString" '"$INSTDIR\Desinstalar.exe"'
  WriteRegStr HKCU "${UNKEY}" "DisplayIcon" "$INSTDIR\painel_obd.ico"
  WriteRegStr HKCU "${UNKEY}" "InstallLocation" "$INSTDIR"
  WriteRegDWORD HKCU "${UNKEY}" "NoModify" 1
  WriteRegDWORD HKCU "${UNKEY}" "NoRepair" 1
SectionEnd

Section "Uninstall"
  IfFileExists "$INSTDIR\parar.ps1" 0 sem_parar
    nsExec::Exec 'powershell -NoProfile -ExecutionPolicy Bypass -File "$INSTDIR\parar.ps1"'
    Pop $0
    Sleep 1500
  sem_parar:
  Delete "$DESKTOP\${APP}.lnk"
  Delete "$SMPROGRAMS\${APP}\${APP}.lnk"
  Delete "$SMPROGRAMS\${APP}\Desinstalar.lnk"
  RMDir "$SMPROGRAMS\${APP}"
  DeleteRegKey HKCU "${UNKEY}"
  RMDir /r "$INSTDIR"
SectionEnd
