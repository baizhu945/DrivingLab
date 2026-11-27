Unicode true
RequestExecutionLevel user
Name "Driving Lab"
OutFile "${SETUP_OUT}"
InstallDir "$LOCALAPPDATA\Programs\Driving Lab"
BrandingText "Driving Lab"
Icon "${APP_ICON}"
UninstallIcon "${APP_ICON}"
SetCompressor /SOLID lzma
VIProductVersion "${VERSION}.0"
VIAddVersionKey "ProductName" "Driving Lab"
VIAddVersionKey "ProductVersion" "${VERSION}"
VIAddVersionKey "FileDescription" "Driving Lab Setup"
VIAddVersionKey "FileVersion" "${VERSION}"
VIAddVersionKey "LegalCopyright" "Driving Lab contributors"

!include "MUI2.nsh"
!include "x64.nsh"
!include "WinVer.nsh"

!define UNINSTALL_KEY "Software\Microsoft\Windows\CurrentVersion\Uninstall\DrivingLab"
!define MUI_ICON "${APP_ICON}"
!define MUI_UNICON "${APP_ICON}"
!insertmacro MUI_PAGE_WELCOME
!insertmacro MUI_PAGE_INSTFILES
!define MUI_FINISHPAGE_RUN "$INSTDIR\DrivingLab.exe"
!define MUI_FINISHPAGE_RUN_NOTCHECKED
!insertmacro MUI_PAGE_FINISH
!insertmacro MUI_UNPAGE_CONFIRM
!insertmacro MUI_UNPAGE_INSTFILES
!insertmacro MUI_LANGUAGE "English"
!insertmacro MUI_LANGUAGE "SimpChinese"

LangString PlatformError ${LANG_ENGLISH} "Driving Lab requires 64-bit Windows 10 or later."
LangString PlatformError ${LANG_SIMPCHINESE} "Driving Lab 需要 64 位 Windows 10 或更高版本。"
LangString BusyError ${LANG_ENGLISH} "Close Driving Lab and any other running Driving Lab installer, then try again."
LangString BusyError ${LANG_SIMPCHINESE} "请关闭 Driving Lab 和其他正在运行的 Driving Lab 安装程序后重试。"

Var SetupMutex

!macro EnterMaintenance
    SetShellVarContext current
    SetRegView 64
    System::Call 'kernel32::CreateMutexW(p 0, i 0, w "Local\DrivingLab.Setup") p .r0 ?e'
    Pop $1
    StrCpy $SetupMutex $0
    StrCmp $0 0 busy
    StrCmp $1 183 busy
    System::Call 'kernel32::OpenMutexW(i 0x00100000, i 0, w "Local\DrivingLab.Running") p .r0'
    StrCmp $0 0 ready
    busy:
        MessageBox MB_OK|MB_ICONEXCLAMATION "$(BusyError)" /SD IDOK
        SetErrorLevel 2
        Abort
    ready:
!macroend

Function .onInit
    ${IfNot} ${RunningX64}
    ${OrIfNot} ${AtLeastWin10}
        MessageBox MB_OK|MB_ICONSTOP "$(PlatformError)" /SD IDOK
        SetErrorLevel 3
        Abort
    ${EndIf}
    !insertmacro EnterMaintenance
FunctionEnd

Function un.onInit
    !insertmacro EnterMaintenance
FunctionEnd

Section "Driving Lab"
    !include "${COPY_FILES}"
    SetOutPath "$INSTDIR"
    WriteUninstaller "$INSTDIR\Uninstall.exe"
    CreateShortcut "$SMPROGRAMS\Driving Lab.lnk" "$INSTDIR\DrivingLab.exe" "" "$INSTDIR\DrivingLab.exe"
    CreateShortcut "$DESKTOP\Driving Lab.lnk" "$INSTDIR\DrivingLab.exe" "" "$INSTDIR\DrivingLab.exe"
    WriteRegStr HKCU "${UNINSTALL_KEY}" "DisplayName" "Driving Lab"
    WriteRegStr HKCU "${UNINSTALL_KEY}" "DisplayVersion" "${VERSION}"
    WriteRegStr HKCU "${UNINSTALL_KEY}" "DisplayIcon" "$INSTDIR\DrivingLab.exe"
    WriteRegStr HKCU "${UNINSTALL_KEY}" "InstallLocation" "$INSTDIR"
    WriteRegStr HKCU "${UNINSTALL_KEY}" "UninstallString" '$\"$INSTDIR\Uninstall.exe$\"'
    WriteRegStr HKCU "${UNINSTALL_KEY}" "QuietUninstallString" '$\"$INSTDIR\Uninstall.exe$\" /S'
    WriteRegDWORD HKCU "${UNINSTALL_KEY}" "NoModify" 1
    WriteRegDWORD HKCU "${UNINSTALL_KEY}" "NoRepair" 1
    WriteRegDWORD HKCU "${UNINSTALL_KEY}" "EstimatedSize" ${SIZE_KIB}
    System::Call 'kernel32::CloseHandle(p $SetupMutex)'
SectionEnd

Section "Uninstall"
    Delete "$SMPROGRAMS\Driving Lab.lnk"
    Delete "$DESKTOP\Driving Lab.lnk"
    DeleteRegKey HKCU "${UNINSTALL_KEY}"
    !include "${REMOVE_FILES}"
    Delete "$INSTDIR\Uninstall.exe"
    RMDir "$INSTDIR"
SectionEnd
