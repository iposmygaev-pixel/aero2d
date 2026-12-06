; Установщик Aero2D для Windows (Inno Setup 6).
; Сборка: .\build\package-win.ps1 -Rid win-x64   (или: iscc /DAppVersion=0.6.0 /DRid=win-x64 build\installer\windows\aero2d.iss)
; Установка по умолчанию — для текущего пользователя, без прав администратора; в диалоге можно выбрать «для всех».

#ifndef AppVersion
  #define AppVersion "0.6.0"
#endif
#ifndef Rid
  #define Rid "win-x64"
#endif
#define SourceDir "..\..\..\artifacts\publish\" + Rid

[Setup]
AppId={{6E0D3C1B-7E0A-4F7B-9C2E-A2D0C0FD2D50}
AppName=Aero2D
AppVersion={#AppVersion}
AppVerName=Aero2D {#AppVersion}
AppPublisher=Aero2D
DefaultDirName={autopf}\Aero2D
DefaultGroupName=Aero2D
DisableProgramGroupPage=yes
PrivilegesRequired=lowest
PrivilegesRequiredOverridesAllowed=dialog
OutputDir=..\..\..\artifacts\installer
OutputBaseFilename=Aero2D-{#AppVersion}-{#Rid}-setup
SetupIconFile=..\..\..\src\Aero2D.App\Assets\aero2d.ico
UninstallDisplayIcon={app}\Aero2D.exe
Compression=lzma2/max
SolidCompression=yes
WizardStyle=modern
ChangesAssociations=yes
#if Rid == "win-arm64"
ArchitecturesAllowed=arm64
ArchitecturesInstallIn64BitMode=arm64
#else
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
#endif

[Languages]
Name: "ru"; MessagesFile: "compiler:Languages\Russian.isl"
Name: "en"; MessagesFile: "compiler:Default.isl"

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"; Flags: unchecked
Name: "assoc"; Description: "Открывать проекты *.a2d в Aero2D"; GroupDescription: "Связи файлов:"

[Files]
Source: "{#SourceDir}\*"; DestDir: "{app}"; Flags: ignoreversion recursesubdirs createallsubdirs

[Icons]
Name: "{group}\Aero2D"; Filename: "{app}\Aero2D.exe"
Name: "{group}\{cm:UninstallProgram,Aero2D}"; Filename: "{uninstallexe}"
Name: "{autodesktop}\Aero2D"; Filename: "{app}\Aero2D.exe"; Tasks: desktopicon

[Registry]
Root: HKA; Subkey: "Software\Classes\.a2d"; ValueType: string; ValueName: ""; ValueData: "Aero2D.Project"; Flags: uninsdeletevalue; Tasks: assoc
Root: HKA; Subkey: "Software\Classes\Aero2D.Project"; ValueType: string; ValueName: ""; ValueData: "Проект Aero2D"; Flags: uninsdeletekey; Tasks: assoc
Root: HKA; Subkey: "Software\Classes\Aero2D.Project\DefaultIcon"; ValueType: string; ValueName: ""; ValueData: "{app}\Aero2D.exe,0"; Tasks: assoc
Root: HKA; Subkey: "Software\Classes\Aero2D.Project\shell\open\command"; ValueType: string; ValueName: ""; ValueData: """{app}\Aero2D.exe"" ""%1"""; Tasks: assoc

[Run]
Filename: "{app}\Aero2D.exe"; Description: "{cm:LaunchProgram,Aero2D}"; Flags: nowait postinstall skipifsilent
