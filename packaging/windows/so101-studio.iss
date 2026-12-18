; Inno Setup script for the Windows installer. CI runs:
;   iscc /DAppVersion=0.1.0 /DSourceDir="dist\SO101 Studio" packaging\windows\so101-studio.iss
; Per-user install (no admin prompt). Needs Microsoft Edge WebView2, which Windows 10/11 ship with.
#ifndef AppVersion
  #define AppVersion "0.0.0"
#endif
#ifndef SourceDir
  #define SourceDir "..\..\dist\SO101 Studio"
#endif

[Setup]
AppId={{6E0B7C1E-5A3F-4C2B-9B1E-50101A57D10F}
AppName=SO101 Studio
AppVersion={#AppVersion}
AppPublisher=Armature AI Labs
AppPublisherURL=https://github.com/armature-ai-labs/SO101-Studio
DefaultDirName={localappdata}\Programs\SO101 Studio
DefaultGroupName=SO101 Studio
PrivilegesRequired=lowest
OutputDir=..\..\dist
OutputBaseFilename=SO101-Studio-{#AppVersion}-Windows-Setup
SetupIconFile=..\..\desktop\icons\icon.ico
UninstallDisplayIcon={app}\SO101 Studio.exe
Compression=lzma2/max
SolidCompression=yes
WizardStyle=modern
ArchitecturesInstallIn64BitMode=x64compatible
CloseApplications=yes

[Tasks]
Name: "desktopicon"; Description: "Create a desktop shortcut"; GroupDescription: "Shortcuts:"

[Files]
Source: "{#SourceDir}\*"; DestDir: "{app}"; Flags: recursesubdirs createallsubdirs ignoreversion

[Icons]
Name: "{group}\SO101 Studio"; Filename: "{app}\SO101 Studio.exe"
Name: "{group}\Uninstall SO101 Studio"; Filename: "{uninstallexe}"
Name: "{userdesktop}\SO101 Studio"; Filename: "{app}\SO101 Studio.exe"; Tasks: desktopicon

[Run]
Filename: "{app}\SO101 Studio.exe"; Description: "Open SO101 Studio"; Flags: nowait postinstall skipifsilent
