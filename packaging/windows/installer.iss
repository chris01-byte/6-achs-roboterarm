#ifndef MyAppVersion
  #define MyAppVersion "0.1.0"
#endif
#ifndef RepoRoot
  #define RepoRoot "..\.."
#endif

[Setup]
AppId={{6A5E1CB2-0E3D-44B4-96A8-62A9E3995109}
AppName=Roboterarm Bench
AppVersion={#MyAppVersion}
AppPublisher=6-Achs-Roboterarm Projekt
DefaultDirName={localappdata}\Programs\Roboterarm Bench
DefaultGroupName=Roboterarm Bench
DisableProgramGroupPage=yes
OutputDir={#RepoRoot}\release
OutputBaseFilename=Roboterarm-Bench-{#MyAppVersion}-Windows-x64-Setup
SetupIconFile={#RepoRoot}\packaging\roboterarm-bench.ico
Compression=lzma2
SolidCompression=yes
WizardStyle=modern
PrivilegesRequired=lowest
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
UninstallDisplayIcon={app}\RoboterarmBench.exe
CloseApplications=yes

[Languages]
Name: "german"; MessagesFile: "compiler:Languages\German.isl"

[Tasks]
Name: "desktopicon"; Description: "Desktop-Verknüpfung erstellen"; GroupDescription: "Zusätzliche Symbole:"; Flags: checkedonce

[Files]
Source: "{#RepoRoot}\dist\RoboterarmBench.exe"; DestDir: "{app}"; Flags: ignoreversion

[Icons]
Name: "{autoprograms}\Roboterarm Bench"; Filename: "{app}\RoboterarmBench.exe"; WorkingDir: "{app}"
Name: "{autodesktop}\Roboterarm Bench"; Filename: "{app}\RoboterarmBench.exe"; WorkingDir: "{app}"; Tasks: desktopicon

[Run]
Filename: "{app}\RoboterarmBench.exe"; Description: "Roboterarm Bench starten"; Flags: nowait postinstall skipifsilent
