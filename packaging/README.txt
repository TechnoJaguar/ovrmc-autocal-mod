OVRMC AutoCal
=============

Motion compensation for SteamVR on motion rigs: keeps the VR view steady while the
seat moves. A rewritten OpenVR-MotionCompensation with a setup wizard that runs inside
VR, a dashboard tab, a desktop control panel and a screen-correction program for rigs
with static monitors.

Requirements: Windows 10/11 (64-bit), SteamVR.


INSTALL
-------
1. Unpack the whole zip file to any folder.
2. Close SteamVR.
3. Double-click  install.bat

The installer finds SteamVR, saves what is there now (see BACKUP), copies the driver
into SteamVR and the programs to
    %LOCALAPPDATA%\Programs\OVRMC-AutoCal
and asks whether you want Start Menu and Desktop shortcuts ("OVRMC Desktop App").

Then start SteamVR. The setup wizard opens by itself on the first run. Afterwards use
the "Motion Compensation" tab in the SteamVR dashboard or the OVRMC Desktop App.

If Windows shows a "Windows protected your PC" notice for the downloaded file, choose
"More info" > "Run anyway". If Steam is installed in a protected folder, the installer
offers to restart itself as administrator.


BACKUP
------
Before anything is replaced, the installer copies to
    %LOCALAPPDATA%\OpenVR-MotionCompensation\backup\<date-time>\
  - the existing driver folder  <SteamVR>\drivers\00vrmotioncompensation
    (for example the original OpenVR-MotionCompensation),
  - the options of the original OVRMC  (%APPDATA%\OVRMC),
  - your own OVRMC AutoCal settings files, if you had any.
Existing settings are never overwritten. Backups are never deleted automatically.


UNINSTALL / GO BACK
-------------------
Close SteamVR and double-click  uninstall.bat  (here, in the programs folder, or
"Uninstall OVRMC AutoCal" in the Start Menu). It removes the driver, puts the driver
you had before back from the backup, and removes the programs and shortcuts. Your
settings are kept unless you choose otherwise.

    uninstall.bat -List              show the backups
    uninstall.bat -Backup <name>     put a specific backup back

Both scripts explain their options at the top of scripts\install.ps1 and
scripts\uninstall.ps1. The log of the installation is install.log in the programs
folder.


WHAT IS IN THIS FOLDER
----------------------
install.bat, uninstall.bat   start here
scripts\                     the installer itself (PowerShell, readable text)
driver\                      the SteamVR driver with the setup wizard
app\                         OVRMC Desktop App (ovrmc-panel.exe), Screen Correction
                             (ovrmc-screen.exe), command line tool (ovrmc-ctl.exe)
LICENSE, THIRD-PARTY.md      licences
VERSION.txt                  version of this package


DOCUMENTATION AND SOURCE
------------------------
https://github.com/TechnoJaguar/ovrmc-autocal-mod
