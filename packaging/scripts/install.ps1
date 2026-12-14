<#
OVRMC AutoCal installer. Normally started through install.bat (double-click).

Installs the SteamVR driver (with the in-VR setup wizard) into <SteamVR>\drivers\00vrmotioncompensation and the
desktop programs into %LOCALAPPDATA%\Programs\OVRMC-AutoCal. Whatever was in the driver folder before, the options
of the original OpenVR-MotionCompensation and your own settings are copied to a backup folder first;
uninstall.bat puts the previous driver back.

Options (all optional):
  -SteamVRPath <dir>        SteamVR folder (the one containing "drivers"); default: detected
  -InstallDir <dir>         where the desktop programs go; default %LOCALAPPDATA%\Programs\OVRMC-AutoCal
  -ConfigDir <dir>          settings folder; default %LOCALAPPDATA%\OpenVR-MotionCompensation
  -LegacySettingsDir <dir>  options of the original OVRMC; default %APPDATA%\OVRMC
  -StartMenuDir <dir>       Start Menu "Programs" folder; default: the current user's
  -DesktopDir <dir>         Desktop folder; default: the current user's
  -Shortcuts ask|yes|no     create Start Menu and Desktop shortcuts (default ask)
  -Yes                      no questions: assume yes
  -SkipRunningCheck         do not check for a running SteamVR / OVRMC programs
For tests and unusual setups:
  -SourceDir <dir>          the unpacked distribution (default: the folder above this script)
  -OpenVRPathsFile <file>   openvrpaths.vrpath to read instead of %LOCALAPPDATA%\openvr\openvrpaths.vrpath
  -SteamDir <dir>           Steam folder to search instead of the one named in the registry
  -PretendRunning <names>   treat these programs as running (e.g. vrserver)
  -NoElevate                never offer to restart as administrator
#>
[CmdletBinding()]
param(
	[string]$SteamVRPath = '',
	[string]$InstallDir = '',
	[string]$ConfigDir = '',
	[string]$LegacySettingsDir = '',
	[string]$StartMenuDir = '',
	[string]$DesktopDir = '',
	[ValidateSet('ask', 'yes', 'no')][string]$Shortcuts = 'ask',
	[switch]$Yes,
	[switch]$SkipRunningCheck,
	[string]$SourceDir = '',
	[string]$OpenVRPathsFile = '',
	[string]$SteamDir = '',
	[string[]]$PretendRunning = @(),
	[switch]$NoElevate,
	[switch]$FromBatch
)

$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'common.ps1')

function Invoke-Install {
	Say ''
	Say '  OVRMC AutoCal - installer' 'Cyan'
	Say '  (motion compensation for SteamVR on motion rigs)'

	# ---- locations
	$source = Get-FullPath $(if ($SourceDir) { $SourceDir } else { Join-Path $PSScriptRoot '..' })
	$installDir = Get-FullPath $(if ($InstallDir) { $InstallDir } else { Join-Path $env:LOCALAPPDATA 'Programs\OVRMC-AutoCal' })
	$configDir = Get-FullPath $(if ($ConfigDir) { $ConfigDir } else { Join-Path $env:LOCALAPPDATA 'OpenVR-MotionCompensation' })
	$legacyDir = Get-FullPath $(if ($LegacySettingsDir) { $LegacySettingsDir } else { Join-Path $env:APPDATA 'OVRMC' })
	$startMenu = Get-FullPath $(if ($StartMenuDir) { $StartMenuDir } else { [Environment]::GetFolderPath('Programs') })
	$desktop = Get-FullPath $(if ($DesktopDir) { $DesktopDir } else { [Environment]::GetFolderPath('DesktopDirectory') })
	$assumeYes = [bool]$Yes

	$sourceDriver = Join-Path $source ('driver\' + $script:DriverFolderName)
	$sourceApp = Join-Path $source 'app'
	foreach ($needed in (Join-Path $sourceDriver 'driver.vrdrivermanifest'),
	                    (Join-Path $sourceDriver 'bin\win64\driver_00vrmotioncompensation.dll'),
	                    (Join-Path $sourceApp 'ovrmc-panel.exe'),
	                    (Join-Path $source 'uninstall.bat'),
	                    (Join-Path $source 'scripts\uninstall.ps1')) {
		if (-not (Test-File $needed)) {
			Fail ("This download is incomplete: $needed is missing. Unpack the whole zip file first, then run install.bat from the unpacked folder.")
		}
	}
	$version = 'unknown'
	$versionFile = Join-Path $source 'VERSION.txt'
	if (Test-File $versionFile) {
		$first = @([System.IO.File]::ReadAllLines($versionFile))[0]
		if ($first -match '(\d+(\.\d+)+\S*)') { $version = $Matches[1] }
	}
	Write-Log ("installer version $version, source $source")
	Write-Log ("parameters: InstallDir=$installDir ConfigDir=$configDir LegacySettingsDir=$legacyDir StartMenuDir=$startMenu DesktopDir=$desktop Shortcuts=$Shortcuts Yes=$assumeYes")

	# ---- nothing may be running
	if (-not $SkipRunningCheck) { Assert-NothingRunning $PretendRunning 'install' }

	# ---- SteamVR
	Say-Step 'Looking for SteamVR'
	$steamVR = ''
	if ($SteamVRPath) {
		$steamVR = Get-FullPath $SteamVRPath
		if (-not (Test-SteamVRDir $steamVR)) { Fail ("'$steamVR' is not a SteamVR folder (it has no 'drivers' folder).") }
	} else {
		$steamVR = Find-SteamVR $OpenVRPathsFile $SteamDir
		if (-not $steamVR) {
			if ($assumeYes) {
				Fail 'SteamVR was not found. Install SteamVR through Steam and start it once, or pass -SteamVRPath "<folder>". Nothing was changed.'
			}
			Say 'SteamVR was not found automatically.' 'Yellow'
			Say 'Please type or paste the SteamVR folder, for example'
			Say '  C:\Program Files (x86)\Steam\steamapps\common\SteamVR'
			while (-not $steamVR) {
				$typed = ''
				try { $typed = Read-Host 'SteamVR folder (empty = cancel)' } catch { $typed = '' }
				if ($null -eq $typed) { $typed = '' }
				$typed = $typed.Trim().Trim('"')
				if (-not $typed) { Fail 'Cancelled: no SteamVR folder given. Nothing was changed.' }
				if (Test-SteamVRDir $typed) { $steamVR = Get-FullPath $typed }
				elseif ((Split-Path -Leaf $typed) -ieq 'drivers' -and (Test-Dir $typed)) { $steamVR = Get-FullPath (Split-Path -Parent $typed) }
				else { Say "  '$typed' has no 'drivers' folder - that is not the SteamVR folder." 'Yellow' }
			}
		}
	}
	$driversDir = Join-Path $steamVR 'drivers'
	$driverDir = Join-Path $driversDir $script:DriverFolderName
	Say ("SteamVR: $steamVR")

	# ---- may we write there?
	if (-not (Test-DirWritable $driversDir)) {
		Say ''
		Say "The SteamVR folder is in a protected location ($driversDir)." 'Yellow'
		Say 'Copying the driver there needs administrator rights.'
		if ($NoElevate -or $assumeYes -or (Test-IsAdministrator)) {
			Fail 'No permission to write into the SteamVR drivers folder. Right-click install.bat and choose "Run as administrator" (or use -SteamVRPath for another SteamVR folder). Nothing was changed.'
		}
		if (-not (Ask-YesNo 'Restart the installer as administrator now?' $true $false)) {
			Fail 'Cancelled. Nothing was changed.'
		}
		# Every location is passed explicitly: the administrator may be a different account.
		$arguments = @('-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', ('"' + $PSCommandPath + '"'),
			'-SteamVRPath', ('"' + $steamVR + '"'), '-InstallDir', ('"' + $installDir + '"'),
			'-ConfigDir', ('"' + $configDir + '"'), '-LegacySettingsDir', ('"' + $legacyDir + '"'),
			'-StartMenuDir', ('"' + $startMenu + '"'), '-DesktopDir', ('"' + $desktop + '"'),
			'-SourceDir', ('"' + $source + '"'), '-Shortcuts', $Shortcuts, '-NoElevate', '-FromBatch')
		if ($SkipRunningCheck) { $arguments += '-SkipRunningCheck' }
		Say 'Continuing in a new administrator window...'
		$process = Start-Process -FilePath 'powershell.exe' -ArgumentList $arguments -Verb RunAs -PassThru -Wait
		return [int]$process.ExitCode
	}

	# ---- shortcuts wanted?
	$wantStartMenu = $false
	$wantDesktop = $false
	if ($Shortcuts -eq 'yes') { $wantStartMenu = $true; $wantDesktop = $true }
	elseif ($Shortcuts -eq 'ask') {
		Say ''
		$wantStartMenu = Ask-YesNo "Create a Start Menu shortcut 'OVRMC Desktop App'?" $true $assumeYes
		$wantDesktop = Ask-YesNo "Create a Desktop shortcut 'OVRMC Desktop App'?" $true $assumeYes
	}

	# ---- from here on things are written
	New-Dir $installDir
	Set-LogFile (Join-Path $installDir 'install.log')
	New-Dir $configDir

	# ---- backup
	Say-Step 'Saving what is there now'
	$previous = Get-DriverInfo $driverDir
	$previousInstall = Read-JsonFile (Join-Path $configDir 'install.json')
	$backupRoot = Join-Path $configDir 'backup'
	$stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
	$backupDir = Join-Path $backupRoot $stamp
	$n = 2
	while (Test-Path -LiteralPath $backupDir) { $backupDir = Join-Path $backupRoot ($stamp + '-' + $n); $n++ }
	New-Dir $backupDir

	$items = @()
	$copies = @()   # @{ source; copy } pairs to verify
	if ($previous.present) {
		$target = Join-Path $backupDir ('driver\' + $script:DriverFolderName)
		Copy-Tree $driverDir $target
		$listing = Get-TreeListing $driverDir
		$items += [ordered]@{ what = 'driver'; source = $driverDir; copy = ('driver\' + $script:DriverFolderName); files = $listing.Count; bytes = (Get-TreeBytes $listing) }
		$copies += @{ source = $driverDir; copy = $target }
		Say ("Existing driver folder: " + (Get-KindText $previous.kind) + " - saved ($($listing.Count) files).")
	} else {
		Say 'No motion compensation driver is installed yet.'
	}
	if (Test-Dir $legacyDir) {
		$target = Join-Path $backupDir 'legacy-settings'
		Copy-Tree $legacyDir $target
		$listing = Get-TreeListing $legacyDir
		$items += [ordered]@{ what = 'legacy-settings'; source = $legacyDir; copy = 'legacy-settings'; files = $listing.Count; bytes = (Get-TreeBytes $listing) }
		$copies += @{ source = $legacyDir; copy = $target }
		Say ("Options of the original OVRMC ($legacyDir) - saved ($($listing.Count) files).")
	}
	foreach ($name in 'OpenVR-MotionCompensation.ini', 'ScreenCorrection.ini') {
		$file = Join-Path $configDir $name
		if (Test-File $file) {
			New-Dir (Join-Path $backupDir 'config')
			$target = Join-Path $backupDir ('config\' + $name)
			[System.IO.File]::Copy($file, $target, $true)
			$length = (New-Object System.IO.FileInfo($file)).Length
			$items += [ordered]@{ what = 'config'; source = $file; copy = ('config\' + $name); files = 1; bytes = $length }
			if ((New-Object System.IO.FileInfo($target)).Length -ne $length) { Fail "Backup of $file is incomplete. Nothing was changed." }
			Say ("Your settings file $name - saved.")
		}
	}
	foreach ($pair in $copies) {
		$problems = Compare-Tree $pair.source $pair.copy
		if ($problems.Count -gt 0) {
			foreach ($p in $problems) { Write-Log ('backup problem: ' + $p) }
			Fail ("The backup of $($pair.source) is not complete ($($problems[0])). Nothing was changed. Backup folder: $backupDir")
		}
	}
	Write-JsonFile (Join-Path $backupDir 'backup.json') ([ordered]@{
		product = $script:ProductName
		createdBy = "installer $version"
		created = (Get-Date -Format 's')
		steamVRPath = $steamVR
		driverDir = $driverDir
		previousDriver = $previous
		items = @($items)
		previousInstall = $previousInstall
	})
	Say ("Backup verified: $backupDir")

	# ---- driver
	Say-Step 'Installing the SteamVR driver'
	try {
		if ($previous.present) { Remove-Tree $driverDir }
		Copy-Tree $sourceDriver $driverDir
		$problems = Compare-Tree $sourceDriver $driverDir
		if ($problems.Count -gt 0) { throw ('copy incomplete: ' + $problems[0]) }
		Write-JsonFile (Join-Path $driverDir $script:MarkerFileName) ([ordered]@{
			product = $script:ProductName
			version = $version
			installedAt = (Get-Date -Format 's')
		})
	} catch {
		$reason = $_.Exception.Message
		Write-Log ('driver installation failed: ' + $reason)
		$restored = $false
		if ($previous.present) {
			try {
				if (Test-Dir $driverDir) { Remove-Tree $driverDir }
				Copy-Tree (Join-Path $backupDir ('driver\' + $script:DriverFolderName)) $driverDir
				$restored = $true
			} catch { Write-Log ('putting the previous driver back failed: ' + $_.Exception.Message) }
		} else {
			try { if (Test-Dir $driverDir) { Remove-Tree $driverDir } } catch { }
			$restored = $true
		}
		$state = if ($restored) { 'The previous state was put back.' } else { "The previous driver could NOT be put back automatically; a copy is in $backupDir\driver." }
		Fail ("Copying the driver to $driverDir failed ($reason). $state If SteamVR is still running, close it and try again.")
	}
	Say ("Driver: $driverDir")

	# ---- desktop programs
	Say-Step 'Installing the desktop programs'
	Copy-Tree $sourceApp $installDir
	# Files of earlier versions that are no longer shipped: the game key list (not distributed since RC6).
	foreach ($stale in @('facetracknoir supported games.csv')) {
		$stalePath = Join-Path $installDir $stale
		if (Test-File $stalePath) { try { [System.IO.File]::Delete($stalePath) } catch { } }
	}
	New-Dir (Join-Path $installDir 'scripts')
	$extra = @('uninstall.bat', 'scripts\uninstall.ps1', 'scripts\common.ps1', 'VERSION.txt', 'LICENSE', 'README.txt')
	foreach ($name in $extra) {
		$from = Join-Path $source $name
		if (Test-File $from) { [System.IO.File]::Copy($from, (Join-Path $installDir $name), $true) }
	}
	$appFiles = @((Get-TreeListing $sourceApp).Keys) + @($extra | Where-Object { Test-File (Join-Path $installDir $_) })
	foreach ($key in (Get-TreeListing $sourceApp).Keys) {
		if (-not (Test-File (Join-Path $installDir $key))) { Fail "Copying the programs to $installDir failed ($key is missing)." }
	}
	Say ("Programs: $installDir")

	# ---- shortcuts
	$created = @()
	$panelExe = Join-Path $installDir 'ovrmc-panel.exe'
	$screenExe = Join-Path $installDir 'ovrmc-screen.exe'
	$menuFolder = Join-Path $startMenu $script:StartMenuFolder
	try {
		if ($wantStartMenu) {
			$link = Join-Path $menuFolder $script:PanelShortcut
			New-Shortcut $link $panelExe $installDir ($panelExe + ',0') 'OVRMC Desktop App - motion compensation control panel'
			$created += $link
			if (Test-File $screenExe) {
				$link = Join-Path $menuFolder $script:ScreenShortcut
				New-Shortcut $link $screenExe $installDir ($screenExe + ',0') 'OVRMC Screen Correction - for motion rigs with static monitors'
				$created += $link
			}
			$link = Join-Path $menuFolder $script:UninstallShortcut
			New-Shortcut $link (Join-Path $installDir 'uninstall.bat') $installDir '' 'Remove OVRMC AutoCal and put the previous driver back'
			$created += $link
		}
		if ($wantDesktop) {
			$link = Join-Path $desktop $script:PanelShortcut
			New-Shortcut $link $panelExe $installDir ($panelExe + ',0') 'OVRMC Desktop App - motion compensation control panel'
			$created += $link
		}
	} catch {
		Say ('Shortcuts could not be created: ' + $_.Exception.Message) 'Yellow'
	}
	# Shortcuts of an earlier installation that still exist stay recorded, so that uninstall removes them.
	foreach ($old in @(Get-Prop $previousInstall 'shortcuts' @())) {
		if ($old -and (Test-File ([string]$old)) -and ($created -notcontains [string]$old)) { $created += [string]$old }
	}

	# ---- record
	Write-JsonFile (Join-Path $configDir 'install.json') ([ordered]@{
		product = $script:ProductName
		version = $version
		installedAt = (Get-Date -Format 's')
		steamVRPath = $steamVR
		driverDir = $driverDir
		installDir = $installDir
		configDir = $configDir
		legacySettingsDir = $legacyDir
		backupDir = $backupDir
		previousDriverKind = $previous.kind
		startMenuFolder = $(if ($wantStartMenu) { $menuFolder } else { [string](Get-Prop $previousInstall 'startMenuFolder' '') })
		shortcuts = @($created)
		appFiles = @($appFiles)
	})

	# ---- summary
	Say ''
	Say '----------------------------------------------------------------------' 'Green'
	Say ("  OVRMC AutoCal $version is installed.") 'Green'
	Say '----------------------------------------------------------------------' 'Green'
	Say ("  SteamVR driver : $driverDir")
	Say ("  Programs       : $installDir")
	Say ("  Settings       : $configDir   (your existing settings were not changed)")
	Say ("  Backup         : $backupDir")
	if ($created.Count -gt 0) {
		Say '  Shortcuts      :'
		foreach ($link in $created) { Say ("      $link") }
	} else {
		Say ("  Shortcuts      : none (start $panelExe)")
	}
	Say ''
	Say 'What next:'
	Say '  1. Start SteamVR. The setup wizard opens by itself on the first run.'
	Say '  2. Afterwards use the "Motion Compensation" tab in the SteamVR dashboard,'
	Say '     or the "OVRMC Desktop App" on the desktop.'
	Say ''
	Say 'To go back to what you had before: run uninstall.bat (in this folder, in the'
	Say ("programs folder, or 'Uninstall OVRMC AutoCal' in the Start Menu). It puts the")
	Say 'previous driver back from the backup above.'
	if ($previous.kind -eq 'original-or-unknown' -or (Test-Dir $legacyDir)) {
		Say ''
		Say 'Note: the original OpenVR-MotionCompensation was found on this computer.' 'Yellow'
		Say '  Its dashboard overlay app may still start together with SteamVR. It cannot talk'
		Say '  to the new driver and can simply be left closed; to stop it from starting, switch'
		Say '  it off in SteamVR: Settings > Startup / Shutdown > Choose Startup Overlay Apps.'
		Say ("  Its options ($legacyDir) were left untouched.")
	}
	Say ''
	Say ("Documentation: " + $script:ProjectUrl)
	return 0
}

$exitCode = 1
try {
	$exitCode = Invoke-Install
} catch {
	Write-Host ''
	Say ('INSTALLATION FAILED: ' + (Get-FailText $_)) 'Red'
	Write-Log ($_.ScriptStackTrace)
	$exitCode = 1
}
Wait-IfDoubleClicked ([bool]$FromBatch) ([bool]$Yes)
exit $exitCode
