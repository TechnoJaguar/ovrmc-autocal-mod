<#
OVRMC AutoCal uninstaller. Normally started through uninstall.bat.

Removes the OVRMC AutoCal driver from SteamVR, puts back the driver that was there before the first installation
(from the backup made by the installer), removes the desktop programs and the shortcuts. Your settings and the
backups are kept unless you say otherwise. Safe to run more than once.

Options (all optional; by default everything is read from <ConfigDir>\install.json):
  -SteamVRPath <dir>        SteamVR folder (the one containing "drivers")
  -InstallDir <dir>         folder of the desktop programs
  -ConfigDir <dir>          settings folder; default %LOCALAPPDATA%\OpenVR-MotionCompensation
  -LegacySettingsDir <dir>  options of the original OVRMC; default %APPDATA%\OVRMC
  -StartMenuDir <dir>       Start Menu "Programs" folder to clean in addition to the recorded shortcuts
  -DesktopDir <dir>         Desktop folder to clean in addition to the recorded shortcuts
  -List                     show the available backups and stop
  -Backup <dir>             restore the driver from this backup (a folder, or a name shown by -List)
  -NoRestore                only remove our driver, do not put a previous one back
  -RestoreLegacySettings ask|yes|no   put the saved options of the original OVRMC back when they differ (default ask;
                            a missing options folder is always restored unless 'no')
  -RemoveSettings ask|yes|no          delete our own settings and calibration (default ask, which defaults to keep)
  -PurgeAll                 delete the whole settings folder including all backups
  -Yes                      no questions: keep settings, do not overwrite existing legacy options
  -SkipRunningCheck         do not check for a running SteamVR / OVRMC programs
For tests and unusual setups:
  -OpenVRPathsFile <file>, -SteamDir <dir>, -PretendRunning <names>   as for install.ps1
#>
[CmdletBinding()]
param(
	[string]$SteamVRPath = '',
	[string]$InstallDir = '',
	[string]$ConfigDir = '',
	[string]$LegacySettingsDir = '',
	[string]$StartMenuDir = '',
	[string]$DesktopDir = '',
	[switch]$List,
	[string]$Backup = '',
	[switch]$NoRestore,
	[ValidateSet('ask', 'yes', 'no')][string]$RestoreLegacySettings = 'ask',
	[ValidateSet('ask', 'yes', 'no')][string]$RemoveSettings = 'ask',
	[switch]$PurgeAll,
	[switch]$Yes,
	[switch]$SkipRunningCheck,
	[string]$OpenVRPathsFile = '',
	[string]$SteamDir = '',
	[string[]]$PretendRunning = @(),
	[switch]$FromBatch
)

$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'common.ps1')

function Get-BackupSummary([string]$dir) {
	$manifest = Read-JsonFile (Join-Path $dir 'backup.json')
	$kind = [string](Get-Prop (Get-Prop $manifest 'previousDriver') 'kind' 'none')
	$hasDriver = Test-Dir (Join-Path $dir ('driver\' + $script:DriverFolderName))
	$parts = @()
	if ($hasDriver) { $parts += 'driver: ' + (Get-KindText $kind) } else { $parts += 'no previous driver' }
	if (Test-Dir (Join-Path $dir 'legacy-settings')) { $parts += 'original OVRMC options' }
	if (Test-Dir (Join-Path $dir 'config')) { $parts += 'settings files' }
	return ($parts -join '; ')
}

# Deletes $file and then the (empty) folder $dir after the batch file that started us has ended.
function Start-DeferredRemoval([string]$file, [string]$dir) {
	$waitFor = 0
	try {
		$me = Get-CimInstance Win32_Process -Filter ("ProcessId=" + $PID) -ErrorAction Stop
		$parent = Get-CimInstance Win32_Process -Filter ("ProcessId=" + $me.ParentProcessId) -ErrorAction Stop
		if ($parent -and $parent.Name -ieq 'cmd.exe') { $waitFor = [int]$parent.ProcessId }
	} catch { }
	$f = $file.Replace("'", "''")
	$d = $dir.Replace("'", "''")
	$code = @"
if ($waitFor -gt 0) { try { Wait-Process -Id $waitFor -Timeout 900 -ErrorAction SilentlyContinue } catch { } } else { Start-Sleep -Seconds 2 }
for (`$i = 0; `$i -lt 40; `$i++) {
	try { [System.IO.File]::Delete('$f') } catch { }
	try { [System.IO.Directory]::Delete('$d', `$false) } catch { }
	if (-not [System.IO.Directory]::Exists('$d')) { break }
	Start-Sleep -Milliseconds 500
}
"@
	$encoded = [System.Convert]::ToBase64String([System.Text.Encoding]::Unicode.GetBytes($code))
	try {
		Start-Process -FilePath 'powershell.exe' -WindowStyle Hidden -WorkingDirectory $env:TEMP `
			-ArgumentList @('-NoProfile', '-ExecutionPolicy', 'Bypass', '-EncodedCommand', $encoded) | Out-Null
		Write-Log ("deferred removal of $file and $dir started")
	} catch {
		Say ("Could not schedule the removal of $dir - delete that folder yourself.") 'Yellow'
	}
}

function Invoke-Uninstall {
	$assumeYes = [bool]$Yes
	$configDir = Get-FullPath $(if ($ConfigDir) { $ConfigDir } else { Join-Path $env:LOCALAPPDATA 'OpenVR-MotionCompensation' })
	$backupRoot = Join-Path $configDir 'backup'
	$record = Read-JsonFile (Join-Path $configDir 'install.json')

	# ---- -List
	if ($List) {
		Say ("Backups in $backupRoot :")
		$any = $false
		if (Test-Dir $backupRoot) {
			foreach ($dir in ([System.IO.Directory]::GetDirectories($backupRoot) | Sort-Object)) {
				$any = $true
				$mark = if ($record -and ((Get-FullPath ([string](Get-Prop $record 'backupDir' ''))) -ieq (Get-FullPath $dir))) { '  <- made by the current installation' } else { '' }
				Say ('  ' + (Split-Path -Leaf $dir) + '   ' + (Get-BackupSummary $dir) + $mark)
			}
		}
		if (-not $any) { Say '  (none)' }
		Say ''
		Say 'Restore a specific one with:  uninstall.bat -Backup <name>'
		return 0
	}

	Say ''
	Say '  OVRMC AutoCal - uninstall' 'Cyan'

	if (-not $SkipRunningCheck) { Assert-NothingRunning $PretendRunning 'uninstall' }

	# Do not sit inside a folder that is about to be removed.
	try { Set-Location -LiteralPath $env:TEMP } catch { }

	# ---- locations: parameter, then install.json, then default / detection
	$installDir = Get-FullPath $(if ($InstallDir) { $InstallDir } else { [string](Get-Prop $record 'installDir' (Join-Path $env:LOCALAPPDATA 'Programs\OVRMC-AutoCal')) })
	$legacyDir = Get-FullPath $(if ($LegacySettingsDir) { $LegacySettingsDir } else { [string](Get-Prop $record 'legacySettingsDir' (Join-Path $env:APPDATA 'OVRMC')) })
	$driverDir = ''
	if ($SteamVRPath) { $driverDir = Join-Path (Get-FullPath $SteamVRPath) ('drivers\' + $script:DriverFolderName) }
	elseif (Get-Prop $record 'driverDir') { $driverDir = Get-FullPath ([string]$record.driverDir) }
	else {
		$steamVR = Find-SteamVR $OpenVRPathsFile $SteamDir
		if ($steamVR) { $driverDir = Join-Path $steamVR ('drivers\' + $script:DriverFolderName) }
	}
	Write-Log ("uninstall: ConfigDir=$configDir InstallDir=$installDir driverDir=$driverDir LegacySettingsDir=$legacyDir record=" + [bool]$record)

	if (-not $record) {
		Say ''
		Say 'No installation record (install.json) was found - OVRMC AutoCal does not seem to be' 'Yellow'
		Say 'installed for this user, or it was removed already. Checking for leftovers only.' 'Yellow'
	}
	$did = New-Object System.Collections.Generic.List[string]

	# ---- which backup?
	$restoreFrom = ''
	$chosenExplicitly = $false
	if ($Backup) {
		$candidate = $Backup
		if (-not (Test-Dir $candidate)) { $candidate = Join-Path $backupRoot $Backup }
		if (-not (Test-Dir $candidate)) { Fail "Backup '$Backup' was not found. Use -List to see the available backups. Nothing was changed." }
		$restoreFrom = Get-FullPath $candidate
		$chosenExplicitly = $true
	} elseif (-not $NoRestore) {
		# The backup made by the current installation. If that one holds an earlier OVRMC AutoCal (an update was
		# installed over it), follow the chain back to what was there before the first installation.
		$current = [string](Get-Prop $record 'backupDir' '')
		$guard = 0
		while ($current -and (Test-Dir $current) -and $guard -lt 100) {
			$guard++
			$manifest = Read-JsonFile (Join-Path $current 'backup.json')
			$kind = [string](Get-Prop (Get-Prop $manifest 'previousDriver') 'kind' 'none')
			if ($kind -ne 'ovrmc-autocal') { $restoreFrom = Get-FullPath $current; break }
			$current = [string](Get-Prop (Get-Prop $manifest 'previousInstall') 'backupDir' '')
		}
	}
	if (Test-Dir $configDir) { Set-LogFile (Join-Path $configDir 'uninstall.log') }
	if ($restoreFrom) { Write-Log ("backup to restore from: $restoreFrom") }

	# ---- driver
	Say-Step 'SteamVR driver'
	$backupDriver = if ($restoreFrom) { Join-Path $restoreFrom ('driver\' + $script:DriverFolderName) } else { '' }
	$info = Get-DriverInfo $driverDir
	$removeOurs = ($info.present -and $info.kind -eq 'ovrmc-autocal')
	$mayRestore = $false
	if (-not $driverDir) {
		Say 'SteamVR was not found - no driver folder to clean up.'
	} elseif ($removeOurs) {
		$driversDir = Split-Path -Parent $driverDir
		if (-not (Test-DirWritable $driversDir)) {
			Fail "No permission to change $driversDir. Right-click uninstall.bat and choose 'Run as administrator'. Nothing was changed."
		}
		Remove-Tree $driverDir
		Say ("Removed the OVRMC AutoCal driver: $driverDir")
		$did.Add('removed the OVRMC AutoCal driver')
		$mayRestore = $true
	} elseif ($info.present) {
		if ($chosenExplicitly) {
			Say ("The driver folder $driverDir is not an OVRMC AutoCal installation - it is left alone") 'Yellow'
			Say '(remove it yourself first if the chosen backup should replace it).' 'Yellow'
		} else {
			Say ("The driver folder is not an OVRMC AutoCal installation - left alone: $driverDir")
		}
	} else {
		Say 'No motion compensation driver folder is present.'
		$mayRestore = [bool]$record -or $chosenExplicitly
	}
	if ($mayRestore -and $backupDriver -and (Test-Dir $backupDriver) -and (Test-Dir (Split-Path -Parent $driverDir))) {
		Copy-Tree $backupDriver $driverDir
		$problems = Compare-Tree $backupDriver $driverDir
		if ($problems.Count -gt 0) {
			Fail ("Putting the previous driver back failed ($($problems[0])). A complete copy is in $backupDriver - copy that folder to $driverDir by hand.")
		}
		$manifest = Read-JsonFile (Join-Path $restoreFrom 'backup.json')
		$kind = [string](Get-Prop (Get-Prop $manifest 'previousDriver') 'kind' 'original-or-unknown')
		Say ("Put back the previous driver (" + (Get-KindText $kind) + ") from $restoreFrom")
		$did.Add('restored the previous driver from ' + $restoreFrom)
	} elseif ($mayRestore -and $removeOurs) {
		if ($NoRestore) { Say 'No previous driver put back (-NoRestore).' }
		else { Say 'There was no other driver before OVRMC AutoCal - nothing to put back.' }
	}

	# ---- options of the original OVRMC
	$backupLegacy = if ($restoreFrom) { Join-Path $restoreFrom 'legacy-settings' } else { '' }
	if ($backupLegacy -and (Test-Dir $backupLegacy) -and $RestoreLegacySettings -ne 'no' -and ($record -or $chosenExplicitly)) {
		Say-Step 'Options of the original OVRMC'
		if (-not (Test-Dir $legacyDir)) {
			Copy-Tree $backupLegacy $legacyDir
			Say ("Restored (the folder was missing): $legacyDir")
			$did.Add('restored the original OVRMC options')
		} else {
			$differences = Compare-Tree $backupLegacy $legacyDir
			$same = ($differences.Count -eq 0)
			if ($same) {
				foreach ($key in (Get-TreeListing $backupLegacy).Keys) {
					$a = [System.IO.File]::ReadAllBytes((Join-Path $backupLegacy $key))
					$b = [System.IO.File]::ReadAllBytes((Join-Path $legacyDir $key))
					if ([System.Convert]::ToBase64String($a) -ne [System.Convert]::ToBase64String($b)) { $same = $false; break }
				}
			}
			if ($same) {
				Say ("Unchanged since the installation - nothing to do: $legacyDir")
			} else {
				$overwrite = ($RestoreLegacySettings -eq 'yes')
				if ($RestoreLegacySettings -eq 'ask') {
					Say ("The options in $legacyDir have changed since the installation.")
					$overwrite = Ask-YesNo 'Overwrite them with the saved copy from the backup?' $false $assumeYes $false
				}
				if ($overwrite) {
					Copy-Tree $backupLegacy $legacyDir
					Say ("Restored from the backup: $legacyDir")
					$did.Add('restored the original OVRMC options')
				} else {
					Say ("Kept as they are. The saved copy stays in $backupLegacy")
				}
			}
		}
	}

	# ---- shortcuts
	Say-Step 'Shortcuts and programs'
	$links = @()
	foreach ($l in @(Get-Prop $record 'shortcuts' @())) { if ($l) { $links += [string]$l } }
	$menuFolders = @()
	if (Get-Prop $record 'startMenuFolder') { $menuFolders += [string]$record.startMenuFolder }
	if ($StartMenuDir) {
		$folder = Join-Path (Get-FullPath $StartMenuDir) $script:StartMenuFolder
		$menuFolders += $folder
		foreach ($name in $script:PanelShortcut, $script:ScreenShortcut, $script:UninstallShortcut) { $links += (Join-Path $folder $name) }
	}
	if ($DesktopDir) { $links += (Join-Path (Get-FullPath $DesktopDir) $script:PanelShortcut) }
	$removedLinks = 0
	foreach ($link in ($links | Select-Object -Unique)) {
		if ((Test-File $link) -and $link.ToLower().EndsWith('.lnk')) {
			try { [System.IO.File]::Delete($link); $removedLinks++; Write-Log ("removed shortcut $link") }
			catch { Say ("Could not remove $link : " + $_.Exception.Message) 'Yellow' }
		}
	}
	foreach ($folder in ($menuFolders | Select-Object -Unique)) {
		try {
			if ((Test-Dir $folder) -and [System.IO.Directory]::GetFileSystemEntries($folder).Count -eq 0) { [System.IO.Directory]::Delete($folder, $false) }
		} catch { }
	}
	if ($removedLinks -gt 0) { Say ("Removed $removedLinks shortcut(s)."); $did.Add("removed $removedLinks shortcut(s)") }
	else { Say 'No shortcuts to remove.' }

	# ---- desktop programs: only the files the installer put there
	$appFiles = @(Get-Prop $record 'appFiles' @())
	if ((Test-Dir $installDir) -and $appFiles.Count -gt 0) {
		$removed = 0
		$stuck = 0
		# Started through the uninstall.bat inside this very folder: cmd.exe still reads that file, so it and the
		# then empty folder are removed by a small helper once the batch file has ended.
		$ownBatch = ''
		if ($FromBatch -and ((Get-FullPath $PSScriptRoot) + '\').StartsWith($installDir + '\', [System.StringComparison]::OrdinalIgnoreCase)) {
			$ownBatch = Join-Path $installDir 'uninstall.bat'
		}
		foreach ($name in ($appFiles + @('install.log'))) {
			$file = Join-Path $installDir ([string]$name)
			if ($ownBatch -and $file -ieq $ownBatch) { continue }
			if (Test-File $file) {
				try {
					[System.IO.File]::SetAttributes($file, [System.IO.FileAttributes]::Normal)
					[System.IO.File]::Delete($file)
					$removed++
				} catch { $stuck++; Write-Log ("could not delete $file : " + $_.Exception.Message) }
			}
		}
		Remove-EmptyDirs $installDir
		if ($ownBatch -and (Test-File $ownBatch) -and @([System.IO.Directory]::GetFileSystemEntries($installDir)).Count -eq 1) {
			Start-DeferredRemoval $ownBatch $installDir
			Say ("Removed the programs folder: $installDir  (the folder itself disappears a moment after this window closes)")
		} elseif (Test-Dir $installDir) {
			Say ("Removed $removed program files. The folder still contains other files and was kept: $installDir") 'Yellow'
			if ($stuck -gt 0) { Say ("  ($stuck files are in use - close the OVRMC programs and run uninstall again.)") 'Yellow' }
		} else {
			Say ("Removed the programs folder: $installDir")
		}
		$did.Add('removed the desktop programs')
	} elseif ((Test-Dir $installDir) -and (Test-File (Join-Path $installDir 'ovrmc-panel.exe'))) {
		Say ("Without the installation record the programs folder is not removed automatically.") 'Yellow'
		Say ("Delete it yourself if you like: $installDir") 'Yellow'
	} else {
		Say 'No programs folder to remove.'
	}

	# ---- our own settings
	$installJson = Join-Path $configDir 'install.json'
	if (Test-File $installJson) { [System.IO.File]::Delete($installJson) }
	if (Test-Dir $configDir) {
		Say-Step 'Your settings'
		if ($PurgeAll) {
			$script:LogFile = $null
			Remove-Tree $configDir
			Say ("Deleted the settings folder including all backups (-PurgeAll): $configDir")
			$did.Add('deleted settings and backups')
		} else {
			$delete = ($RemoveSettings -eq 'yes')
			$others = @([System.IO.Directory]::GetFileSystemEntries($configDir) | Where-Object { (Split-Path -Leaf $_) -notin 'backup', 'uninstall.log' })
			if ($RemoveSettings -eq 'ask' -and $others.Count -gt 0) {
				Say ("Settings, calibration and logs are in $configDir")
				$delete = Ask-YesNo 'Delete them as well? (No keeps them for a later installation)' $false $assumeYes $false
			}
			if ($delete) {
				foreach ($entry in $others) {
					try {
						if (Test-Dir $entry) { Remove-Tree $entry } else { [System.IO.File]::Delete($entry) }
					} catch { Say ("Could not delete $entry : " + $_.Exception.Message) 'Yellow' }
				}
				Say 'Deleted your OVRMC AutoCal settings and calibration. The backups were kept.'
				$did.Add('deleted the settings (backups kept)')
			} else {
				Say ("Kept: $configDir")
			}
		}
	}

	# ---- summary
	Say ''
	Say '----------------------------------------------------------------------' 'Green'
	if ($did.Count -eq 0) {
		Say '  Nothing to do - OVRMC AutoCal is not installed.' 'Green'
	} else {
		Say '  OVRMC AutoCal was removed:' 'Green'
		foreach ($line in $did) { Say ('    - ' + $line) }
	}
	Say '----------------------------------------------------------------------' 'Green'
	if ((Test-Dir $backupRoot)) { Say ("Backups are kept in $backupRoot") }
	return 0
}

$exitCode = 1
try {
	$exitCode = Invoke-Uninstall
} catch {
	Write-Host ''
	Say ('UNINSTALL FAILED: ' + (Get-FailText $_)) 'Red'
	Write-Log ($_.ScriptStackTrace)
	$exitCode = 1
}
Wait-IfDoubleClicked ([bool]$FromBatch) ([bool]$Yes)
exit $exitCode
