# Shared helpers for install.ps1 and uninstall.ps1 (dot-sourced). Windows PowerShell 5.1, no modules, ASCII output.

$script:ProductName      = 'OVRMC AutoCal'
$script:DriverFolderName = '00vrmotioncompensation'
$script:MarkerFileName   = 'ovrmc-autocal.json'
$script:StartMenuFolder  = 'OVRMC AutoCal'
$script:PanelShortcut    = 'OVRMC Desktop App.lnk'
$script:ScreenShortcut   = 'OVRMC Screen Correction.lnk'
$script:UninstallShortcut = 'Uninstall OVRMC AutoCal.lnk'
$script:ProjectUrl       = 'https://github.com/TechnoJaguar/ovrmc-autocal-mod'

# ---------------------------------------------------------------- console + log

$script:LogLines = New-Object System.Collections.Generic.List[string]
$script:LogFile = $null

function Write-Log([string]$text) {
	$line = ('{0}  {1}' -f (Get-Date -Format 'yyyy-MM-dd HH:mm:ss'), $text)
	if ($script:LogFile) {
		try { [System.IO.File]::AppendAllText($script:LogFile, $line + "`r`n") } catch { }
	} else {
		$script:LogLines.Add($line)
	}
}

# Lines logged before the log file exists are kept in memory and written once it is known.
function Set-LogFile([string]$path) {
	try {
		$dir = Split-Path -Parent $path
		if (-not (Test-Path -LiteralPath $dir)) { [void][System.IO.Directory]::CreateDirectory($dir) }
		$head = "`r`n==== " + (Get-Date -Format 'yyyy-MM-dd HH:mm:ss') + " ====`r`n"
		[System.IO.File]::AppendAllText($path, $head)
		foreach ($line in $script:LogLines) { [System.IO.File]::AppendAllText($path, $line + "`r`n") }
		$script:LogLines.Clear()
		$script:LogFile = $path
	} catch { }
}

function Say([string]$text = '', [string]$color = '') {
	if ($color) { Write-Host $text -ForegroundColor $color } else { Write-Host $text }
	if ($text) { Write-Log $text }
}

function Say-Step([string]$text) { Say ''; Say ('== ' + $text) 'Cyan' }

# A failure with a message meant for the user; the main scripts catch it, print it and exit with code 1.
function Fail([string]$message) { throw ('OVRMC: ' + $message) }

function Get-FailText($errorRecord) {
	$m = [string]$errorRecord.Exception.Message
	if ($m.StartsWith('OVRMC: ')) { return $m.Substring(7) }
	return 'Unexpected error: ' + $m
}

# Keeps the window open when the .bat was started by double-click (cmd.exe /c "...bat").
function Wait-IfDoubleClicked([bool]$fromBatch, [bool]$assumeYes) {
	if (-not $fromBatch -or $assumeYes -or $env:OVRMC_NO_PAUSE) { return }
	$doubleClicked = $false
	try {
		$me = Get-CimInstance Win32_Process -Filter ("ProcessId=" + $PID) -ErrorAction Stop
		$parent = Get-CimInstance Win32_Process -Filter ("ProcessId=" + $me.ParentProcessId) -ErrorAction Stop
		if ($parent -and $parent.Name -ieq 'cmd.exe' -and ([string]$parent.CommandLine) -match '(?i)\s/c\s') { $doubleClicked = $true }
	} catch { }
	if ($doubleClicked) {
		Write-Host ''
		try { [void](Read-Host 'Press Enter to close this window') } catch { }
	}
}

# ---------------------------------------------------------------- questions

function Ask-YesNo([string]$question, [bool]$default, [bool]$assumeYes, [bool]$valueWhenAssumed = $true) {
	if ($assumeYes) {
		Write-Log ($question + ' -> ' + $(if ($valueWhenAssumed) { 'yes' } else { 'no' }) + ' (-Yes)')
		return $valueWhenAssumed
	}
	$hint = if ($default) { '[Y/n]' } else { '[y/N]' }
	while ($true) {
		$answer = $null
		try { $answer = Read-Host ($question + ' ' + $hint) } catch { $answer = '' }
		if ($null -eq $answer) { $answer = '' }
		$answer = $answer.Trim().ToLower()
		$result = $null
		if ($answer -eq '') { $result = $default }
		elseif ($answer -eq 'y' -or $answer -eq 'yes') { $result = $true }
		elseif ($answer -eq 'n' -or $answer -eq 'no') { $result = $false }
		if ($null -ne $result) {
			Write-Log ($question + ' -> ' + $(if ($result) { 'yes' } else { 'no' }))
			return $result
		}
		Write-Host 'Please answer y or n.'
	}
}

# ---------------------------------------------------------------- paths, files, trees

function Get-FullPath([string]$path) {
	if (-not $path) { return '' }
	$full = [System.IO.Path]::GetFullPath($path)
	if ($full.Length -gt 3) { $full = $full.TrimEnd('\', '/') }
	return $full
}

function Test-Dir([string]$path) { return [bool]($path -and [System.IO.Directory]::Exists($path)) }
function Test-File([string]$path) { return [bool]($path -and [System.IO.File]::Exists($path)) }

function New-Dir([string]$path) {
	if (-not (Test-Dir $path)) { [void][System.IO.Directory]::CreateDirectory($path) }
}

# Relative path -> size for every file below $root (case-insensitive keys).
function Get-TreeListing([string]$root) {
	$map = New-Object 'System.Collections.Generic.Dictionary[string,long]' ([System.StringComparer]::OrdinalIgnoreCase)
	if (-not (Test-Dir $root)) { return ,$map }
	$base = (Get-FullPath $root)
	foreach ($file in [System.IO.Directory]::GetFiles($base, '*', [System.IO.SearchOption]::AllDirectories)) {
		$map[$file.Substring($base.Length).TrimStart('\')] = (New-Object System.IO.FileInfo($file)).Length
	}
	return ,$map
}

function Get-TreeBytes($listing) {
	$sum = [long]0
	foreach ($v in $listing.Values) { $sum += $v }
	return $sum
}

# Copies a directory tree (files, empty folders). Existing files are overwritten.
function Copy-Tree([string]$source, [string]$destination) {
	$src = Get-FullPath $source
	$dst = Get-FullPath $destination
	New-Dir $dst
	foreach ($dir in [System.IO.Directory]::GetDirectories($src, '*', [System.IO.SearchOption]::AllDirectories)) {
		New-Dir (Join-Path $dst $dir.Substring($src.Length).TrimStart('\'))
	}
	foreach ($file in [System.IO.Directory]::GetFiles($src, '*', [System.IO.SearchOption]::AllDirectories)) {
		$target = Join-Path $dst $file.Substring($src.Length).TrimStart('\')
		if (Test-File $target) { [System.IO.File]::SetAttributes($target, [System.IO.FileAttributes]::Normal) }
		[System.IO.File]::Copy($file, $target, $true)
	}
}

# Returns a list of differences (empty = the copy has the same files with the same sizes).
function Compare-Tree([string]$source, [string]$copy) {
	$a = Get-TreeListing $source
	$b = Get-TreeListing $copy
	$problems = New-Object System.Collections.Generic.List[string]
	if ($a.Count -ne $b.Count) { $problems.Add(('file count {0} vs {1}' -f $a.Count, $b.Count)) }
	foreach ($key in $a.Keys) {
		if (-not $b.ContainsKey($key)) { $problems.Add('missing: ' + $key) }
		elseif ($b[$key] -ne $a[$key]) { $problems.Add('size differs: ' + $key) }
	}
	return ,$problems
}

function Remove-Tree([string]$path) {
	if (-not (Test-Dir $path)) { return }
	foreach ($file in [System.IO.Directory]::GetFiles($path, '*', [System.IO.SearchOption]::AllDirectories)) {
		try { [System.IO.File]::SetAttributes($file, [System.IO.FileAttributes]::Normal) } catch { }
	}
	[System.IO.Directory]::Delete($path, $true)
}

# Removes $path and then its parents while they are empty, never going above $stopAt.
function Remove-EmptyDirs([string]$root) {
	if (-not (Test-Dir $root)) { return }
	$dirs = [System.IO.Directory]::GetDirectories($root, '*', [System.IO.SearchOption]::AllDirectories) | Sort-Object { $_.Length } -Descending
	foreach ($dir in $dirs) {
		try {
			if ([System.IO.Directory]::GetFileSystemEntries($dir).Count -eq 0) { [System.IO.Directory]::Delete($dir, $false) }
		} catch { }
	}
	try {
		if ([System.IO.Directory]::GetFileSystemEntries($root).Count -eq 0) { [System.IO.Directory]::Delete($root, $false) }
	} catch { }
}

# Can files be created in this folder? (Steam below "Program Files" may need administrator rights.)
function Test-DirWritable([string]$dir) {
	$probe = Join-Path $dir ('.ovrmc-write-test-' + $PID + '.tmp')
	try {
		[System.IO.File]::WriteAllText($probe, 'x')
		[System.IO.File]::Delete($probe)
		return $true
	} catch {
		return $false
	}
}

function Test-IsAdministrator {
	try {
		$principal = New-Object System.Security.Principal.WindowsPrincipal([System.Security.Principal.WindowsIdentity]::GetCurrent())
		return $principal.IsInRole([System.Security.Principal.WindowsBuiltInRole]::Administrator)
	} catch { return $false }
}

# ---------------------------------------------------------------- json

function Read-JsonFile([string]$path) {
	if (-not (Test-File $path)) { return $null }
	try {
		$text = [System.IO.File]::ReadAllText($path)
		if (-not $text.Trim()) { return $null }
		return ($text | ConvertFrom-Json)
	} catch { return $null }
}

function Write-JsonFile([string]$path, $object) {
	$json = $object | ConvertTo-Json -Depth 8
	[System.IO.File]::WriteAllText($path, $json + "`r`n", (New-Object System.Text.UTF8Encoding($false)))
}

# Property of a parsed JSON object, or $default when the object or the property is missing.
function Get-Prop($object, [string]$name, $default = $null) {
	if ($null -eq $object) { return $default }
	$p = $object.PSObject.Properties[$name]
	if ($null -eq $p -or $null -eq $p.Value) { return $default }
	return $p.Value
}

# ---------------------------------------------------------------- running programs

# Names of running programs that must be closed first. $pretend replaces the real process list (tests).
function Get-RunningBlockers([string[]]$pretend) {
	$names = 'vrserver', 'vrmonitor', 'ovrmc-panel', 'ovrmc-screen', 'ovrmc-wizard'
	$found = @()
	if ($pretend -and $pretend.Count -gt 0) {
		foreach ($p in $pretend) {
			foreach ($part in ([string]$p).Split(',')) {
				$n = $part.Trim()
				if ($n -and ($names -contains $n.ToLower())) { $found += $n.ToLower() }
			}
		}
		return ,@($found | Select-Object -Unique)
	}
	foreach ($n in $names) {
		if (Get-Process -Name $n -ErrorAction SilentlyContinue) { $found += $n }
	}
	return ,@($found)
}

function Assert-NothingRunning([string[]]$pretend, [string]$what) {
	$running = Get-RunningBlockers $pretend
	if ($running.Count -eq 0) { return }
	$list = ($running | ForEach-Object { $_ + '.exe' }) -join ', '
	$hint = ''
	if (($running -contains 'vrserver') -or ($running -contains 'vrmonitor')) { $hint += ' Please close SteamVR completely.' }
	if ($running | Where-Object { $_ -like 'ovrmc-*' }) { $hint += ' Please close the OVRMC programs (also check the notification area).' }
	Fail ("Cannot $what while these programs are running: $list.$hint Then start this script again.")
}

# ---------------------------------------------------------------- SteamVR

function Test-SteamVRDir([string]$path) {
	return [bool]($path -and (Test-Dir (Join-Path $path 'drivers')))
}

# Finds the SteamVR runtime folder (the one containing "drivers"). Returns '' when not found.
#   $openVRPathsFile  openvrpaths.vrpath to read (default %LOCALAPPDATA%\openvr\openvrpaths.vrpath)
#   $steamDir         Steam folder to try; when given, the registry is not consulted
function Find-SteamVR([string]$openVRPathsFile, [string]$steamDir) {
	if (-not $openVRPathsFile) { $openVRPathsFile = Join-Path $env:LOCALAPPDATA 'openvr\openvrpaths.vrpath' }
	$paths = Read-JsonFile $openVRPathsFile
	foreach ($runtime in @(Get-Prop $paths 'runtime' @())) {
		if ($runtime -and (Test-SteamVRDir ([string]$runtime))) {
			Write-Log ("SteamVR found through $openVRPathsFile")
			return (Get-FullPath ([string]$runtime))
		}
	}

	$steamDirs = @()
	if ($steamDir) {
		$steamDirs += $steamDir
	} else {
		foreach ($key in 'HKCU:\Software\Valve\Steam', 'HKLM:\SOFTWARE\WOW6432Node\Valve\Steam', 'HKLM:\SOFTWARE\Valve\Steam') {
			try {
				$item = Get-ItemProperty -Path $key -ErrorAction Stop   # read-only
				foreach ($name in 'SteamPath', 'InstallPath') {
					$value = Get-Prop $item $name
					if ($value) { $steamDirs += ([string]$value).Replace('/', '\') }
				}
			} catch { }
		}
	}
	foreach ($steam in $steamDirs) {
		if (-not (Test-Dir $steam)) { continue }
		$libraries = @($steam)
		foreach ($vdf in (Join-Path $steam 'steamapps\libraryfolders.vdf'), (Join-Path $steam 'config\libraryfolders.vdf')) {
			if (-not (Test-File $vdf)) { continue }
			try {
				foreach ($m in [regex]::Matches([System.IO.File]::ReadAllText($vdf), '"path"\s+"([^"]+)"')) {
					$libraries += $m.Groups[1].Value.Replace('\\', '\')
				}
			} catch { }
		}
		foreach ($library in $libraries) {
			$candidate = Join-Path $library 'steamapps\common\SteamVR'
			if (Test-SteamVRDir $candidate) {
				Write-Log ("SteamVR found in Steam library $library")
				return (Get-FullPath $candidate)
			}
		}
	}
	return ''
}

# ---------------------------------------------------------------- driver folder

# What is in an existing driver folder: @{ present; kind; version }.
#   kind 'ovrmc-autocal'        installed by this installer (marker file present)
#        'original-or-unknown'  the original OpenVR-MotionCompensation, or anything else without our marker
function Get-DriverInfo([string]$driverDir) {
	$info = [ordered]@{ present = $false; kind = 'none'; version = '' }
	if (-not (Test-Dir $driverDir)) { return $info }
	$info.present = $true
	$marker = Read-JsonFile (Join-Path $driverDir $script:MarkerFileName)
	if ($null -ne $marker -or (Test-File (Join-Path $driverDir $script:MarkerFileName))) {
		$info.kind = 'ovrmc-autocal'
		$info.version = [string](Get-Prop $marker 'version' '')
	} else {
		$info.kind = 'original-or-unknown'
	}
	return $info
}

function Get-KindText([string]$kind) {
	switch ($kind) {
		'ovrmc-autocal' { return 'an earlier OVRMC AutoCal installation' }
		'original-or-unknown' { return 'the original OpenVR-MotionCompensation (or an unknown driver of the same name)' }
		default { return 'nothing' }
	}
}

# ---------------------------------------------------------------- shortcuts

function New-Shortcut([string]$linkPath, [string]$target, [string]$workingDir, [string]$icon, [string]$description) {
	New-Dir (Split-Path -Parent $linkPath)
	$shell = New-Object -ComObject WScript.Shell
	$link = $shell.CreateShortcut($linkPath)
	$link.TargetPath = $target
	$link.WorkingDirectory = $workingDir
	if ($icon) { $link.IconLocation = $icon }
	if ($description) { $link.Description = $description }
	$link.Save()
	[void][System.Runtime.InteropServices.Marshal]::ReleaseComObject($shell)
}
