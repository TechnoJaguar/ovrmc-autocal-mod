# Renders the application icon (src/panel/ovrmc.ico). Original artwork drawn by this script:
# a rounded dark tile, a white ring (the headset) and a tilted bar (the moving rig).
# The result is committed; run this again only to change the design:
#   powershell -NoProfile -ExecutionPolicy Bypass -File packaging\tools\make_icon.ps1
param([string]$Output = (Join-Path $PSScriptRoot '..\..\src\panel\ovrmc.ico'))
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Drawing

function New-IconBitmap([int]$size) {
	$bmp = New-Object System.Drawing.Bitmap($size, $size, [System.Drawing.Imaging.PixelFormat]::Format32bppArgb)
	$g = [System.Drawing.Graphics]::FromImage($bmp)
	$g.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::AntiAlias
	$g.PixelOffsetMode = [System.Drawing.Drawing2D.PixelOffsetMode]::HighQuality
	$g.Clear([System.Drawing.Color]::Transparent)
	$s = [double]$size

	# rounded tile
	$r = [single]($s * 0.22); $d = [single]($r * 2); $m = [single]($s * 0.03); $w = [single]($s - 2 * $m)
	$path = New-Object System.Drawing.Drawing2D.GraphicsPath
	$path.AddArc($m, $m, $d, $d, 180, 90)
	$path.AddArc($m + $w - $d, $m, $d, $d, 270, 90)
	$path.AddArc($m + $w - $d, $m + $w - $d, $d, $d, 0, 90)
	$path.AddArc($m, $m + $w - $d, $d, $d, 90, 90)
	$path.CloseFigure()
	$rect = New-Object System.Drawing.RectangleF($m, $m, $w, $w)
	$fill = New-Object System.Drawing.Drawing2D.LinearGradientBrush($rect,
		[System.Drawing.Color]::FromArgb(255, 22, 96, 122), [System.Drawing.Color]::FromArgb(255, 14, 38, 64), [single]60)
	$g.FillPath($fill, $path)

	# tilted bar (the rig), drawn first so the ring sits on top
	$bar = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(255, 255, 176, 46), [single]([Math]::Max(1.6, $s * 0.085)))
	$bar.StartCap = [System.Drawing.Drawing2D.LineCap]::Round
	$bar.EndCap = [System.Drawing.Drawing2D.LineCap]::Round
	$g.DrawLine($bar, [single]($s * 0.17), [single]($s * 0.66), [single]($s * 0.83), [single]($s * 0.34))

	# ring (the headset) with a centre dot
	$ring = New-Object System.Drawing.Pen([System.Drawing.Color]::White, [single]([Math]::Max(1.4, $s * 0.075)))
	$rr = [single]($s * 0.235)
	$c = [single]($s / 2)
	$g.DrawEllipse($ring, $c - $rr, $c - $rr, 2 * $rr, 2 * $rr)
	$dot = [single]([Math]::Max(1.0, $s * 0.07))
	$g.FillEllipse([System.Drawing.Brushes]::White, $c - $dot, $c - $dot, 2 * $dot, 2 * $dot)
	$g.Dispose()
	return $bmp
}

function Get-DibBytes([System.Drawing.Bitmap]$bmp) {
	# ICO "BMP" entry: BITMAPINFOHEADER with doubled height, bottom-up BGRA rows, then an (all zero) AND mask.
	$n = $bmp.Width
	$ms = New-Object System.IO.MemoryStream
	$bw = New-Object System.IO.BinaryWriter($ms)
	$maskRow = [int]([Math]::Ceiling($n / 32.0) * 4)
	$bw.Write([int]40); $bw.Write([int]$n); $bw.Write([int]($n * 2)); $bw.Write([int16]1); $bw.Write([int16]32)
	$bw.Write([int]0); $bw.Write([int]($n * $n * 4 + $maskRow * $n)); $bw.Write([int]0); $bw.Write([int]0); $bw.Write([int]0); $bw.Write([int]0)
	for ($y = $n - 1; $y -ge 0; $y--) {
		for ($x = 0; $x -lt $n; $x++) {
			$p = $bmp.GetPixel($x, $y)
			$bw.Write([byte]$p.B); $bw.Write([byte]$p.G); $bw.Write([byte]$p.R); $bw.Write([byte]$p.A)
		}
	}
	$bw.Write((New-Object byte[] ($maskRow * $n)))
	$bw.Flush()
	return ,$ms.ToArray()
}

$sizes = 16, 20, 24, 32, 48, 64, 256
$images = @()
foreach ($size in $sizes) {
	$bmp = New-IconBitmap $size
	if ($size -ge 256) {
		$ms = New-Object System.IO.MemoryStream
		$bmp.Save($ms, [System.Drawing.Imaging.ImageFormat]::Png)
		$images += ,($ms.ToArray())
	} else {
		$images += ,(Get-DibBytes $bmp)
	}
	$bmp.Dispose()
}

$out = New-Object System.IO.MemoryStream
$w = New-Object System.IO.BinaryWriter($out)
$w.Write([int16]0); $w.Write([int16]1); $w.Write([int16]$sizes.Count)
$offset = 6 + 16 * $sizes.Count
for ($i = 0; $i -lt $sizes.Count; $i++) {
	$dim = if ($sizes[$i] -ge 256) { 0 } else { $sizes[$i] }
	$w.Write([byte]$dim); $w.Write([byte]$dim); $w.Write([byte]0); $w.Write([byte]0)
	$w.Write([int16]1); $w.Write([int16]32); $w.Write([int]$images[$i].Length); $w.Write([int]$offset)
	$offset += $images[$i].Length
}
foreach ($img in $images) { $w.Write($img) }
$w.Flush()
$full = [System.IO.Path]::GetFullPath($Output)
[System.IO.File]::WriteAllBytes($full, $out.ToArray())
Write-Host "wrote $full ($($out.Length) bytes)"
