# SPDX-License-Identifier: Apache-2.0
# Draws the two WiX dialog bitmaps from the application icon, at twice the
# nominal 493x312 and 493x58 so they stay sharp on scaled displays.
param([Parameter(Mandatory)][string]$Icon, [Parameter(Mandatory)][string]$OutputDirectory)
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Drawing

# The largest image in the .ico. PNG entries are read directly, because
# System.Drawing.Icon does not decode them reliably.
function Read-IconImage([string]$File) {
    $bytes = [IO.File]::ReadAllBytes($File)
    $best = 0..([BitConverter]::ToUInt16($bytes, 4) - 1) | ForEach-Object {
        $at = 6 + 16 * $_
        [pscustomobject]@{ Width = if ($bytes[$at]) { [int]$bytes[$at] } else { 256 }
            Size = [BitConverter]::ToInt32($bytes, $at + 8); Offset = [BitConverter]::ToInt32($bytes, $at + 12) }
    } | Sort-Object Width, Size -Descending | Select-Object -First 1
    if ($bytes[$best.Offset] -eq 0x89) {
        return [Drawing.Image]::FromStream([IO.MemoryStream]::new($bytes, $best.Offset, $best.Size))
    }
    return [Drawing.Icon]::new($File, $best.Width, $best.Width).ToBitmap()
}
function New-Canvas([int]$Width, [int]$Height) {
    $bitmap = [Drawing.Bitmap]::new($Width, $Height, [Drawing.Imaging.PixelFormat]::Format24bppRgb)
    $g = [Drawing.Graphics]::FromImage($bitmap)
    $g.SmoothingMode = 'HighQuality'
    $g.InterpolationMode = 'HighQualityBicubic'
    $g.TextRenderingHint = 'AntiAliasGridFit'
    $g.Clear([Drawing.Color]::White)
    $bitmap, $g
}

$image = Read-IconImage $Icon
$centre = [Drawing.StringFormat]::new()
$centre.Alignment = 'Center'

# Welcome, licence and exit pages: the art column is the left 164 of 493.
$bitmap, $g = New-Canvas 986 624
$panel = [Drawing.Rectangle]::new(0, 0, 328, 624)
$fill = [Drawing.Drawing2D.LinearGradientBrush]::new($panel,
    [Drawing.ColorTranslator]::FromHtml('#2A1140'), [Drawing.ColorTranslator]::FromHtml('#7A2450'), 90.0)
$g.FillRectangle($fill, $panel)
# The rest takes the dialog's own face colour: an MSI check box is opaque in that
# colour, and on a white background it stood in a grey strip.
$face = [Drawing.SolidBrush]::new([Drawing.Color]::FromArgb(240, 240, 240))
$g.FillRectangle($face, 328, 0, 658, 624)
$g.DrawImage($image, 64, 72, 200, 200)
$name = [Drawing.Font]::new('Segoe UI Semibold', 40, [Drawing.GraphicsUnit]::Pixel)
$maker = [Drawing.Font]::new('Segoe UI', 24, [Drawing.GraphicsUnit]::Pixel)
$g.DrawString('SweeperSim', $name, [Drawing.Brushes]::White, [Drawing.RectangleF]::new(0, 300, 328, 60), $centre)
$muted = [Drawing.SolidBrush]::new([Drawing.ColorTranslator]::FromHtml('#FFC45C'))
$g.DrawString('IoT Liberator', $maker, $muted, [Drawing.RectangleF]::new(0, 360, 328, 40), $centre)
$g.Dispose()
$bitmap.Save("$OutputDirectory\Dialog.bmp", [Drawing.Imaging.ImageFormat]::Bmp)

# Other pages: a white banner with the icon at the right; WiX writes on the left.
$bitmap, $g = New-Canvas 986 116
$g.DrawImage($image, 874, 10, 96, 96)
$g.Dispose()
$bitmap.Save("$OutputDirectory\Banner.bmp", [Drawing.Imaging.ImageFormat]::Bmp)
