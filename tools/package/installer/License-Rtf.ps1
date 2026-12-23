# SPDX-License-Identifier: Apache-2.0
# Turns the hard-wrapped plain-text licences into RTF for the WiX licence page:
# lines are joined into paragraphs that the control wraps, titles and section
# headings are bold, list items are indented.
param([Parameter(Mandatory)][string[]]$Files, [Parameter(Mandatory)][string]$Output)
$ErrorActionPreference = 'Stop'

function ConvertTo-RtfText([string]$Text) {
    $b = [Text.StringBuilder]::new()
    foreach ($c in $Text.ToCharArray()) {
        if ($c -eq '\' -or $c -eq '{' -or $c -eq '}') { [void]$b.Append('\').Append($c) }
        elseif ([int]$c -gt 127) { $n = [int]$c; if ($n -gt 32767) { $n -= 65536 }; [void]$b.Append("\u$n`?") }
        else { [void]$b.Append($c) }
    }
    $b.ToString()
}

$rtf = [Text.StringBuilder]::new('{\rtf1\ansi\deff0{\fonttbl{\f0 Segoe UI;}}\f0\fs18 ')
foreach ($file in $Files) {
    $source = [IO.File]::ReadAllText($file).Replace("`f", '').Replace("`t", '        ')
    $blocks = @([regex]::Split($source, '(?:\r?\n[ ]*){2,}') | Where-Object { $_.Trim() })
    $first = $true
    foreach ($block in $blocks) {
        # A numbered or lettered item starts its own paragraph.
        foreach ($part in [regex]::Split($block, '\r?\n(?=[ ]*(?:\([a-z]\)|\d{1,2}\.|[a-c]\)) )')) {
            $lines = @($part -split '\r?\n' | ForEach-Object { $_.Trim() } | Where-Object { $_ })
            if (!$lines) { continue }
            $widest = ($lines | Measure-Object Length -Maximum).Maximum
            # Short lines are an address, a title block or a sample notice: keep them.
            $text = if ($widest -lt 55) { ($lines | ForEach-Object { ConvertTo-RtfText $_ }) -join '\line ' }
                    else { ConvertTo-RtfText ($lines -join ' ') }
            $plain = $lines -join ' '
            $heading = $plain.Length -lt 70 -and ($plain -cmatch '^[^a-z]*[A-Z]{3}[^a-z]*$' -or
                $plain -match '^(Preamble|Apache License|GNU GENERAL PUBLIC LICENSE|MIT License)\b' -or
                $plain -match '^\d\. [A-Z][A-Za-z ,]+\.$')
            $indent = if ($plain -match '^(\([a-z]\)|[a-c]\) )') { '\li360' } else { '' }
            if ($first) {
                $head = ConvertTo-RtfText $lines[0]
                $rest = ($lines | Select-Object -Skip 1 | ForEach-Object { ConvertTo-RtfText $_ }) -join '\line '
                [void]$rtf.Append("\pard\sb240\sa160{\b\fs24 $head}")
                if ($rest) { [void]$rtf.Append("\line $rest") }
                [void]$rtf.Append("\par`n")
                $first = $false
            } elseif ($heading) {
                [void]$rtf.Append("\pard\sb120\sa120{\b $text}\par`n")
            } else {
                $text = $text -replace '^(\d{1,2}\. [A-Z][A-Za-z ]+\.)', '{\b $1}'
                [void]$rtf.Append("\pard$indent\sa120 $text\par`n")
            }
        }
    }
}
[void]$rtf.Append('}')
[IO.File]::WriteAllText($Output, $rtf.ToString(), [Text.ASCIIEncoding]::new())
