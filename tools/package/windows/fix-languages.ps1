# SPDX-License-Identifier: Apache-2.0
# Windows Installer's old ICE03 language list rejects gd-GB, mi-NZ
# and ug-CN. The two multilingual WinUI binaries exceed its column
# length. Select by path with neutral MSI language metadata, preserving
# each original DLL, resource and signature.
param([string]$Msi, [string]$Files, [string]$Wix)
$ErrorActionPreference = 'Stop'
$installer = New-Object -ComObject WindowsInstaller.Installer
$db = $installer.OpenDatabase($Msi, 1)
try {
    [xml]$table = [IO.File]::ReadAllText($Files)
    foreach ($node in $table.Wix.Fragment.ComponentGroup.Component) {
        $file = $node.File
        if ($file.Source -notmatch '\\(Microsoft\.UI\.Xaml(\.Phone)?\.dll|(gd-gb|mi-NZ|ug-CN)\\Microsoft\.UI\.Xaml(\.Phone)?\.dll\.mui)$') { continue }
        $id = $file.Id
        if ($id -notmatch '^fr[0-9A-F]{32}$') { throw 'Unexpected MSI file identifier' }
        $view = $db.OpenView("UPDATE ``File`` SET ``Language`` = '0' WHERE ``File`` = '$id'")
        $view.Execute()
        $view.Close()
        [void][Runtime.InteropServices.Marshal]::FinalReleaseComObject($view)
    }
    $db.Commit()
} finally {
    [void][Runtime.InteropServices.Marshal]::FinalReleaseComObject($db)
    [void][Runtime.InteropServices.Marshal]::FinalReleaseComObject($installer)
}
# ICE91 flags per-user paths in packages that can also install for all
# users. This product is strictly per-user. Run all remaining ICEs.
& $Wix msi validate -sice ICE91 $Msi
if ($LASTEXITCODE) { throw "MSI validation failed ($LASTEXITCODE)" }
