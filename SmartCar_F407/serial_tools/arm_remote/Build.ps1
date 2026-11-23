param(
    [string]$OutputPath = (Join-Path ([Environment]::GetFolderPath('DesktopDirectory')) '机械臂遥控.exe')
)

$ErrorActionPreference = 'Stop'
$compiler = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
if (!(Test-Path -LiteralPath $compiler)) {
    $compiler = Join-Path $env:WINDIR 'Microsoft.NET\Framework\v4.0.30319\csc.exe'
}

$options = @(
    '/nologo', '/target:winexe', '/optimize+', '/codepage:65001', "/out:$OutputPath",
    '/reference:System.dll', '/reference:System.Core.dll',
    '/reference:System.Drawing.dll', '/reference:System.Windows.Forms.dll',
    (Join-Path $PSScriptRoot 'ArmLink.cs'), (Join-Path $PSScriptRoot 'RemoteForm.cs')
)
& $compiler @options
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Get-Item -LiteralPath $OutputPath
