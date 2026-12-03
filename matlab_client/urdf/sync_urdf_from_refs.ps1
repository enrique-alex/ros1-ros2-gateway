<#
.SYNOPSIS
    Copie les meshes STL légers du Niryo Ned/Ned2 depuis C:\Projets\_refs\ned_ros vers matlab_client\urdf\meshes\ (ignoré par Git).
#>
[CmdletBinding()]
param(
    [ValidateSet("ned", "ned2")]
    [string]$Model = "ned",
    [string]$RefsRoot = "C:\Projets\_refs\ned_ros"
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

$srcStl = Join-Path $RefsRoot "niryo_robot_description\meshes\$Model\stl"
if (-not (Test-Path $srcStl)) {
    throw "Source STL introuvable : $srcStl. Cloner d'abord NiryoRobotics/ned_ros dans $RefsRoot."
}

$dstStl = Join-Path $PSScriptRoot "meshes\$Model\stl"
New-Item -ItemType Directory -Force -Path $dstStl | Out-Null
Copy-Item -Path (Join-Path $srcStl "*.stl") -Destination $dstStl -Force

$count = (Get-ChildItem $dstStl -Filter "*.stl").Count
$sizeKb = [math]::Round(((Get-ChildItem $dstStl -Filter "*.stl" | Measure-Object Length -Sum).Sum / 1KB), 1)
Write-Host "[OK] $count fichiers STL ($sizeKb Ko) copiés vers $dstStl (exclus de Git)." -ForegroundColor Green
