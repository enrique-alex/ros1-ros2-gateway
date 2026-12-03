<#
.SYNOPSIS
    Copie les meshes STL légers du Niryo Ned/Ned2 depuis C:\Projets\_refs\ned_ros vers matlab_client\urdf\meshes\
    et génère un URDF maillé STL (ignoré par Git) auto-détecté par monitor_joint_states.m.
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

$dstModelDir = Join-Path $PSScriptRoot "meshes\$Model"
$dstStl = Join-Path $dstModelDir "stl"
New-Item -ItemType Directory -Force -Path $dstStl | Out-Null
Copy-Item -Path (Join-Path $srcStl "*.stl") -Destination $dstStl -Force

$count = (Get-ChildItem $dstStl -Filter "*.stl").Count
$sizeKb = [math]::Round(((Get-ChildItem $dstStl -Filter "*.stl" | Measure-Object Length -Sum).Sum / 1KB), 1)
Write-Host "[OK] $count fichiers STL ($sizeKb Ko) copiés vers $dstStl (exclus de Git)." -ForegroundColor Green

# Générer un URDF maillé STL (auto-détecté par monitor_joint_states.m) à partir de niryo_ned.urdf
$baseUrdf = Join-Path $PSScriptRoot "niryo_ned.urdf"
if ($Model -eq "ned" -and (Test-Path $baseUrdf)) {
    [xml]$doc = Get-Content -Raw -Encoding UTF8 $baseUrdf
    foreach ($link in $doc.SelectNodes("/robot/link")) {
        $linkName = $link.GetAttribute("name")
        $stlFile = Join-Path $dstStl "$linkName.stl"
        $visual = $link.SelectSingleNode("visual")
        if ((Test-Path $stlFile) -and $null -ne $visual) {
            $origin = $visual.SelectSingleNode("origin")
            if ($null -ne $origin) {
                $origin.SetAttribute("xyz", "0 0 0")
                $origin.SetAttribute("rpy", "0 0 0")
            }
            $geom = $visual.SelectSingleNode("geometry")
            if ($null -ne $geom) {
                $geom.RemoveAll()
                $meshEl = $doc.CreateElement("mesh")
                $meshEl.SetAttribute("filename", "stl/$linkName.stl")
                [void]$geom.AppendChild($meshEl)
            }
        }
    }
    $stlUrdfOut = Join-Path $dstModelDir "niryo_ned_stl.urdf"
    $settings = New-Object System.Xml.XmlWriterSettings
    $settings.Indent = $true
    $settings.Encoding = New-Object System.Text.UTF8Encoding($false)
    $writer = [System.Xml.XmlWriter]::Create($stlUrdfOut, $settings)
    try {
        $doc.Save($writer)
    } finally {
        $writer.Dispose()
    }
    Write-Host "[OK] URDF maillé STL généré : $stlUrdfOut (auto-détecté par monitor_joint_states.m)." -ForegroundColor Green
}
