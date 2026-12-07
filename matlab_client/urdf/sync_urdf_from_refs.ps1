<#
.SYNOPSIS
    Copie les meshes STL légers du Niryo Ned et/ou Ned 2 depuis C:\Projets\_refs\ned_ros
    vers matlab_client\urdf\meshes\ et génère les URDF maillés STL (<visual> + <collision>,
    ignorés par Git) auto-détectés par NedTwin et monitor_joint_states.m.
#>
[CmdletBinding()]
param(
    [ValidateSet("ned", "ned2", "all")]
    [string]$Model = "all",
    [string]$RefsRoot = "C:\Projets\_refs\ned_ros"
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

# Rotations RPY exactes des maillages STL issues des xacro officiels Niryo :
# - Ned 1 (niryo_ned.urdf.xacro) : tous les STL sont orientés en rpy="0 0 0"
# - Ned 2 (niryo_ned2.urdf.xacro) : les STL ont des rotations locales spécifiques par corps
$Ned2StlRpy = @{
    "base_link"     = "-1.5707963268 0 0"
    "shoulder_link" = "0 0 -1.5707963268"
    "arm_link"      = "0 3.1415926536 0"
    "elbow_link"    = "0 3.1415926536 -1.5707963268"
    "forearm_link"  = "0 0 -1.5707963268"
    "wrist_link"    = "0 0 -1.5707963268"
    "hand_link"     = "0 0 -1.5707963268"
}

$modelsToSync = if ($Model -eq "all") { @("ned", "ned2") } else { @($Model) }

foreach ($m in $modelsToSync) {
    $srcStl = Join-Path $RefsRoot "niryo_robot_description\meshes\$m\stl"
    if (-not (Test-Path $srcStl)) {
        throw "Source STL introuvable : $srcStl. Cloner d'abord NiryoRobotics/ned_ros dans $RefsRoot."
    }

    $dstModelDir = Join-Path $PSScriptRoot "meshes\$m"
    $dstStl = Join-Path $dstModelDir "stl"
    New-Item -ItemType Directory -Force -Path $dstStl | Out-Null
    Copy-Item -Path (Join-Path $srcStl "*.stl") -Destination $dstStl -Force

    $files = @(Get-ChildItem $dstStl -Filter "*.stl")
    $count = $files.Count
    $sizeKb = [math]::Round((($files | Measure-Object Length -Sum).Sum / 1KB), 1)
    Write-Host "[OK] [$m] $count fichiers STL ($sizeKb Ko) copiés vers $dstStl (exclus de Git)." -ForegroundColor Green

    $baseUrdfName = if ($m -eq "ned") { "niryo_ned.urdf" } else { "niryo_ned2.urdf" }
    $outUrdfName  = if ($m -eq "ned") { "niryo_ned_stl.urdf" } else { "niryo_ned2_stl.urdf" }
    $baseUrdf = Join-Path $PSScriptRoot $baseUrdfName

    if (Test-Path $baseUrdf) {
        [xml]$doc = Get-Content -Raw -Encoding UTF8 $baseUrdf
        foreach ($link in $doc.SelectNodes("/robot/link")) {
            $linkName = $link.GetAttribute("name")
            $stlFile = Join-Path $dstStl "$linkName.stl"
            if (-not (Test-Path $stlFile)) {
                continue
            }
            $rpyVal = if ($m -eq "ned2" -and $Ned2StlRpy.ContainsKey($linkName)) {
                $Ned2StlRpy[$linkName]
            } else {
                "0 0 0"
            }

            foreach ($tagName in @("visual", "collision")) {
                $node = $link.SelectSingleNode($tagName)
                if ($null -eq $node) {
                    $node = $doc.CreateElement($tagName)
                    [void]$link.AppendChild($node)
                }
                $origin = $node.SelectSingleNode("origin")
                if ($null -eq $origin) {
                    $origin = $doc.CreateElement("origin")
                    [void]$node.AppendChild($origin)
                }
                $origin.SetAttribute("xyz", "0 0 0")
                $origin.SetAttribute("rpy", $rpyVal)

                $geom = $node.SelectSingleNode("geometry")
                if ($null -eq $geom) {
                    $geom = $doc.CreateElement("geometry")
                    [void]$node.AppendChild($geom)
                } else {
                    $geom.RemoveAll()
                }
                $meshEl = $doc.CreateElement("mesh")
                $meshEl.SetAttribute("filename", "stl/$linkName.stl")
                [void]$geom.AppendChild($meshEl)
            }
        }

        $stlUrdfOut = Join-Path $dstModelDir $outUrdfName
        $settings = New-Object System.Xml.XmlWriterSettings
        $settings.Indent = $true
        $settings.Encoding = New-Object System.Text.UTF8Encoding($false)
        $writer = [System.Xml.XmlWriter]::Create($stlUrdfOut, $settings)
        try {
            $doc.Save($writer)
        } finally {
            $writer.Dispose()
        }
        Write-Host "[OK] [$m] URDF maillé STL généré : $stlUrdfOut" -ForegroundColor Green
    }
}
