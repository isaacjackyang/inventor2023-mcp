# Read only the public Inventor interop metadata. No application or document access.
param([string]$Bin = "$env:ProgramFiles\Autodesk\Inventor 2023\Bin")
$ErrorActionPreference='Stop'
$assembly=[Reflection.Assembly]::LoadFrom((Join-Path $Bin 'Public Assemblies\Autodesk.Inventor.Interop.dll'))
if ($assembly.GetName().Version.Major -ne 27) { throw "Expected Inventor 2023 Interop 27" }
function Get-InterfaceNames([string]$Name,[string]$Match) {
    $type=$assembly.GetType("Inventor.$Name",$true)
    if(!$type.IsInterface){ throw "Expected public interface $Name" }
    $type.GetMethods().Name | Where-Object { $_ -match $Match } | Sort-Object -Unique
}
$report=[ordered]@{interop=$assembly.GetName().Version.ToString()}
foreach ($kind in 'SketchControlPointSpline','SketchControlPointSpline3D','SketchFixedSpline','SketchFixedSpline3D'){
    $report[$kind]=@(Get-InterfaceNames $kind 'Knot|ControlPoint|^(get_|set_)?(Weight(s)?|Geometry|Edit)$')
}
$report['RuleFilletFeatures']=@(Get-InterfaceNames 'RuleFilletFeatures' '.')
$report['RuleFilletFeature']=@(Get-InterfaceNames 'RuleFilletFeature' 'get_(Parameters|Faces)|Definition|Edit|Rules')
$report['AutomaticSelection']=@(Get-InterfaceNames 'FilletConstantRadiusEdgeSet' 'AllRounds|AllFillets')
$report['FreeformFeature']=@(Get-InterfaceNames 'FreeformFeature' 'Edit|Cage|Control|Vert(ex|ices)|Knot|Weight|Point|Faces')
$report['AssemblyComponentDefinition']=@(Get-InterfaceNames 'AssemblyComponentDefinition' 'get_(Sketches|Features)')
$report['SweepFeatures']=@(Get-InterfaceNames 'SweepFeatures' 'GuideRail|CreatePath|CreateSweepDefinition')
$report['TypedCreation']=@(
    foreach($t in $assembly.GetTypes()){
        if(!$t.IsInterface -or !$t.IsPublic){continue}
        foreach($m in $t.GetMethods()){
            if ($m.Name -match '^get_'){continue}
            if($m.ReturnType.Name -in 'RuleFilletFeature','FreeformFeature' -or $m.Name -match '^(Add|Create).*(RuleFillet|Freeform)'){
                "$($t.Name).$($m.Name)"
            }
        }
    }
)
$report | ConvertTo-Json -Depth 4
