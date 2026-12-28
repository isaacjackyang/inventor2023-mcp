# Read-only checks against the installed 2023 metadata. Does not launch Inventor.
param([string]$Bin = "$env:ProgramFiles\Autodesk\Inventor 2023\Bin")
$ErrorActionPreference='Stop'
$api = [Reflection.Assembly]::LoadFrom((Join-Path $Bin 'Public Assemblies\Autodesk.Inventor.Interop.dll'))
if ([int][Inventor.SurfaceTypeEnum]::kBSplineSurface -ne 5897 -or
    [int][Inventor.SurfaceTypeEnum]::kSphereSurface -ne 5896 -or
    [int][Inventor.SurfaceTypeEnum]::kTorusSurface -ne 5895 -or
    [int][Inventor.SurfaceTypeEnum]::kEllipticalConeSurface -ne 5894) {
    throw 'Unexpected Inventor analytic surface identifiers'
}
$interfaces = @{
    PlanarSketch='PlanarSketch';PointWorkPointDef='PointWorkPointDef'
    LinearGeneralDimension='LinearGeneralDimension'
    DiameterGeneralDimension='DiameterGeneralDimension'
    RadiusGeneralDimension='RadiusGeneralDimension'
    FeatureParameterInput='iFeatureParameterInput'
    FeatureEntityInput='iFeatureEntityInput'
    FeatureWorkPlaneInput='iFeatureWorkPlaneInput'
    FeatureSketchPlaneInput='iFeatureSketchPlaneInput'
    FeatureVectorInput='iFeatureVectorInput'
    SplineFitPointConstraint='SplineFitPointConstraint'
    SplineFitPointsConstraint3D='SplineFitPointsConstraint3D'
    GroundConstraint3D='GroundConstraint3D'
    ParallelConstraint3D='ParallelConstraint3D'
    PerpendicularConstraint3D='PerpendicularConstraint3D'
    EqualConstraint3D='EqualConstraint3D'
    CoincidentConstraint3D='CoincidentConstraint3D'
    MidpointConstraint3D='MidpointConstraint3D'
    ParallelToXAxisConstraint3D='ParallelToXAxisConstraint3D'
    ParallelToYAxisConstraint3D='ParallelToYAxisConstraint3D'
    ParallelToZAxisConstraint3D='ParallelToZAxisConstraint3D'
    ParallelToXYPlaneConstraint3D='ParallelToXYPlaneConstraint3D'
    ParallelToXZPlaneConstraint3D='ParallelToXZPlaneConstraint3D'
    ParallelToYZPlaneConstraint3D='ParallelToYZPlaneConstraint3D'
    TwoLineAngleDimConstraint3D='TwoLineAngleDimConstraint3D'
    PointAndPlaneDistanceDimConstraint3D='PointAndPlaneDistanceDimConstraint3D'
    TwoPointDistanceDimConstraint3D='TwoPointDistanceDimConstraint3D'
    LineLengthDimConstraint3D='LineLengthDimConstraint3D'
    CollinearConstraint3D='CollinearConstraint3D'
    RadiusDimConstraint3D='RadiusDimConstraint3D'
    TangentConstraint3D='TangentConstraint3D'
    EllipseRadiusDimConstraint='EllipseRadiusDimConstraint'
    ArcLengthDimConstraint='ArcLengthDimConstraint'
    SymmetryConstraint='SymmetryConstraint'
    CollinearConstraint='CollinearConstraint'
    TwoLineAngleDimConstraint='TwoLineAngleDimConstraint'
    ThreePointAngleDimConstraint='ThreePointAngleDimConstraint'
    OffsetDimConstraint='OffsetDimConstraint'
    GroundConstraint='GroundConstraint'
    HorizontalConstraint='HorizontalConstraint'
    VerticalConstraint='VerticalConstraint'
    EqualLengthConstraint='EqualLengthConstraint'
    ParallelConstraint='ParallelConstraint'
    PerpendicularConstraint='PerpendicularConstraint'
    EqualRadiusConstraint='EqualRadiusConstraint'
    TangentSketchConstraint='TangentSketchConstraint'
    OffsetConstraint='OffsetConstraint'
    ConcentricConstraint='ConcentricConstraint'
    MidpointConstraint='MidpointConstraint'
    CoincidentConstraint='CoincidentConstraint'
    HorizontalAlignConstraint='HorizontalAlignConstraint'
    VerticalAlignConstraint='VerticalAlignConstraint'
    TwoPointDistanceDimConstraint='TwoPointDistanceDimConstraint'
    RadiusDimConstraint='RadiusDimConstraint'
    DiameterDimConstraint='DiameterDimConstraint'
    Part='PartDocument';Assembly='AssemblyDocument';Drawing='DrawingDocument'
    ApprenticeDrawing='ApprenticeServerDrawingDocument';PartDefinition='PartComponentDefinition'
    AssemblyDefinition='AssemblyComponentDefinition';SheetDefinition='SheetMetalComponentDefinition'
    SheetFeatures='SheetMetalFeatures';Translator='TranslatorAddIn';ImportedGeneric='ImportedGenericComponentDefinition'
}
$com=Get-Content -LiteralPath (Join-Path $PSScriptRoot 'src/com.rs') -Raw -Encoding UTF8
$dispatch=[regex]::Match($com,'(?s)pub enum Dispatch\s*\{([^}]+)\}').Groups[1].Value
$ids=[regex]::Matches($dispatch,'(\w+)\s*=\s*0x([\da-fA-F_]+)')
if ($ids.Count -ne $interfaces.Count) {throw 'Unexpected Dispatch enum size'}
foreach($id in $ids) {
    $variant=$id.Groups[1].Value
    $type=$api.GetType("Inventor.$($interfaces[$variant])",$true)
    $mode=($type.CustomAttributes | Where-Object {$_.AttributeType.Name -eq 'InterfaceTypeAttribute'}).ConstructorArguments.Value
    if (!$type.IsInterface -or $mode -ne 2 -or $type.GUID.ToString('N') -ne $id.Groups[2].Value.Replace('_','')) {
        throw "Incorrect IDispatch interface for $variant"
    }
}
$sketchNative = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'src/modeling/freedom/native.rs') -Raw -Encoding UTF8
$decoders = [regex]::Matches($sketchNative,'(\d+)\s*=>\s*Dispatch::(\w+Constraint)')
if ($decoders.Count -ne 23) { throw 'Unexpected sketch constraint decoder count' }
$spatialNative=Get-Content -LiteralPath (Join-Path $PSScriptRoot 'src/modeling/freedom/spatial_dof/live.rs') -Raw -Encoding UTF8
$spatialDecoders=[regex]::Matches($spatialNative,'(\d+)\s*=>\s*Dispatch::(\w+Constraint3D)')
if($spatialDecoders.Count -ne 20){throw 'Unexpected 3D sketch decoder count'}
$decoders=@($decoders)+@($spatialDecoders)
foreach($rule in $decoders) {
    $enumName = "k$($rule.Groups[2].Value)Object"
    $enumValue = [int][enum]::Parse($api.GetType('Inventor.ObjectTypeEnum'),$enumName)
    if ([int]$rule.Groups[1].Value -ne $enumValue) {throw "Bad native constraint code $enumName"}
}
$ide=Get-Content -LiteralPath (Join-Path $PSScriptRoot 'src/modeling/automation/inputs.rs') -Raw -Encoding UTF8
$ideTypes=[regex]::Matches($ide,'(\d+)\s*=>\s*\(Dispatch::(Feature\w+Input),')
if($ideTypes.Count -ne 5){throw 'Unexpected iFeature input count'}
foreach($rule in $ideTypes){
    $typeName="ki$($rule.Groups[2].Value)Object"
    if([int][enum]::Parse($api.GetType('Inventor.ObjectTypeEnum'),$typeName) -ne [int]$rule.Groups[1].Value){throw "Bad iFeature input code $typeName"}
}
$flags='Vertex','SketchPoint','WorkPoint','GenericEdge','LinearEdge','CircularEdge','WorkAxis','GenericSketchCurve','LinearSketchCurve','CircularSketchCurve','EllipticalSketchCurve','SplineSketchCurve','PlanarFace','WorkPlane','GenericSurface','CylindricalSurface','ConicalSurface','SphericalSurface','ToroidalSurface'
for($bit=0;$bit -lt $flags.Count;$bit++){
    $flagName="kiFeatureEntityInputType$($flags[$bit])"
    if([int][enum]::Parse($api.GetType('Inventor.iFeatureEntityInputTypeEnum'),$flagName) -ne (1 -shl $bit)){throw "Bad entity flag $flagName"}
}
$names = [Collections.Generic.HashSet[string]]::new([StringComparer]::OrdinalIgnoreCase)
foreach ($type in $api.GetTypes()) {
    if (!$type.IsInterface) { continue }
    foreach ($method in $type.GetMethods()) { [void]$names.Add($method.Name) }
}
$ilogic = Get-Content -LiteralPath (Join-Path $Bin 'Autodesk.iLogic.Interfaces.xml') -Raw -Encoding UTF8
foreach ($found in [regex]::Matches($ilogic, '<member name="([MP]):Autodesk\.iLogic\.Interfaces\.(?:IiLogicAutomation|iLogicRule)\.(\w+)')) {
    $prefix = if ($found.Groups[1].Value -eq 'P') { 'get_' } else { '' }
    [void]$names.Add($prefix + $found.Groups[2].Value)
}
# A name may appear on a different interface. For these high-impact operations also check
# receiver, dispatch kind and arity explicitly.
if([int][enum]::Parse($api.GetType('Inventor.ObjectTypeEnum'),'kSketchControlPointSpline3DObject') -ne 84018432){throw "Unexpected control spline type"}
foreach($fit in @{Smooth=26369;Sweet=26370;ACAD=26371}.GetEnumerator()){
    if([int][enum]::Parse($api.GetType('Inventor.SplineFitMethodEnum'),"k$($fit.Key)SplineFit") -ne $fit.Value){throw "Unexpected fit enum"}
}
if([int][enum]::Parse($api.GetType('Inventor.ObjectTypeEnum'),'kSketchSpline3DObject') -ne 83939072){throw "Unexpected fit spline type"}
if([int][enum]::Parse($api.GetType('Inventor.ObjectTypeEnum'),'kSketchControlPointSplineObject') -ne 84017920){throw "Unexpected sketch control spline type"}
if([int][enum]::Parse($api.GetType('Inventor.ObjectTypeEnum'),'kSketchSplineObject') -ne 83899136){throw "Unexpected sketch fit spline type"}
if([int][Inventor.ObjectTypeEnum]::kUserParameterObject -ne 50349056 -or [int][Inventor.ParameterTypeEnum]::kUserParameter -ne 11524){throw 'Unexpected user length parameter type'}
$contracts = @(
    'PartDocument get_ActiveMaterial 0','PartDocument set_ActiveMaterial 1','PartDocument get_ActiveAppearance 0','PartDocument set_ActiveAppearance 1',
    'PartDocument get_AppearanceSourceType 0','PartDocument set_AppearanceSourceType 1','PartDocument get_MaterialAssets 0',
    'AssetsEnumerator get_Item 1','Asset get_Name 0','Asset get_DisplayName 0','Asset CopyTo 2','AssetLibraries get_Item 1',
    'AssetLibrary get_InternalName 0','AssetLibrary get_MaterialAssets 0','Parameters GetValueFromExpression 2',
    'View get_HWND 0','View get_Width 0','View get_Height 0','View get_Camera 0','View get_Document 0','Camera get_Eye 0',
    'Camera set_Eye 1','Camera get_Target 0','Camera set_Target 1','Camera get_UpVector 0','Camera set_UpVector 1','Camera get_Perspective 0',
    'Camera GetExtents 2','Camera SetExtents 2','Camera ApplyWithoutTransition 0','Camera ComputeWithMouseInput 4',
    'PartDocument get_ReferencingDocuments 0','PartDocument get_ReferencedDocuments 0','PartDocument get_IsModifiable 0',
    'PartDocument Save2 2','PartDocument Activate 0','PartDocument Close 1','Documents Open 2',
    'ModelParameter GetReferenceKey 2','ModelParameter get_Name 0','ModelParameter get_Expression 0',
    'HoleFeature get_IsOwnedByFeature 0','HoleFeature get_HoleType 0','ThroughAllExtent get_Direction 0',
    'ModelParameter get_ModelValue 0','SketchPoint get_Reference 0',
    'HoleFeature get_HoleCenterPoints 0','HoleFeature get_HealthStatus 0','HoleFeature get_Suppressed 0',
    'PlanarSketch GetReferenceKey 2','SketchPoint get_Geometry 0','SketchPoint GetReferenceKey 2',
    'UserParameter get_Type 0','UserParameter get_ParameterType 0','UserParameter get_Name 0',
    'UserParameter get_Units 0','UserParameter get_Dependents 0','UserParameter GetReferenceKey 2',
    'UserParameters get_Item 1','Parameters get_UserParameters 0','UnitsOfMeasure ConvertUnits 3',
    'SurfaceBody get_ConvexEdges 0','SurfaceBody get_ConcaveEdges 0',
    'FilletFeature get_AttributeSets 0','FilletFeature get_IsOwnedByFeature 0',
    'FilletFeature get_AutomaticEdgeChain 0','FilletFeature get_PreserveAllFeatures 0',
    'FilletFeature get_SmoothRadiusTransition 0','FilletFeature get_Parameters 0',
    'FilletConstantRadiusEdgeSet get_AllRounds 0','FilletConstantRadiusEdgeSet get_AllFillets 0',
    'AttributeSets get_Item 1','AttributeSet get_Item 1','AttributeSet get_Count 0',
    'Attribute get_Value 0','ModelParameter get_Dependents 0','ModelParameter get_DrivenBy 0',
    'UserParameter set_Comment 1','UserParameter get_Comment 0','UserParameter get_Value 0',
    'PartFeatures get_Count 0','PlanarSketch get_DimensionConstraints 0',
    'DimensionConstraint get_Parameter 0','DimensionConstraints get_Item 1',
    'ExtrudeFeature get_Operation 0','ExtrudeFeature get_Extent 0',
    'ExtrudeFeature get_TaperAngle 0','PlanarSketch get_PlanarEntity 0',
    'WorkPlanes AddByPlaneAndOffset 3','PlaneAndOffsetWorkPlaneDef get_Offset 0',
    'SketchArcs AddByCenterStartEndPoint 4','SketchArc get_CenterSketchPoint 0',
    'DistanceExtent get_Direction 0','DistanceExtent get_Distance 0',
    'Features get_ChamferFeatures 0','Features get_FilletFeatures 0',
    'Features get_MoveFaceFeatures 0','Features get_ClientFeatures 0',
    'ChamferFeature get_DefinitionType 0','ChamferFeature get_Definition 0',
    'DistanceChamferDef get_Distance 0','DistanceChamferDef get_CornerSetback 0',
    'TwoDistancesChamferDef get_DistanceOne 0','TwoDistancesChamferDef get_DistanceTwo 0',
    'DistanceAndAngleChamferDef get_Angle 0','FilletFeature get_FilletDefinition 0',
    'FilletDefinition get_EdgeSetCount 0','FilletDefinition get_EdgeSetItem 1',
    'FilletConstantRadiusEdgeSet get_Radius 0','FilletVariableRadiusEdgeSet get_StartRadius 0',
    'FilletVariableRadiusEdgeSet get_EndRadius 0','FilletVariableRadiusEdgeSet get_IntermediateRadiusCount 0',
    'MoveFaceFeature get_Definition 0','MoveFaceDefinition get_MoveFaceType 0',
    'MoveFaceDefinition get_MoveFaceTypeDefinition 0','FreeMoveDefinition get_Transformation 0',
    'MoveFaceDefinition set_AutomaticBlending 1','MoveFaceDefinition get_Faces 0',
    'ChamferFeature get_Participants 0','FilletFeature get_Participants 0','MoveFaceFeature get_Participants 0',
    'Features get_ThreadFeatures 0','ThreadFeatures Add 7','ThreadFeatures CreateStandardThreadInfo 5',
    'ThreadFeatures CreateTaperedThreadInfo 4','ThreadFeatures get_Count 0','ThreadFeature get_ThreadInfo 0',
    'ThreadFeature get_ThreadedFace 0','ThreadFeature get_StartEdge 0','ThreadFeature get_Participants 0',
    'ThreadFeature get_ThreadDepth 0','ThreadFeature get_ThreadOffset 0','ThreadFeature get_FullDepth 0',
    'ThreadFeature get_DirectionReversed 0','ThreadFeature set_DirectionReversed 1',
    'StandardThreadInfo get_ThreadDesignation 0','StandardThreadInfo get_ThreadTypeIdentifier 0',
    'StandardThreadInfo get_ThreadType 0','StandardThreadInfo get_Internal 0','StandardThreadInfo get_RightHanded 0',
    'StandardThreadInfo get_Class 0','StandardThreadInfo get_Pitch 0','StandardThreadInfo get_Metric 0',
    'Face get_ThreadInfos 0','FaceProxy get_ThreadInfos 0','StandardThreadInfo get_FullThreadDepth 0',
    'StandardThreadInfo get_ThreadBasePoints 0','StandardThreadInfo get_ThreadDirection 0',
    'TaperedThreadInfo get_ThreadBasePoints 0','TaperedThreadInfo get_ThreadDirection 0',
    'Features get_SketchDrivenPatternFeatures 0','SketchDrivenPatternFeatures CreateDefinition 4',
    'SketchDrivenPatternFeatures Add 1','SketchDrivenPatternDefinition set_ComputeType 1',
    'SketchDrivenPatternDefinition set_AffectedOccurrences 1','SketchDrivenPatternDefinition get_BasePoint 0',
    'SketchDrivenPatternDefinition get_Sketch 0','SketchDrivenPatternDefinition get_ParentFeatures 0',
    'SketchDrivenPatternDefinition get_ComputeType 0','SketchDrivenPatternFeature get_Definition 0',
    'SketchPoint Delete 0',
    'SketchPoint get_AttributeSets 0',
    'GroundConstraint get_AttributeSets 0',
    'RectangularPatternFeature Delete 3',
    'RectangularPatternFeature SetEndOfPart 1',
    'RectangularPatternFeature get_AttributeSets 0',
    'RectangularPatternFeature get_IsOwnedByFeature 0',
    'CircularPatternFeature Delete 3',
    'CircularPatternFeature SetEndOfPart 1',
    'CircularPatternFeature get_AttributeSets 0',
    'CircularPatternFeature get_IsOwnedByFeature 0',
    'SketchDrivenPatternFeature Delete 3',
    'SketchDrivenPatternFeature SetEndOfPart 1',
    'SketchDrivenPatternFeature get_AttributeSets 0',
    'SketchDrivenPatternFeature get_IsOwnedByFeature 0',
    'SketchDrivenPatternFeature get_PatternElements 0','SketchDrivenPatternFeature get_Participants 0',
    'SketchPoint get_HoleCenter 0',
    'Features get_RevolveFeatures 0','Features get_SweepFeatures 0','Features CreateSpecifiedPath 1',
    'RevolveFeatures AddFull 3','RevolveFeature get_Participants 0','RevolveFeature RemoveParticipant 1','RevolveFeature AddParticipant 1',
    'SweepFeatures CreateSweepDefinition 4','SweepFeatures Add 1','SweepDefinition set_ProfileOrientation 1',
    'SweepDefinition get_ProfileOrientation 0','SweepDefinition get_Path 0','SweepDefinition get_SweepType 0',
    'SweepDefinition get_GuideRail 0','SweepDefinition set_GuideRail 1','SweepDefinition get_ProfileScaling 0','SweepDefinition set_ProfileScaling 1',
    'SweepDefinition set_AffectedOccurrences 1','SweepFeature get_Definition 0','SweepFeature get_Operation 0',
    'AssemblyComponentDefinition GetEndOfFeaturesPosition 2','AssemblyComponentDefinition SetEndOfFeaturesToTopOrBottom 1',
    'SweepFeature Delete 3','SweepFeature SetEndOfPart 1','SweepFeature get_Parameters 0',
    'SweepFeature get_AttributeSets 0','SweepFeature get_IsOwnedByFeature 0','SweepFeatures AddUsingPath 5',
    'PlanarSketch get_Consumed 0','Features get_Item 1',
    'SweepFeature get_Profile 0','SweepFeature get_Participants 0','SweepFeature RemoveParticipant 1','SweepFeature AddParticipant 1',
    'PathEntity get_Curve 0','PathEntity get_CurveType 0',
    'PathEntity get_OpposedToSketchEntity 0','PathEntity get_SketchEntity 0','SketchPoint get_Geometry3d 0',
    'SketchArc get_Length 0','SketchLine get_Length 0','SketchArcs AddByThreePoints 3',
    'PartFeatures get_DecalFeatures 0',
    'PartFeatures get_MarkFeatures 0',
    'PartFeatures get_BendPartFeatures 0',
    'PartFeatures get_CoreCavityFeatures 0',
    'PartFeatures get_ClientFeatures 0',
    'BendPartFeatures Add 8',
    'BendPartFeature get_BendLine 0',
    'BendPartFeature get_BendPartType 0',
    'BendPartFeature get_InputOne 0',
    'BendPartFeature get_InputTwo 0',
    'BendPartFeature get_BendInSketchNormalDirection 0',
    'BendPartFeature get_BendSide 0',
    'BendPartFeature get_BendMinimum 0',
    'BendPartFeature set_BendSide 1',
    'BendPartFeature set_BendMinimum 1',
    'BendPartFeature set_BendInSketchNormalDirection 1',
    'PartDocument get_MarkStyles 0',
    'PartDocument get_ActiveMarkStyle 0',
    'MarkStyle get_Name 0',
    'MarkStyle get_InternalName 0',
    'MarkStyle get_MarkTextType 0',
    'MarkStyle get_MarkDepthType 0',
    'MarkStyle get_FrontLayerName 0',
    'MarkStyle get_BackLayerName 0',
    'MarkFeatures CreateMarkDefinition 2',
    'MarkFeatures Add 1',
    'MarkFeature get_Definition 0',
    'MarkFeature set_Definition 1',
    'MarkDefinition AddGeometrySet 2',
    'MarkDefinition MarkGeometrySetItem 1',
    'MarkDefinition get_MarkGeometrySetCount 0',
    'MarkGeometrySet get_Style 0',
    'MarkGeometrySet get_Geometries 0',
    'DecalFeatures Add 4',
    'DecalFeature set_Image 1',
    'DecalFeature set_WrapFace 1',
    'DecalFeature set_ChainFaces 1',
    'SketchImage get_Parent 0',
    'SketchImage get_Position 0',
    'SketchImage get_LinkedToFile 0',
    'SketchImage get_Width 0',
    'SketchImage set_Width 1',
    'DecalFeature get_Image 0',
    'DecalFeature get_Face 0',
    'DecalFeature get_WrapFace 0',
    'DecalFeature get_ChainFaces 0',
    'CoreCavityFeatures CreateDefinition 4',
    'CoreCavityFeatures Add 1',
    'CoreCavityDefinition get_PartBody 0',
    'CoreCavityDefinition get_WorkpieceBody 0',
    'CoreCavityDefinition get_RunoffSurfaces 0',
    'CoreCavityDefinition set_HolePatches 1',
    'CoreCavityDefinition set_Inserts 1',
    'CoreCavityDefinition get_Tolerance 0',
    'CoreCavityDefinition set_Tolerance 1',
    'CoreCavityFeature get_Definition 0',
    'CoreCavityFeature set_Definition 1',
    'CoreCavityDefinition Copy 0',
    'CoreCavityDefinition set_RunoffSurfaces 1',
    'CoreCavityDefinition set_PartBody 1',
    'CoreCavityDefinition set_WorkpieceBody 1',
    'CoreCavityDefinition get_PullDirection 0',
    'CoreCavityDefinition set_PullDirection 1',
    'CoreCavityDefinition get_Inserts 0',
    'CoreCavityDefinition get_HolePatches 0',
    'CoreCavityFeature get_Core 0',
    'CoreCavityFeature get_Cavity 0',
    'ClientFeatures CreateDefinition 4',
    'ClientFeatures Add 2',
    'ClientFeature get_ClientId 0',
    'ClientFeature get_Definition 0',
    'ClientFeatureDefinition get_ClientFeatureElements 0',
    'ClientFeatureDefinition get_FeatureInputs 0',
    'ClientFeatureDefinition get_FeatureType 0',
    'ClientFeatureElement get_Element 0',
    'PlanarSketch get_SketchSplines 0',
    'SketchSplines get_Count 0',
    'SketchSplines get_Item 1',
    'SketchSplines Add 2',
    'SketchSpline get_StartSketchPoint 0',
    'SketchSpline get_EndSketchPoint 0',
    'SketchSpline get_Construction 0',
    'SketchSpline set_Construction 1',
    'SketchSpline get_Reference 0',
    'SketchSpline get_ConstraintStatus 0',
    'SketchSpline get_Geometry 0',
    'SketchSpline get_Length 0',
    'PlanarSketch get_SketchControlPointSplines 0',
    'SketchControlPointSplines get_Count 0',
    'SketchControlPointSplines get_Item 1',
    'SketchControlPointSplines Add 1',
    'SketchControlPointSpline get_StartSketchPoint 0',
    'SketchControlPointSpline get_EndSketchPoint 0',
    'SketchControlPointSpline get_Construction 0',
    'SketchControlPointSpline set_Construction 1',
    'SketchControlPointSpline get_Reference 0',
    'SketchControlPointSpline get_ConstraintStatus 0',
    'SketchControlPointSpline get_Geometry 0',
    'SketchControlPointSpline get_Length 0',
    'SketchSpline get_FitPointCount 0',
    'SketchSpline get_Closed 0',
    'SketchSpline set_Closed 1',
    'SketchSpline get_FitMethod 0',
    'SketchSpline GetHandleStatus 1',
    'TransientGeometry CreateUnitVector2d 2','TransientGeometry CreateUnitVector 3',
    'SketchSpline GetHandle 1','SketchSpline SetHandleStatus 2',
    'SketchSplineHandle get_StartSketchPoint 0','SketchSplineHandle get_EndSketchPoint 0',
    'SketchSplineHandle get_Reference 0','SketchSplineHandle get_ConstraintStatus 0',
    'SketchSplineHandle3D get_StartSketchPoint 0','SketchSplineHandle3D get_EndSketchPoint 0',
    'SketchSplineHandle3D get_Reference 0','SketchSplineHandle3D get_ConstraintStatus 0',
    'SketchSplineHandle get_Spline 0','SketchSplineHandle get_FitPoint 0',
    'SketchSplineHandle get_Tangent 0','SketchSplineHandle set_Tangent 1',
    'SketchSplineHandle get_Weight 0','SketchSplineHandle set_Weight 1',
    'SketchSpline3D GetHandle 1','SketchSpline3D SetHandleStatus 2',
    'SketchSplineHandle3D get_Spline 0','SketchSplineHandle3D get_FitPoint 0',
    'SketchSplineHandle3D get_Tangent 0','SketchSplineHandle3D set_Tangent 1',
    'SketchSplineHandle3D get_Weight 0','SketchSplineHandle3D set_Weight 1',
    'TransientGeometry CreateBSplineCurveDefinition 0','TransientGeometry CreateBSplineCurve2dDefinition 0',
    'TransientGeometry CreateFittedBSplineCurve 1','TransientGeometry CreateFittedBSplineCurve2d 1',
    'BSplineCurveDefinition AddPoint 3','BSplineCurve2dDefinition AddPoint 3',
    'BSplineCurveDefinition set_FitMethod 1','BSplineCurve2dDefinition set_FitMethod 1',
    'SketchSpline InsertFitPoint 3','SketchSpline3D InsertFitPoint 3',
    'CoincidentConstraint3D get_EntityOne 0','CoincidentConstraint3D get_EntityTwo 0',
    'SketchSpline GetReferenceKey 2','SketchSpline3D GetReferenceKey 2',
    'SketchControlPointSpline InsertKnot 1','SketchControlPointSpline3D InsertKnot 1',
    'SketchControlPointSpline GetReferenceKey 2','SketchControlPointSpline3D GetReferenceKey 2',
    'SketchControlPointSpline get_Constraints 0','SketchControlPointSpline3D get_Constraints3D 0',
    'SketchPoint GetReferenceKey 2','SketchPoint3D GetReferenceKey 2',
    'SketchEntity GetReferenceKey 2','SketchEntity3D GetReferenceKey 2',
    'SketchEntity get_OwnedBy 0','SketchEntity3D get_OwnedBy 0',
    'DimensionConstraint GetReferenceKey 2','DimensionConstraint3D GetReferenceKey 2',
    'GeometricConstraint GetReferenceKey 2','GeometricConstraint3D GetReferenceKey 2',
    'SketchPoint get_AttachedEntities 0','SketchPoint3D get_AttachedEntities 0',
    'PlanarSketch get_HealthStatus 0','Sketch3D get_HealthStatus 0',
    'SketchControlPointSpline get_ControlPointCount 0',
    'SketchControlPointSpline get_ControlPolygonSide 1',
    'SketchControlPointSpline get_IsClosed 0',
    'SketchLine get_OwnedBy 0',
    'SketchEntitiesEnumerator get_Count 0',
    'SketchEntitiesEnumerator get_Item 1',
    'SplineFitPointConstraint get_Spline 0',
    'SplineFitPointConstraint get_Point 0',
    'BSplineCurve2d get_Evaluator 0',
    'Curve2dEvaluator GetParamExtents 2',
    'Curve2dEvaluator GetPointAtParam 2',
    'Sketch3D get_SketchSplines3D 0','SketchSplines3D Add 2','SketchSplines3D get_Count 0','SketchSplines3D get_Item 1',
    'SketchSpline3D get_FitPoint 1','SketchSpline3D get_FitPointCount 0','SketchSpline3D get_Closed 0','SketchSpline3D set_Closed 1',
    'SketchSpline3D get_Construction 0','SketchSpline3D set_Construction 1','SketchSpline3D get_Reference 0','SketchSpline3D GetHandleStatus 1',
    'SketchSpline3D get_ConstraintStatus 0','SketchSpline3D get_Length 0','SketchSpline3D get_FitMethod 0','SketchSpline3D get_Geometry 0',
    'SketchSpline3D get_StartSketchPoint 0','SketchSpline3D get_EndSketchPoint 0','SplineFitPointsConstraint3D get_Spline 0','SplineFitPointsConstraint3D get_Points 0',
    'Sketch3D get_Dependents 0','Sketch3D get_Consumed 0','Sketch3D get_IsOwnedByFeature 0','Sketch3D get_DeferUpdates 0',
    'SketchEntity3D get_AssociativeID 0','SketchEntity3D get_Construction 0','SketchEntity3D get_Reference 0','SketchEntity3D get_ReferencedEntity 0',
    'SketchPoint3D get_AssociativeID 0','PartFeature get_HealthStatus 0','PartFeature get_Suppressed 0',
    'DimensionConstraint3D get_Driven 0','DimensionConstraint3D get_Parameter 0','PartDocument Update2 1',
    'Sketch3D get_SketchEllipticalArcs3D 0','SketchEllipticalArcs3D get_Item 1','SketchEllipticalArcs3D get_Count 0',
    'EllipticalArc get_MajorAxis 0','EllipticalArc get_MinorAxis 0',
    'SketchEllipticalArc3D get_StartSketchPoint 0',
    'SketchEllipticalArc3D get_EndSketchPoint 0',
    'SketchEllipticalArc3D get_StartAngle 0',
    'SketchEllipticalArc3D get_SweepAngle 0',
    'SketchEllipticalArc3D get_Length 0',
    'SketchEllipticalArc3D get_CenterPoint 0',
    'SketchEllipticalArc3D get_MajorRadius 0',
    'SketchEllipticalArc3D get_MinorRadius 0',
    'SketchEllipticalArc3D get_MajorAxisVector 0',
    'SketchEllipticalArc3D get_ConstraintStatus 0',
    'SketchEllipticalArc3D get_Geometry 0',
    'SketchEllipticalArc3D get_Reference 0',
    'SketchEllipticalArc3D get_ReferencedEntity 0',
    'SketchEllipticalArc3D get_Construction 0',
    'SketchEllipticalArc3D set_Construction 1','SketchEllipticalArc3D set_Reference 1',
    'Sketch3D Include 1','Sketch3D get_SketchEllipses3D 0','SketchEllipses3D get_Item 1',
    'SketchEllipse3D get_ConstraintStatus 0','SketchEllipse3D get_Reference 0','SketchEllipse3D set_Reference 1',
    'SketchEllipse3D get_ReferencedEntity 0','SketchEllipse3D get_Construction 0','SketchEllipse3D set_Construction 1',
    'SketchEllipse3D get_CenterPoint 0','SketchEllipse3D get_Geometry 0','EllipseFull get_Normal 0',
    'SketchEllipse3D get_MajorAxisVector 0','SketchEllipse3D get_MajorRadius 0','SketchEllipse3D get_MinorRadius 0','SketchEllipse3D get_Area 0',
    'SketchCircles3D AddByCenterRadius 3','SketchArcs3D AddByCenterStartEndPoint 5',
    'SketchCircle3D get_CenterPoint 0','SketchArc3D get_CenterPoint 0',
    'SketchCircle3D get_ConstraintStatus 0','SketchArc3D get_ConstraintStatus 0',
    'SketchCircle3D get_Geometry 0','SketchArc3D get_Geometry 0',
    'SketchArc3D get_StartSketchPoint 0','SketchArc3D get_EndSketchPoint 0',
    'Circle get_Normal 0','Arc3d get_Normal 0','Arc3d get_SweepAngle 0',
    'SketchControlPointSpline3D get_Construction 0','SketchControlPointSpline3D set_Construction 1',
    'SketchControlPointSpline3D get_Geometry 0','BSplineCurve get_Evaluator 0',
    'SketchControlPointSpline3D get_StartSketchPoint 0','SketchControlPointSpline3D get_EndSketchPoint 0',
    'SketchLine3D get_Construction 0','SketchArc3D get_Construction 0','SketchEquationCurve3D get_Construction 0',
    'SketchFixedSpline3D get_Construction 0','SketchCircle3D get_Construction 0',
    'SketchLine3D get_OwnedBy 0','SketchEntities3DEnumerator get_Count 0','SketchEntities3DEnumerator get_Item 1',
    'SketchControlPointSpline3D get_ControlPoint 1','SketchControlPointSpline3D get_ControlPointCount 0',
    'SketchControlPointSpline3D get_ControlPolygonSide 1','SketchControlPointSpline3D get_IsClosed 0',
    'SketchControlPointSpline3D get_Length 0','SketchControlPointSpline3D get_Reference 0',
    'SketchControlPointSpline3D get_ConstraintStatus 0','SketchControlPointSplines3D Add 1',
    'SplineLengthDimConstraint3D get_Spline 0',
    'DimensionConstraints3D AddRadius 3','RadiusDimConstraint3D get_Entity 0',
    'GeometricConstraints3D AddTangent 3','TangentConstraint3D get_EntityOne 0','TangentConstraint3D get_EntityTwo 0',
    'BSplineCurve2d GetBSplineInfo 6','TransientGeometry CreateBSplineCurve 5','TransientGeometry CreateBSplineSurface 6','ControlDefinition Execute2 1',
    'Sketch3D get_SketchFixedSplines3D 0','SketchFixedSplines3D Add 3',
    'SketchFixedSpline3D get_Geometry 0','SketchFixedSpline get_Geometry 0',
    'SketchFixedSpline get_Geometry3d 0','SketchFixedSpline get_Length 0','SketchFixedSplines Add 3',
    'BSplineCurve2d GetBSplineData 3','SketchFixedSpline Edit 3','SketchFixedSpline3D Edit 3',
    'PartDocument get_AttributeManager 0','AttributeManager FindObjects 3','SketchFixedSpline get_Parent 0','SketchFixedSpline3D get_Parent 0',
    'SketchFixedSpline get_Type 0','SketchFixedSpline3D get_Type 0','Application get_CommandManager 0',
    'CommandManager get_ActiveCommand 0','Application get_ActiveEditObject 0','PartDocument get_DefaultCommand 0',
    'AttributeSets get_NameIsUsed 1','AttributeSet Delete 0',
    'SketchFixedSpline get_AttributeSets 0','SketchFixedSpline3D get_AttributeSets 0',
    'SketchFixedSpline set_Construction 1','SketchFixedSpline3D set_Construction 1',
    'SketchControlPointSpline get_AttributeSets 0','SketchControlPointSpline3D get_AttributeSets 0',
    'SketchFixedSpline3D get_IsDefinedByEdge 0','SketchFixedSpline get_StartSketchPoint 0','SketchFixedSpline get_EndSketchPoint 0',
    'SketchFixedSpline3D get_StartSketchPoint 0','SketchFixedSpline3D get_EndSketchPoint 0',
    'SketchFixedSpline get_Reference 0','SketchFixedSpline3D get_Reference 0',
    'SketchFixedSpline GetReferenceKey 2','SketchFixedSpline3D GetReferenceKey 2',
    'SketchPoint get_AttachedEntities 0','SketchPoint3D get_AttachedEntities 0',
    'PartComponentDefinition CreateFactory 0','PartDocument Save 0','PartDocument SaveAs 2',
    'PartComponentDefinition get_IsiPartFactory 0','PartComponentDefinition get_IsiPartMember 0',
    'PartComponentDefinition get_iPartFactory 0','PartComponentDefinition get_iPartMember 0',
    'SheetMetalComponentDefinition get_IsiPartFactory 0','SheetMetalComponentDefinition get_IsiPartMember 0',
    'iPartFactory CreateMember 1','iPartFactory CreateCustomMember 3','iPartFactory get_MemberCacheDir 0',
    'iPartFactory get_CustomFactory 0','iPartFactory get_TableColumns 0','iPartFactory get_TableRows 0',
    'ComponentOccurrence ChangeRowOfiPartMember 2','ComponentOccurrence get_IsiPartMember 0','ComponentOccurrence get_IsPatternElement 0',
    'ComponentOccurrence get_Adaptive 0','ComponentOccurrence get_BOMStructure 0','ComponentOccurrence get_Transformation 0',
    'Matrix get_Cell 2','iPartMember ChangeRow 2','iPartMember get_ParentFactory 0','iPartFactory get_Parent 0',
    'PartDocument get_ReferencingDocuments 0','ComponentOccurrences get_AllReferencedOccurrences 1',
    'AssemblyConstraint get_AffectedOccurrenceOne 0','AssemblyConstraint get_AffectedOccurrenceTwo 0','AssemblyConstraint get_HealthStatus 0',
    'AssemblyJoint get_AffectedOccurrenceOne 0','AssemblyJoint get_AffectedOccurrenceTwo 0','AssemblyJoint get_HealthStatus 0',
    'AssemblyComponentDefinition get_Joints 0','AssemblyComponentDefinition get_ModelGeometryVersion 0',
    'iPartTableRow Copy 1','iPartTableRow get_PartNameModifiable 0','iPartTableRow set_PartName 1',
    'iPartTableColumn get_CustomColumn 0','iPartTableRow get_PartName 0','iPartTableRow get_MemberName 0',
    'iPartTableCell get_CustomCell 0','iPartTableCell get_IsValid 0','iPartTableCell get_Value 0',
    'iPartTableCell get_CustomRangeMinimum 0','iPartTableCell get_CustomRangeMaximum 0','iPartTableCell get_CustomIncrement 0',
    'iPartMember get_Row 0','iPartMember get_CustomMember 0','iPartMember get_LinkedToFile 0',
    'iPartMember get_Parent 0','iPartMember get_HealthStatus 0','ComponentDefinition get_Document 0',
    'iFeatureInput get_EntityType 0','iFeatureInputs get_Item 1','iFeatureInput get_Type 0',
    'iFeatureVectorInput set_LineInput 1','iFeatureVectorInput set_FlipOption 1',
    'iFeatureSketchPlaneInput set_PlaneInput 1','iFeatureSketchPlaneInput set_FlipOption 1',
    'iFeatureSketchPlaneInput SetPosition 3','TransientGeometry CreateVector 3',
    'iFeatureWorkPlaneInput set_PlaneInput 1','iFeatureWorkPlaneInput set_FlipOption 1',
    'iFeatureEntityInput set_Entity 1','iFeatureParameterInput set_Expression 1',
    'iFeatureParameterInput get_DefaultExpression 0','iFeatureParameterInput get_LimitListCount 0',
    'iFeatureDefinition set_ActiveTableRow 1','iFeatureTableRow get_MemberName 0',
    'iFeatureParameterInput get_LimitType 0','iFeatureParameterInput LimitListExpressions 1',
    'iFeatureParameterInput LimitRangeExpressions 4','iFeatureParameterInput get_Parameter 0',
    'iFeature get_iFeatureTemplateDescriptor 0','iFeatureTemplateDescriptor get_InternalName 0',
    'iFeature get_iFeatureDefinition 0','iFeature get_Sketches 0','iFeature get_Parameters 0',
    'PlanarSketch get_Dependents 0','PlanarSketch get_OriginPointGeometry 0','PlanarSketch set_OriginPoint 1',
    'PlanarSketch get_SketchToModelTransform 0','PlanarSketch get_PlanarEntityGeometry 0',
    'Vertex GetReferenceKey 2',
    'Vertex get_Parent 0',
    'WorkPoint GetReferenceKey 2',
    'WorkAxis GetReferenceKey 2',
    'WorkPlane GetReferenceKey 2',
    'ModelParameter get_Units 0',
    'iFeatureTemplateDescriptor get_LastKnownSourceFileName 0',
    'UnitsOfMeasure CompatibleUnits 4',
    'UnitsOfMeasure GetLocaleCorrectedExpression 2',
    'WorkPoints AddFixed 2',
    'PointWorkPointDef get_Point 0','WorkPoint get_Definition 0','WorkPoint get_DefinitionType 0',
    'WorkPoint get_HealthStatus 0','Vertex get_Faces 0','Vertex get_Point 0',
    'FilletDefinition AddVariableRadiusEdgeSet 3','FilletVariableRadiusEdgeSet AddIntermediateRadius 3',
    'FilletConstantRadiusEdgeSet set_ContinuityType 1','FilletVariableRadiusEdgeSet set_ContinuityType 1',
    'FilletDefinition get_SetbackVertexItem 1','FilletDefinition get_SetbackVertexCount 0',
    'FilletSetbackVertex get_Vertex 0','FilletSetbackVertex get_SetbackCount 0',
    'FilletSetbackVertex get_SetbackItem 1','FilletSetbackVertex set_UseSetbacks 1',
    'FilletSetbackVertex set_MinimalSetback 1','FilletSetback set_Setback 1','FilletSetback get_Setback 0','FilletSetback get_Edge 0',
    'Face get_TransientKey 0','UnitsOfMeasure GetValueFromExpression 2',
    'Edge get_TangentiallyConnectedEdges 0','Vertex get_TransientKey 0',
    'Face get_EdgeLoops 0','EdgeLoops get_Item 1','EdgeLoops get_Count 0',
    'EdgeLoop get_IsOuterEdgeLoop 0','EdgeLoop get_Edges 0','Edge get_EdgeUses 0',
    'EdgeUses get_Count 0','Edge get_StartVertex 0','Edge get_StopVertex 0',
    'Edge get_GeometryType 0','Edge get_TransientKey 0','SurfaceBody get_IsSolid 0',
    'NonParametricBaseFeature get_IsOwnedByFeature 0','NonParametricBaseFeature get_IsSolid 0',
    'NonParametricBaseFeature get_IsAssociative 0','NonParametricBaseFeature get_IsComposite 0',
    'NonParametricBaseFeature get_SurfaceBodies 0','PartFeatures get_NonParametricBaseFeatures 0',
    'FaceShell get_IsClosed 0','KnitFeatures Add 3','DeleteFaceFeatures Add 2',
    'BoundaryPatchLoops Add 1','BoundaryPatchLoops get_Count 0','BoundaryPatchLoop SetBoundaryCondition 2',
    'BoundaryPatchLoop GetBoundaryCondition 1','BoundaryPatchDefinition get_BoundaryPatchLoops 0',
    'BoundaryPatchFeatures CreateBoundaryPatchDefinition 0','BoundaryPatchFeatures Add 1',
    'BoundaryPatchFeature get_Definition 0','BoundaryPatchFeature get_SurfaceBodies 0',
    'BoundaryPatchFeature get_HealthStatus 0','SketchLine3D get_Length 0','Sketches3D Add 0',
    'Sketch3D set_Visible 1','Sketch3D set_Name 1',
    'Sketch3D get_SketchPoints3D 0','Sketch3D get_SketchLines3D 0',
    'Sketch3D get_GeometricConstraints3D 0','Sketch3D Solve 0','Sketch3D get_HealthStatus 0',
    'SketchLines3D AddByTwoPoints 4','SketchPoints3D Add 2',
    'SketchPoint3D ConnectTo 1','SketchPoint3D get_Geometry 0',
    'SketchPoint3D get_ConstraintStatus 0','SketchLine3D get_ConstraintStatus 0',
    'SketchLine3D get_StartSketchPoint 0','SketchLine3D get_EndSketchPoint 0',
    'DimensionConstraints3D AddLineLength 3','DimensionConstraints3D AddTwoPointDistance 4',
    'DimensionConstraints3D AddTwoLineAngle 4','DimensionConstraints3D AddPointAndPlaneDistance 4',
    'GeometricConstraints3D AddGround 1','GeometricConstraints3D AddParallel 4',
    'GeometricConstraints3D AddPerpendicular 4','GeometricConstraints3D AddCollinear 4',
    'GeometricConstraints3D AddMidpoint 2','GeometricConstraints3D AddCoincident 2','GeometricConstraints3D AddEqual 2',
    'GeometricConstraints3D AddParallelToXAxis 1','GeometricConstraints3D AddParallelToYAxis 1','GeometricConstraints3D AddParallelToZAxis 1',
    'GeometricConstraints3D AddParallelToXYPlane 1','GeometricConstraints3D AddParallelToXZPlane 1','GeometricConstraints3D AddParallelToYZPlane 1',
    'PlanarSketch set_PlanarEntity 1','Face GetReferenceKey 2','Edge GetReferenceKey 2',
    'PlanarSketch get_Dependents 0',
    'PlanarSketch get_PlanarEntity 0',
    'PlanarSketch get_DimensionConstraints 0',
    'PlanarSketch get_SketchEntities 0',
    'Sketch3D get_Dependents 0',
    'Sketch3D get_DimensionConstraints3D 0',
    'Sketch3D get_SketchEntities3D 0',
    'PartFeature get_Parameters 0',
    'ReferenceParameter get_Dependents 0','ReferenceParameter get_Type 0',
    'ReferenceParameter get_DrivenBy 0',
    'Parameter get_DrivenBy 0',
    'Parameter get_Dependents 0',
    'Parameter get_HealthStatus 0',
    'Parameter get_ParameterType 0',
    'UserCoordinateSystem get_Origin 0',
    'UserCoordinateSystem get_XAxis 0',
    'UserCoordinateSystem get_YAxis 0',
    'UserCoordinateSystem get_ZAxis 0',
    'UserCoordinateSystem get_XYPlane 0',
    'UserCoordinateSystem get_XZPlane 0',
    'UserCoordinateSystem get_YZPlane 0',
    'SketchEntity get_Reference 0',
    'SketchEntity get_ReferencedEntity 0',
    'SketchEntity get_Parent 0',
    'SketchEntity3D get_Reference 0',
    'SketchEntity3D get_ReferencedEntity 0',
    'SketchEntity3D get_Parent 0',
    'DimensionConstraint get_Parameter 0',
    'DimensionConstraint3D get_Parameter 0',
    'Face get_CreatedByFeature 0',
    'Edge get_Faces 0',
    'Documents get_ItemByName 1','ApprenticeServerDocument get_File 0','PartDocument get_File 0',
    'AssemblyDocument get_File 0','DrawingDocument get_File 0','File get_ReferencedFileDescriptors 0',
    'File get_InternalName 0','File get_FullFileName 0','File get_RevisionId 0',
    'FileDescriptorsEnumerator get_Item 1','FileDescriptorsEnumerator get_Count 0',
    'FileDescriptor get_FullFileName 0','FileDescriptor get_ReferencedFile 0','FileDescriptor get_ReferencedFileType 0',
    'FileDescriptor get_ReferenceMissing 0','FileDescriptor get_ReferenceDisabled 0','FileDescriptor get_ResolvedFullFileName 0',
    'FileDescriptor get_ReferencedFileInternalName 0','FileDescriptor get_ReferenceInternalNameDifferent 0','FileDescriptor get_ReferenceLocationDifferent 0',
    'FilletFeature get_RollAlongSharpEdges 0','FilletFeature get_RollingBallWherePossible 0',
    'FilletConstantRadiusEdgeSet get_InvertedFillet 0','FilletConstantRadiusEdgeSet set_InvertedFillet 1',
    'ChamferFeature get_AutomaticEdgeChain 0','ChamferFeature get_PreserveAllFeatures 0','ChamferFeature get_IsOwnedByFeature 0','HoleFeature set_ExtendStart 1',
    'FileDescriptor ReplaceReference 1','EdgeProxy get_NativeObject 0','EdgeProxy get_ContainingOccurrence 0',
    'AssemblyComponentDefinition get_Sketches 0','SketchLine get_ReferencedEntity 0','SketchCircle get_ReferencedEntity 0',
    'SurfaceBody get_Visible 0','PartComponentDefinition get_ModelGeometryVersion 0',
    'SurfaceBody get_ComponentDefinition 0','PartComponentDefinition get_Document 0','SketchEntitiesEnumerator get_Item 1',
    'HoleFeature get_PlacementType 0','FilletConstantRadiusEdgeSet get_ContinuityType 0','FilletSetbackVertex get_UseSetbacks 0',
    'FilletFeature SetEndOfPart 1','PartComponentDefinition SetEndOfPartToTopOrBottom 1',
    'WorkAxes AddByLineAndPoint 3','WorkPlanes AddByLineAndPoint 3','WorkPlane SetByTwoLines 2',
    'WorkAxis get_Construction 0','WorkPlane get_Construction 0','WorkPlane get_IsCoordinateSystemElement 0',
    'LineAndPointWorkPlaneDef get_Line 0','LineAndPointWorkPlaneDef get_Point 0',
    'LineAndPointWorkAxisDef get_Line 0','LineAndPointWorkAxisDef get_Point 0',
    'TwoLinesWorkPlaneDef get_Line1 0','TwoLinesWorkPlaneDef get_Line2 0',
    'LineSegment get_StartPoint 0','LineSegment get_Direction 0','Vertex get_Point 0',
    'WorkPlane SetFixed 3','WorkPlane get_DefinitionType 0','AssemblyWorkPlaneDef get_Constraints 0',
    'AssemblyWorkPlaneDef get_OriginPoint 0','AssemblyWorkPlaneDef get_XAxis 0','AssemblyWorkPlaneDef get_YAxis 0',
    'RegionProperties get_Centroid 0','RevolveFeature get_AxisEntity 0','RevolveFeature get_Profile 0',
    'WorkPlane get_DrivenBy 0',
    'WorkPlane get_Dependents 0',
    'WorkAxis get_DrivenBy 0',
    'WorkAxis get_Dependents 0',
    'WorkPoint get_DrivenBy 0',
    'WorkPoint get_Dependents 0',
    'PartComponentDefinition get_UserCoordinateSystems 0',
    'PartComponentDefinition get_Sketches3D 0',
    'PlanarSketch get_IsOwnedByFeature 0',
    'PlanarSketch get_OwnedBy 0',
    'Sketch3D get_IsOwnedByFeature 0',
    'Sketch3D get_OwnedBy 0',
    'WorkPlane get_IsOwnedByFeature 0',
    'WorkPlane get_OwnedBy 0',
    'WorkAxis get_IsOwnedByFeature 0',
    'WorkAxis get_OwnedBy 0',
    'WorkPoint get_IsOwnedByFeature 0',
    'WorkPoint get_OwnedBy 0',
    'PartFeature get_IsOwnedByFeature 0',
    'PartFeature get_OwnedBy 0',
    'UserCoordinateSystem get_IsOwnedByFeature 0',
    'UserCoordinateSystem get_OwnedBy 0',
    'ProfilePath get_TextBoxPath 0','TranslatorAddIn get_HasSaveCopyAsOptions 3',
    'TranslatorAddIn SaveCopyAs 4','RectangularPatternFeatures CreateDefinition 6',
    'PartComponentDefinition CreateGeometryIntent 2','CurveEvaluator GetLengthAtParam 3','CurveEvaluator GetStrokes 5',
    'CurveEvaluator GetParamAtLength 3','CurveEvaluator GetTangent 2',
    'File get_AllReferencedFiles 0','FilesEnumerator get_Count 0','FilesEnumerator get_Item 1',
    'AssemblyComponentDefinition get_ModelStates 0','ModelStates get_ActiveModelState 0',
    'ModelStates get_MemberEditScope 0','ModelStates set_MemberEditScope 1',
    'ModelState Activate 0','ModelState get_ModelStateType 0','ComponentOccurrence get_IsSubstituteOccurrence 0',
    'ComponentOccurrence get_ActiveModelState 0','ComponentOccurrence set_ActiveModelState 1',
    'ComponentOccurrence get_Flexible 0','ComponentOccurrence set_Flexible 1','ComponentOccurrence set_Transformation 1',
    'ComponentOccurrenceProxy get_ActiveModelState 0','ComponentOccurrenceProxy get_Flexible 0',
    'WorkPlane GetPosition 3',
    'ComponentOccurrenceProxy GetDegreesOfFreedom 5','ComponentOccurrenceProxy set_Transformation 1',
    'AssemblyComponentDefinition AnalyzeInterference 2','InterferenceResult get_OccurrenceOne 0',
    'InterferenceResult get_OccurrenceTwo 0','InterferenceResult get_Volume 0',
    'ComponentOccurrence GetDegreesOfFreedom 5','ComponentOccurrenceProxy get_SubOccurrences 0',
    'Profiles AddForSolid 3','Profile get_Item 1','Profile get_Count 0','Profile get_RegionProperties 0',
    'ProfilePath get_Closed 0','ProfilePath get_AddsMaterial 0','ProfilePath get_Item 1',
    'ProfilePath Delete 0','PlanarSketch AddByProjectingEntity 1','PlanarSketch UpdateProfiles 0',
    'PlanarSketch get_Consumed 0','ExtrudeFeature get_Profile 0','ExtrudeFeature set_Profile 1',
    'ExtrudeFeature get_TaperAngle 0','ExtrudeFeature get_IsTwoDirectional 0','ExtrudeFeature get_Operation 0',
    'ProfilePath get_Count 0','ProfileEntity get_SketchEntity 0','RegionProperties get_Area 0',
    'AssemblyComponentDefinition get_Features 0','AssemblyComponentDefinition get_Sketches 0','AssemblyComponentDefinition get_WorkPlanes 0',
    'WorkAxes AddFixed 3',
    'WorkPlane get_Plane 0',
    'MirrorFeature get_MirrorPlaneEntity 0',
    'Matrix get_Translation 0',
    'FeaturePatternElements get_Count 0','FeaturePatternElement GetReferenceKey 2','FeaturePatternElement get_Faces 0',
    'FreeformFeature get_IsInEditMode 0','FreeformFeature set_IsInEditMode 1',
    'PartFeatures get_RuleFilletFeatures 0','PartFeatures get_FreeformFeatures 0',
    'SurfaceBody get_IsPointInside 2','SurfaceBody FindUsingRay 6',
    'BSplineSurface GetBSplineInfo 8','SurfaceEvaluator get_IsParamOnFace 1',
    'BSplineSurface GetBSplineData 4','FaceProxy get_InternalName 0','Face get_InternalName 0',
    'FeaturePatternElements get_Item 1',
    'FeaturePatternElement get_Transform 0',
    'FeaturePatternElement get_Suppressed 0',
    'FeaturePatternElement set_Suppressed 1',
    'Features get_RectangularPatternFeatures 0',
    'RectangularPatternFeatures AddByDefinition 1',
    'RectangularPatternFeature get_ParentFeatures 0',
    'RectangularPatternFeature get_Participants 0',
    'RectangularPatternFeature AddParticipant 1',
    'RectangularPatternFeature RemoveParticipant 1',
    'RectangularPatternFeature get_ComputeType 0',
    'RectangularPatternFeature get_PatternElements 0',
    'RectangularPatternFeatureDefinition set_ComputeType 1',
    'Features get_CircularPatternFeatures 0',
    'CircularPatternFeatures AddByDefinition 1','CircularPatternFeatures Add 7',
    'CircularPatternFeatures CreateDefinition 6',
    'RectangularPatternFeature get_XCount 0',
    'RectangularPatternFeature get_XSpacing 0',
    'RectangularPatternFeature get_YCount 0',
    'RectangularPatternFeature get_YSpacing 0',
    'RectangularPatternFeature get_XDirectionMidPlanePattern 0',
    'RectangularPatternFeature get_YDirectionMidPlanePattern 0',
    'RectangularPatternFeature get_XDirectionSpacingType 0',
    'RectangularPatternFeature get_YDirectionSpacingType 0',
    'RectangularPatternFeature get_NaturalXDirection 0',
    'RectangularPatternFeature get_NaturalYDirection 0',
    'RectangularPatternFeature get_XDirectionEntity 0',
    'RectangularPatternFeature get_YDirectionEntity 0',
    'CircularPatternFeature get_Count 0',
    'CircularPatternFeature get_Angle 0',
    'CircularPatternFeature get_NaturalAxisDirection 0',
    'CircularPatternFeature get_MidPlanePattern 0',
    'CircularPatternFeature get_FitWithinAngle 0',
    'CircularPatternFeature get_AxisEntity 0',
    'SketchPoint get_Constraints 0',
    'HoleFeature get_Sketch 0',
    'HoleFeature get_ExtendStart 0',
    'SketchDrivenPatternFeatures get_Item 1',
    'RectangularPatternFeatures get_Item 1',
    'CircularPatternFeatures get_Item 1',
    'CircularPatternFeature get_ParentFeatures 0',
    'CircularPatternFeature get_Participants 0',
    'CircularPatternFeature AddParticipant 1',
    'CircularPatternFeature RemoveParticipant 1',
    'CircularPatternFeature get_ComputeType 0',
    'CircularPatternFeature get_PatternElements 0',
    'CircularPatternFeatureDefinition set_ComputeType 1',
    'Features get_MirrorFeatures 0',
    'MirrorFeatures AddByDefinition 1',
    'MirrorFeatures CreateDefinition 3',
    'MirrorFeature get_ParentFeatures 0',
    'MirrorFeature get_Participants 0',
    'MirrorFeature AddParticipant 1',
    'MirrorFeature RemoveParticipant 1',
    'MirrorFeature get_ComputeType 0',
    'RectangularPatternFeatureDefinition set_YDirectionEntity 1',
    'RectangularPatternFeatureDefinition set_NaturalYDirection 1',
    'RectangularPatternFeatureDefinition set_YCount 1',
    'RectangularPatternFeatureDefinition set_YSpacing 1',
    'Features get_HoleFeatures 0','Features get_ExtrudeFeatures 0','WorkPlanes AddFixed 4',
    'PlanarSketch ModelToSketchSpace 1','PlanarSketch SketchToModelSpace 1','SketchPoints Add 2',
    'HoleFeatures get_Item 1','SurfaceBody get_PreciseRangeBox 0','Arc3d get_Center 0','Arc3d get_Radius 0',
    'HoleFeatures CreateSketchPlacementDefinition 1','HoleFeatures AddDrilledByDistanceExtent 6','HoleFeatures AddDrilledByThroughAllExtent 3',
    'ExtrudeFeatures AddByDistanceExtent 5','ExtrudeFeatures AddByThroughAllExtent 4',
    'HoleFeatures AddCBoreByDistanceExtent 8','HoleFeatures AddCBoreByThroughAllExtent 5',
    'HoleFeatures AddCSinkByDistanceExtent 8','HoleFeatures AddCSinkByThroughAllExtent 5',
    'HoleFeatures AddSpotFaceByDistanceExtent 8','HoleFeatures AddSpotFaceByThroughAllExtent 5',
    'FaceProxy get_ContainingOccurrence 0','FaceProxy get_Geometry 0','FaceProxy get_SurfaceType 0','FaceProxy CalculateFacets 6',
    'FaceProxy get_PointOnFace 0','FaceProxy get_Evaluator 0','Plane get_RootPoint 0','Plane get_Normal 0',
    'HoleFeatures AddDrilledByToFaceExtent 6','HoleFeatures AddCBoreByToFaceExtent 8',
    'HoleFeatures AddCSinkByToFaceExtent 8','HoleFeatures AddSpotFaceByToFaceExtent 8',
    'ExtrudeFeatures AddByToExtent 5','ExtrudeFeature get_ExtentType 0','ExtrudeFeature get_Extent 0',
    'HoleFeature get_ExtentType 0','ToExtent get_ToEntity 0','ToExtent get_ToFace 0','ToExtent get_ExtendToFace 0',
    'ToExtent get_MinimumSolution 0','EdgeProxy get_Faces 0','FaceProxy get_NativeObject 0',
    'HoleFeature get_Extent 0','DistanceExtent get_Distance 0','HoleFeature get_FlatBottom 0','HoleFeature get_BottomTipAngle 0',
    'ComponentOccurrenceProxy CreateGeometryProxy 2','WorkPlaneProxy get_ContainingOccurrence 0','WorkPlaneProxy get_Plane 0',
    'WorkPlaneProxy get_NativeObject 0','WorkPlane get_Plane 0','WorkPlane get_Name 0','WorkPlane get_HealthStatus 0',
    'WorkPlanes get_Item 1','WorkPlanes get_Count 0','WorkPlanes AddFixed 4','AssemblyComponentDefinition get_WorkPlanes 0',
    'PartComponentDefinition get_WorkPlanes 0','ComponentOccurrenceProxy get_Definition 0',
    'ComponentOccurrence get_OccurrencePath 0','ComponentOccurrenceProxy get_OccurrencePath 0',
    'ComponentOccurrence get_SubOccurrences 0','ComponentOccurrenceProxy get_SubOccurrences 0',
    'ComponentOccurrenceProxy get_SurfaceBodies 0','ComponentOccurrenceProxy get_Transformation 0',
    'ComponentOccurrenceProxy get_DefinitionDocumentType 0','ComponentOccurrenceProxy get_ReferencedDocumentDescriptor 0',
    'ComponentOccurrenceProxy get_Grounded 0','ComponentOccurrenceProxy get_BOMStructure 0',
    'ComponentOccurrencesEnumerator get_Item 1','ComponentOccurrencesEnumerator get_Count 0',
    'AssemblyComponentDefinition get_Document 0','AssemblyDocument get_ModelingSettings 0','ModelingSettings get_TappedHoleDiameter 0',
    'Face get_Edges 0','Face get_PointOnFace 0','Face get_Evaluator 0','Circle get_Center 0',
    'Circle get_Radius 0','Cylinder get_BasePoint 0','Cylinder get_AxisVector 0',
    'BSplineSurface get_Evaluator 0','SurfaceEvaluator GetPointAtParam 2',
    'SurfaceEvaluator GetFirstDerivatives 3','SurfaceEvaluator GetSecondDerivatives 4',
    'SurfaceEvaluator get_Area 0','SurfaceEvaluator GetNormal 2',
    'HoleFeatures CreateTaperedTapInfo 3','TaperedThreadInfo get_ThreadTypeIdentifier 0',
    'TaperedThreadInfo get_ThreadType 0','TaperedThreadInfo get_ThreadDesignation 0','TaperedThreadInfo get_Metric 0',
    'TaperedThreadInfo get_Internal 0','TaperedThreadInfo get_RightHanded 0','TaperedThreadInfo get_Pitch 0',
    'TaperedThreadInfo get_TapDrillDiameter 0','TaperedThreadInfo get_OutsidePipeDiameter 0',
    'TaperedThreadInfo get_EngagementLength 0','TaperedThreadInfo get_WrenchMakeupLength 0',
    'TaperedThreadInfo get_FullThreadDepth 0','Cone get_HalfAngle 0','Features get_Count 0',
    'HoleFeatures CreateTapInfo 6','HoleFeatures CreateClearanceInfo 4','HoleFeature get_Tapped 0','HoleFeature get_TapInfo 0','HoleFeature set_TapInfo 1','HoleFeature get_Faces 0',
    'HoleTapInfo get_ThreadTypeIdentifier 0','HoleTapInfo get_ThreadType 0','HoleTapInfo get_ThreadDesignation 0','HoleTapInfo get_Class 0',
    'HoleTapInfo get_Metric 0','HoleTapInfo get_RightHanded 0','HoleTapInfo get_FullTapDepth 0','HoleTapInfo get_ThreadDepth 0',
    'HoleFeature get_SideFaces 0','Cylinder get_Radius 0','HoleFeature get_IsClearanceHole 0',
    'HoleFeature set_ClearanceInfo 1','HoleFeature get_ClearanceInfo 0','HoleClearanceInfo get_FastenerStandard 0',
    'HoleClearanceInfo get_FastenerType 0','HoleClearanceInfo get_FastenerSize 0','HoleClearanceInfo get_FastenerFitType 0',
    'HoleFeature get_HoleDiameter 0','HoleFeature get_CBoreDiameter 0','HoleFeature get_CBoreDepth 0',
    'HoleFeature get_CSinkDiameter 0','HoleFeature get_CSinkAngle 0','HoleFeature get_SpotFaceDiameter 0','HoleFeature get_SpotFaceDepth 0',
    'HoleFeature get_Participants 0','HoleFeature AddParticipant 1','HoleFeature RemoveParticipant 1',
    'ExtrudeFeature get_Participants 0','ExtrudeFeature AddParticipant 1','ExtrudeFeature RemoveParticipant 1',
    'AssemblyConstraints AddRotateTranslateConstraint 6','AssemblyConstraints AddRotateRotateConstraint 6',
    'FlatBendResult SetBendOrder 2','FlatBendResult GetBendOrder 2',
    'FoldFeatures CreateFoldDefinition 2','PunchToolFeatures Add 4',
    'CornerFeatures CreateCornerDefinition 2',
    'CornerFeatures Add 1',
    'CornerFeature get_Definition 0',
    'CornerFeature get_Faces 0',
    'CornerDefinition get_GapWidth 0',
    'CornerDefinition get_CornerType 0',
    'CornerDefinition get_CornerDefinitionType 0',
    'CornerDefinition get_PercentOverlap 0',
    'CornerDefinition set_CornerType 1',
    'CornerDefinition set_CornerDefinitionType 1',
    'CornerDefinition set_GapWidth 1',
    'CornerDefinition set_PercentOverlap 1',
    'CornerDefinition set_AlignedCornerExtension 1',
    'CornerDefinition get_IsRippedCorner 0',
    'CornerDefinition get_Edges 0',
    'CornerRoundFeatures CreateCornerRoundDefinition 2',
    'CornerRoundFeatures Add 1',
    'CornerRoundDefinition AddEdgeSet 2',
    'CornerRoundDefinition get_EdgeSetCount 0',
    'CornerRoundDefinition get_EdgeSetItem 1',
    'CornerRoundEdgeSet get_Edges 0',
    'CornerChamferFeatures CreateCornerChamferDefinition 2',
    'CornerChamferFeatures Add 1',
    'CornerChamferDefinition SetDistanceAndAngle 4',
    'CornerChamferDefinition SetTwoDistances 4',
    'CornerChamferDefinition get_CornerEdges 0',
    'RipFeatures CreateRipDefinition 1',
    'RipFeatures Add 1',
    'RipDefinition SetSinglePointRipType 4',
    'RipDefinition SetPointToPointRipType 5',
    'RipDefinition SetFaceExtentsRipType 1',
    'RipDefinition get_RipFace 0',
    'RipDefinition get_RipType 0',
    'RipFeature get_Definition 0',
    'RipFeature get_Faces 0',
    'RipDefinition get_RipTypeDefinition 0',
    'PointToPointRipTypeDef get_PointOne 0',
    'PointToPointRipTypeDef set_PointOne 1',
    'PointToPointRipTypeDef get_PointTwo 0',
    'PointToPointRipTypeDef set_PointTwo 1',
    'PointToPointRipTypeDef get_GapSize 0',
    'PointToPointRipTypeDef get_GapSide 0',
    'PointToPointRipTypeDef set_GapSide 1',
    'LoftedFlangeFeatures CreateLoftedFlangeDefinition 2',
    'LoftedFlangeFeatures Add 1',
    'LoftedFlangeFeature get_Definition 0',
    'LoftedFlangeFeature set_Definition 1',
    'LoftedFlangeFeature get_Faces 0',
    'LoftedFlangeDefinition Copy 0',
    'LoftedFlangeDefinition get_ProfileOne 0',
    'LoftedFlangeDefinition set_ProfileOne 1',
    'LoftedFlangeDefinition get_ProfileTwo 0',
    'LoftedFlangeDefinition set_ProfileTwo 1',
    'LoftedFlangeDefinition SetOutputType 2',
    'LoftedFlangeDefinition set_BendRadius 1',
    'LoftedFlangeDefinition set_Operation 1',
    'LoftedFlangeDefinition set_AffectedBodies 1',
    'LoftedFlangeDefinition set_Converge 1',
    'LoftedFlangeDefinition set_ExtentDirection 1',
    'LoftedFlangeDefinition get_OutputType 0',
    'SheetMetalFeatures get_CornerFeatures 0',
    'SheetMetalFeatures get_CornerRoundFeatures 0',
    'SheetMetalFeatures get_CornerChamferFeatures 0',
    'SheetMetalFeatures get_RipFeatures 0',
    'SheetMetalFeatures get_LoftedFlangeFeatures 0',
    'ContourFlangeDefinition SetDistanceExtent 2','HemDefinition SetSingleHemType 2',
    'SurfaceEvaluator GetCurvatures 4','SurfaceBody CalculateFacets 6',
    'GeneralDimensions GetRetrievableDimensions 2','GeneralDimensions Retrieve 2',
    'DrawingDimensions Arrange 2','DrawingStandardStyle get_FirstAngleProjection 0',
    'DrawingViews AddBaseView 8','DrawingViews AddProjectedView 4',
    'DrawingDimension get_Tolerance 0','DrawingDimension set_TolerancePrecision 1',
    'DimensionText get_RangeBox 0','DrawingView get_IsUpdateComplete 0',
    'GeneralDimensions AddLinear 7','GeneralDimensions AddDiameter 7','GeneralDimensions AddRadius 7',
    'DrawingView ModelToSheetSpace 1','DrawingCurve get_MidPoint 0','DrawingCurveSegment get_HiddenLine 0',
    'DrawingDimension get_DimensionLine 0','DimensionText set_Origin 1','GeneralNote set_Position 1',
    'LeaderNote set_Position 1','Leader get_RootNode 0','LeaderNode get_ChildNodes 0','LeaderNode get_Position 0',
    'FeatureControlFrames CreateFeatureControlFrameRows 0','FeatureControlFrameRows Add 6',
    'FeatureControlFrames Add 7','FeatureControlFrame get_DatumIdentifier 0',
    'Tolerance SetToFits 3','Tolerance get_HoleTolerance 0','Tolerance get_ShaftTolerance 0',
    'Tolerance SetToDefault 0','Tolerance SetToDeviation 2','Tolerance SetToSymmetric 1',
    'Tolerance SetToBasic 0','Tolerance SetToReference 0',
    'HorizontalConstraint get_Entity 0','VerticalConstraint get_Entity 0','GroundConstraint get_Entity 0',
    'ParallelConstraint get_EntityOne 0','ParallelConstraint get_EntityTwo 0',
    'PerpendicularConstraint get_EntityOne 0','PerpendicularConstraint get_EntityTwo 0',
    'EqualLengthConstraint get_LineOne 0','EqualLengthConstraint get_LineTwo 0',
    'SketchCircle get_Construction 0','SketchCircle set_Construction 1','SketchCircle get_Reference 0',
    'SketchArc get_Construction 0','SketchArc set_Construction 1','SketchArc get_EndSketchPoint 0',
    'SketchArc get_StartSketchPoint 0','SketchLine get_EndSketchPoint 0','SketchCircle get_CenterSketchPoint 0',
    'SketchLines AddByTwoPoints 2','SketchArcs AddByCenterStartEndPoint 4',
    'SketchLine get_Construction 0','SketchLine set_Construction 1',
    'GeometricConstraints AddSymmetry 3','GeometricConstraints AddCollinear 4',
    'DimensionConstraints AddTwoLineAngle 4','DimensionConstraints AddThreePointAngle 5','DimensionConstraints AddDiameter 3','DimensionConstraints AddOffset 5',
    'DimensionConstraints AddEllipseRadius 5','EllipseRadiusDimConstraint get_Entity 0',
    'EllipseRadiusDimConstraint get_MajorRadius 0','EllipseRadiusDimConstraint get_Parameter 0',
    'SketchEllipses get_Item 1','SketchEllipticalArcs get_Item 1','SketchEllipticalArcs get_Count 0',
    'EllipseRadiusDimConstraint get_Driven 0','EllipseRadiusDimConstraint set_Driven 1','Parameter get_Value 0','Parameter get_Expression 0','Parameter set_Expression 1',
    'Parameter get_Name 0','PlanarSketch get_SketchEllipses 0','PlanarSketch get_SketchEllipticalArcs 0',
    'SketchEllipses Add 4','SketchEllipse get_CenterSketchPoint 0','SketchEllipse get_MajorAxisVector 0',
    'SketchEllipse get_MajorRadius 0','SketchEllipse get_MinorRadius 0','SketchEllipse get_Reference 0',
    'SketchEllipse get_Construction 0','SketchEllipse set_Construction 1',
    'HorizontalConstraint get_UseEllipseMajorAxis 0','VerticalConstraint get_UseEllipseMajorAxis 0',
    'ParallelConstraint get_UseEllipseOneMajorAxis 0','ParallelConstraint get_UseEllipseTwoMajorAxis 0',
    'PerpendicularConstraint get_UseEllipseOneMajorAxis 0','PerpendicularConstraint get_UseEllipseTwoMajorAxis 0',
    'ArcLengthDimConstraint get_Entity 0','ArcLengthDimConstraint get_Parameter 0','DimensionConstraints AddArcLength 3',
    'GeometricConstraints AddMidPointToArc 2','MidpointConstraint get_Arc 0',
    'SketchArc get_StartAngle 0','SketchArc get_SweepAngle 0','SketchArc get_Radius 0',
    'SymmetryConstraint get_EntityOne 0','SymmetryConstraint get_EntityTwo 0','SymmetryConstraint get_SymmetryLine 0',
    'CollinearConstraint get_EntityOne 0','CollinearConstraint get_EntityTwo 0',
    'CollinearConstraint get_UseEllipseOneMajorAxis 0','CollinearConstraint get_UseEllipseTwoMajorAxis 0',
    'TwoLineAngleDimConstraint get_LineOne 0','TwoLineAngleDimConstraint get_LineTwo 0','TwoLineAngleDimConstraint get_TextPoint 0',
    'ThreePointAngleDimConstraint get_PointOne 0','ThreePointAngleDimConstraint get_PointTwo 0','ThreePointAngleDimConstraint get_PointThree 0',
    'ThreePointAngleDimConstraint get_TextPoint 0','OffsetDimConstraint get_Line 0','OffsetDimConstraint get_Entity 0','OffsetDimConstraint get_LinearDiameter 0',
    'EqualRadiusConstraint get_EntityOne 0','EqualRadiusConstraint get_EntityTwo 0',
    'ConcentricConstraint get_CenterPointConstraint 0',
    'CoincidentConstraint get_EntityOne 0','CoincidentConstraint get_EntityTwo 0',
    'TangentSketchConstraint get_EntityOne 0','TangentSketchConstraint get_EntityTwo 0',
    'HorizontalAlignConstraint get_PointOne 0','HorizontalAlignConstraint get_PointTwo 0',
    'VerticalAlignConstraint get_PointOne 0','VerticalAlignConstraint get_PointTwo 0',
    'MidpointConstraint get_Point 0','MidpointConstraint get_Line 0',
    'TwoPointDistanceDimConstraint get_PointOne 0','TwoPointDistanceDimConstraint get_PointTwo 0',
    'TwoPointDistanceDimConstraint get_Orientation 0','RadiusDimConstraint get_Entity 0',
    'DiameterDimConstraint get_Entity 0','PlanarSketch get_SketchEntities 0','PlanarSketch get_SketchBlocks 0',
    'GeometricConstraints AddGround 1','GeometricConstraints AddHorizontalAlign 2',
    'GeometricConstraints AddVerticalAlign 2','GeometricConstraints AddCoincident 2',
    'GeometricConstraints AddTangent 3','GeometricConstraints AddMidpoint 2',
    'GeometricConstraints AddParallel 4','GeometricConstraints AddPerpendicular 4',
    'GeometricConstraints AddHorizontal 2','GeometricConstraints AddVertical 2',
    'GeometricConstraints AddEqualRadius 2','GeometricConstraints AddEqualLength 2',
    'DimensionConstraints AddRadius 3','DimensionConstraints AddTwoPointDistance 5',
    'TwoPointDistanceDimConstraint get_Driven 0','RadiusDimConstraint get_Driven 0',
    'SketchPoints Add 2','SketchLines AddByTwoPoints 2','SketchCircles AddByCenterRadius 2',
    'SketchPoint MoveTo 1','SketchArc get_CenterSketchPoint 0','SketchLine get_StartSketchPoint 0',
    'PlanarSketch get_DeferUpdates 0','DimensionConstraint get_Driven 0','SketchEntity get_ConstraintStatus 0','GeometricConstraint get_Type 0',
    'SketchPoint Merge 1','SketchPoint get_AttachedEntities 0','PlanarSketch Solve 0',
    'TransientBRep Copy 1','TransientBRep DoBoolean 3','TransientBRep CreateIntersectionWithPlane 2',
    'SurfaceBody get_IsTransient 0','SurfaceBody get_Wires 0','SurfaceBody get_Volume 1',
    'Wire get_Edges 0','Edge get_IsParamReversed 0','BSplineCurve GetBSplineInfo 8',
    'BSplineCurve GetBSplineData 3','PlanarSketch get_ProjectedCuts 0','ProjectedCuts Add 0',
    'ProjectedCut get_SketchEntities 0','TransientGeometry CreatePlane 2',
    'CoilFeature SetPitchAndRevolutionExtent 3','CoilFeature SetRevolutionAndHeightExtent 3',
    'CoilFeature SetPitchAndHeightExtent 3','CoilFeature SetSpiralExtent 2',
    'CoilFeature set_ClockwiseRotation 1','CoilFeature set_AxisDirectionReversed 1',
    'HoleFeature SetDrilled 0','HoleFeature SetCBore 2','HoleFeature SetCSink 2','HoleFeature SetSpotFace 2',
    'HoleFeature SetDistanceExtent 4','HoleFeature SetThroughAllExtent 1','HoleFeature SetToFaceExtent 2',
    'PlanarSketches AddWithOrientation 6','PlanarSketch get_OriginPoint 0',
    'PlanarSketch get_AxisEntity 0','PlanarSketch get_PlanarEntity 0','PlanarSketch SketchToModelSpace 1',
    'WorkPlanes AddByLinePlaneAndAngle 4','WorkPlane get_Definition 0','WorkPlane FlipNormal 0',
    'LinePlaneAndAngleWorkPlaneDef get_Line 0','LinePlaneAndAngleWorkPlaneDef get_Plane 0','LinePlaneAndAngleWorkPlaneDef get_Angle 0',
    'UserParameters AddByValue 3','UserParameter get_DrivenBy 0','UserParameter set_Value 1','UserParameter get_Expression 0',
    'RegionProperties get_Centroid 0','ProfileEntity get_Curve 0','Curve2dEvaluator get_RangeBox 0',
    'RevolveFeature get_StartFaces 0','RevolveFeature get_EndFaces 0','RevolveFeature SetAffectedBodies 1',
    'RevolveFeature get_Extent 0','RevolveFeature get_ExtentTwo 0','RevolveFeature get_ExtentType 0',
    'RevolveFeature get_ExtentTwoType 0','RevolveFeature get_IsTwoDirectional 0','RevolveFeature get_Profile 0',
    'RevolveFeature get_AxisEntity 0','RevolveFeature get_Operation 0','RevolveFeature get_HealthStatus 0',
    'AngleExtent get_Angle 0','AngleExtent get_Direction 0','Profile get_Parent 0',
    'ModelParameter get_Value 0','ModelParameter set_Value 1','ModelParameter get_DrivenBy 0','ModelParameter get_Expression 0',
    'RevolveFeature get_SurfaceBodies 0','RevolveFeature get_Parameters 0',
    'RevolveFeatures AddByAngle 5','CombineFeatures Add 4','CombineFeature get_SurfaceBodies 0',
    'PlanarSketch set_Shared 1','PlanarSketch get_Shared 0','SurfaceBodies get_Item 1',
    'Cylinder get_BasePoint 0','Cylinder get_AxisVector 0','Cylinder get_Radius 0',
    'Sphere get_CenterPoint 0','Sphere get_Radius 0','Cone get_BasePoint 0',
    'Cone get_AxisVector 0','Cone get_HalfAngle 0','Cone get_IsExpanding 0','Cone get_Radius 0',
    'Torus get_CenterPoint 0','Torus get_AxisVector 0','Torus get_MajorRadius 0',
    'Torus get_MinorRadius 0','ThickenFeatures Add 7','Face GetClosestPointTo 1','SurfaceEvaluator get_RangeBox 0',
    'KnitFeature get_SurfaceBodies 0','KnitFeature get_HealthStatus 0','Edge GetClosestPointTo 1','CurveEvaluator GetParamExtents 2','CurveEvaluator GetPointAtParam 2',
    'RevolveFeature set_AxisEntity 1','ShellDefinition Copy 0','ShellDefinition set_Direction 1',
    'ShellFeature set_Definition 1','ThickenFeature set_Direction 1',
    'SweepDefinition Copy 0','SweepFeature set_Definition 1','SweepDefinition set_Path 1',
    'SweepDefinition set_Profile 1','SweepDefinition set_TaperAngle 1','SweepDefinition set_TwistAngle 1',
    'LoftDefinition Copy 0','LoftFeature set_Definition 1','LoftDefinition set_Sections 1',
    'LoftDefinition set_MergeTangentFaces 1','LoftDefinition set_Closed 1',
    'TransientGeometry CreateBSplineCurve2d 5','BSplineCurve2d ExtractPartial 2',
    'Curve2dEvaluator GetParamAtLength 3','Curve2dEvaluator GetPointAtParam 2',
    'Curve2dEvaluator GetLengthAtParam 3','SketchFixedSplines Add 3',
    'SketchEllipticalArc get_StartSketchPoint 0','SketchEllipticalArc get_EndSketchPoint 0',
    'SketchEllipticalArc get_MajorRadius 0','SketchEllipticalArc get_MinorRadius 0','SketchEllipticalArc get_MajorAxisVector 0',
    'SketchEllipticalArc get_SweepAngle 0','SketchEllipticalArc get_CenterSketchPoint 0','SketchEllipticalArc get_Reference 0',
    'SketchEllipticalArc get_Geometry 0','EllipticalArc2d get_SweepAngle 0',
    'SketchEllipticalArc get_Geometry3d 0','SketchEllipticalArc get_Length 0',
    'EllipticalArc get_Center 0','EllipticalArc get_StartPoint 0','EllipticalArc get_EndPoint 0',
    'SketchEllipticalArc get_HasReferenceComponent 0','SketchPoint get_Parent 0',
    'SketchPoint get_HasReferenceComponent 0','SketchFixedSpline get_HasReferenceComponent 0',
    'SketchControlPointSpline get_HasReferenceComponent 0','SketchSpline get_HasReferenceComponent 0',
    'SketchEllipticalArc get_Construction 0','SketchEllipticalArc set_Construction 1',
    'SketchEllipticalArcs Add 6','SketchArcs AddByThreePoints 3',
    'SketchSpline get_FitPoint 1','SketchControlPointSpline get_ControlPoint 1',
    'SketchArcs AddByCenterStartEndPoint 4','TransientGeometry CreateArc2d 4',
    'TransientGeometry CreateEllipseFull2d 3','TransientGeometry CreateEllipticalArc2d 6',
    'FilletFeatures CreateFilletDefinition 0','FilletFeatures Add 6','FilletDefinition AddConstantRadiusEdgeSet 2',
    'TransactionManager StartTransaction 2','Transaction Abort 0',
    'ImportedComponents CreateDefinition 1','ImportedComponents Add 1',
    'ImportedGenericComponentDefinition set_ReferenceModel 1',
    'ImportedGenericComponentDefinition set_ImportedAssemblyOrganizationType 1',
    'ImportedGenericComponentDefinition set_ImportedModelGeometryTypes 1',
    'ImportedComponent get_HealthStatus 0','ImportedComponent get_LinkedToFile 0',
    'UserCoordinateSystems CreateDefinition 0','UserCoordinateSystems Add 1',
    'UserCoordinateSystem get_Definition 0','UserCoordinateSystemDefinition SetByThreePoints 3',
    'UserCoordinateSystem get_HealthStatus 0', 'WorkPlane get_HealthStatus 0',
    'WorkAxis get_HealthStatus 0', 'WorkPoint get_HealthStatus 0'
)
# The derived datum dispatcher composes method names. Check each spec on the concrete interface.
$datums=Get-Content -LiteralPath (Join-Path $PSScriptRoot 'src/modeling/datum.rs') -Raw -Encoding UTF8
$derived=[regex]::Matches($datums,'(\w+)\s*=>\s*\("(plane|axis|point)",\s*"(\w+)",\s*"([A-Z]+)"\)')
if ($derived.Count -ne 25) { throw "Unexpected datum mapping count $($derived.Count)" }
foreach($entry in $derived) {
    $kind=$entry.Groups[1].Value
    $type=@{plane='WorkPlane';axis='WorkAxis';point='WorkPoint'}[$entry.Groups[2].Value]
    $collection=if ($type -eq 'WorkAxis'){'WorkAxes'}else{"${type}s"}
    $suffix=$entry.Groups[3].Value
    $arity=$entry.Groups[4].Value.Length
    if ($kind -in 'MidPlane','TangentPlane','LineTangentPlane','CurveIntersection') { $arity++ }
    $contracts += "$collection Add$suffix $($arity+1)"
    if ($kind -eq 'NormalAxis') { $suffix='ByNormalToSurface' }
    if ($kind -ne 'PlaneThroughAxisPoint') { $contracts += "$type Set$suffix $arity" }
}
# Some impact paths are dispatched by name from the selection table, so the
# source scan for literal obj("...") alone would miss their declaring type.
$impactInputs = @{
    SurfaceBody='AffectedByFeatures CreatedByFeature'
    Edge='Faces'
    Face='CreatedByFeature'
    BrowserNode='FullPath NativeObject'
    ReferenceFeature='ReferencedEntity ReferenceComponent'
    DeleteFaceFeature='InputFaces'
    MoveFaceFeature='Definition'
    MoveFaceDefinition='Faces'
    RuledSurfaceFeature='Definition'
    RuledSurfaceDefinition='GeneratrixCurves'
    DerivedParameter='ReferencedEntity'
    DocumentDescriptor='ReferencedDocument ReferenceSuppressed ReferenceMissing ReferenceDisabled ReferenceInternalNameDifferent'
    ExtrudeFeature='Definition'
    ExtrudeDefinition='Profile Extent ExtentTwo IsTwoDirectional'
    RevolveFeature='Profile AxisEntity Extent ExtentTwo IsTwoDirectional'
    CoilFeature='Profile AxisEntity'
    ChamferFeature='ChamferedEdges'
    MirrorFeature='ParentFeatures MirrorPlaneEntity'
    CircularPatternFeature='ParentFeatures AxisEntity'
    RectangularPatternFeature='ParentFeatures XDirectionEntity YDirectionEntity'
    LoftFeature='Sections LoftType LoftRails Centerline'
    LoftRail='Rail'
    SweepFeature='Profile Path Definition'
    SweepDefinition='GuideRail GuideSurface SweepType'
    PathEntity='SketchEntity'
    FilletFeature='FilletDefinition'
    FilletDefinition='FilletType EdgeSetCount FaceSet FullRoundSet'
    FilletConstantRadiusEdgeSet='Edges'
    FilletVariableRadiusEdgeSet='Edges'
    FilletConstantRadiusFaceSet='FacesOne FacesTwo'
    FilletFullRoundSet='SideFacesOne CenterFaces SideFacesTwo'
    HoleFeature='PlacementDefinition Extent'
    SketchHolePlacementDefinition='HoleCenterPoints'
    ConcentricHolePlacementDefinition='Plane ConcentricReference'
    LinearHolePlacementDefinition='Plane ReferenceEntityOne ReferenceEntityTwo'
    PointHolePlacementDefinition='Point Direction'
    RibFeature='Definition'
    RibDefinition='AffectedBody ProfileCurves'
    ShellFeature='Definition'
    ShellDefinition='InputFaces'
    SplitFeature='SplitTool'
    ThreadFeature='ThreadedFace StartEdge'
    DecalFeature='Image Face'
    EmbossFeature='Profile'
    ThickenFeature='InputFaces'
    CombineFeature='ToolBodies'
    MoveFeature='Definition'
    MoveDefinition='SurfaceBodies'
    BoundaryPatchDefinition='BoundaryPatchLoops'
    BoundaryPatchLoop='BoundaryPath'
    ToExtent='ToEntity'
    ToNextExtent='Terminator'
    FromToExtent='FromFace ToFace'
    DistanceFromFaceExtent='FromFace'
}
foreach ($entry in $impactInputs.GetEnumerator()) {
    foreach ($member in $entry.Value.Split(' ')) {
        $contracts += "$($entry.Key) get_$member 0"
    }
}
$contracts += 'BrowserPaneObject GetBrowserNodeFromObject 1'
$contracts = @(
    $contracts | Select-Object -Unique
)
foreach ($spec in $contracts) {
    $typeName,$methodName,$arity = $spec.Split(' ')
    $method=$api.GetType("Inventor.$typeName",$true).GetMethod($methodName)
    if (!$method -or $method.GetParameters().Count -ne [int]$arity) { throw "Interop mismatch $spec" }
}
$sheetSignatures = @{
    'AttributeSets.Add' = 'String,Boolean?'
    'AttributeSet.Add' = 'String,ValueTypeEnum,Object'
    'FilletFeature.Delete' = 'Boolean?,Boolean?,Boolean?'
    'FilletDefinition.AddConstantRadiusEdgeSet' = 'EdgeCollection,Object'
    'FilletFeatures.Add' = 'FilletDefinition,Boolean?,Boolean?,Boolean?,Boolean?,Boolean?'
    'UserParameters.AddByValue' = 'String,Object,Object'
    'ExtrudeFeatures.AddByDistanceExtent' = 'Profile,Object,PartFeatureExtentDirectionEnum,PartFeatureOperationEnum,Object?'
    'DimensionConstraints.AddTwoPointDistance' = 'SketchPoint,SketchPoint,DimensionOrientationEnum,Point2d,Boolean?'
    'DimensionConstraints.AddDiameter' = 'SketchEntity,Point2d,Boolean?'
    'SketchCircles.AddByCenterRadius' = 'Object,Double'
    'ChamferFeatures.AddUsingDistance' = 'EdgeCollection,Object,Boolean?,Boolean?,Boolean?'
    'ChamferFeatures.AddUsingDistanceAndAngle' = 'EdgeCollection,Face,Object,Object,Boolean?,Boolean?'
    'ChamferFeatures.AddUsingTwoDistances' = 'EdgeCollection,Face,Object,Object,Boolean?,Boolean?'
    'MoveFaceFeatures.CreateDefinition' = 'FaceCollection'
    'MoveFaceFeatures.Add' = 'MoveFaceDefinition'
    'MoveFaceDefinition.SetFreeMoveType' = 'Matrix'
    'SketchDrivenPatternFeatures.CreateDefinition' = 'ObjectCollection,Object,Object?,Object?'
    'SketchDrivenPatternDefinition.set_AffectedOccurrences' = 'ObjectCollection'
    'SketchDrivenPatternFeatures.Add' = 'SketchDrivenPatternDefinition'
    'ThreadFeatures.Add' = 'Face,Edge,ThreadInfo,Boolean?,Boolean?,Object?,Object?'
    'ThreadFeatures.CreateStandardThreadInfo' = 'Boolean,Boolean,String,String,String'
    'ThreadFeatures.CreateTaperedThreadInfo' = 'Boolean,Boolean,String,String'
    'Features.CreateSpecifiedPath' = 'ObjectCollection'
    'RevolveFeatures.AddByAngle' = 'Profile,Object,Object,PartFeatureExtentDirectionEnum,PartFeatureOperationEnum'
    'RevolveFeatures.AddFull' = 'Profile,Object,PartFeatureOperationEnum'
    'SweepFeatures.CreateSweepDefinition' = 'SweepTypeEnum,Profile,Path,PartFeatureOperationEnum'
    'SweepDefinition.set_AffectedOccurrences' = 'ObjectCollection'
    'SweepFeature.AddParticipant' = 'ComponentOccurrence'
    'RevolveFeature.AddParticipant' = 'ComponentOccurrence'
    'SketchArcs.AddByThreePoints' = 'Object,Point2d,Object'
    'BendPartFeatures.Add' = 'SketchLine,BendPartTypeEnum,Object,Object,PartFeatureExtentDirectionEnum,Boolean,Object?,Boolean?'
    'MarkFeatures.CreateMarkDefinition' = 'ObjectCollection,MarkStyle'
    'MarkDefinition.AddGeometrySet' = 'ObjectCollection,MarkStyle'
    'MarkDefinition.MarkGeometrySetItem' = 'Int32'
    'MarkFeature.set_Definition' = 'MarkDefinition'
    'DecalFeatures.Add' = 'SketchImage,Face,Boolean?,Boolean?'
    'CoreCavityFeatures.CreateDefinition' = 'SurfaceBody,SurfaceBody,ObjectCollection,UnitVector'
    'CoreCavityDefinition.set_HolePatches' = 'ObjectCollection'
    'CoreCavityDefinition.set_Inserts' = 'ObjectCollection'
    'CoreCavityDefinition.set_Tolerance' = 'Double'
    'CoreCavityDefinition.set_RunoffSurfaces' = 'ObjectCollection'
    'CoreCavityDefinition.set_PartBody' = 'SurfaceBody'
    'CoreCavityDefinition.set_WorkpieceBody' = 'SurfaceBody'
    'CoreCavityDefinition.set_PullDirection' = 'UnitVector'
    'CoreCavityFeature.set_Definition' = 'CoreCavityDefinition'
    'DecalFeature.set_Image' = 'SketchImage'
    'DecalFeature.set_WrapFace' = 'Boolean'
    'DecalFeature.set_ChainFaces' = 'Boolean'
    'SketchImage.set_Width' = 'Double'
    'ClientFeatures.CreateDefinition' = 'String?,Object?,Object?,Object?'
    'ClientFeatures.Add' = 'ClientFeatureDefinition,String'
    'CornerFeatures.CreateCornerDefinition' = 'EdgeCollection,Boolean'
    'CornerRoundDefinition.AddEdgeSet' = 'EdgeCollection,Object'
    'CornerChamferDefinition.SetDistanceAndAngle' = 'EdgeCollection,Face,Object,Object'
    'CornerChamferDefinition.SetTwoDistances' = 'Edge,Face,Object,Object'
    'RipDefinition.SetSinglePointRipType' = 'Face,Object,Object,PartFeatureExtentDirectionEnum'
    'RipDefinition.SetPointToPointRipType' = 'Face,Object,Object,Object,PartFeatureExtentDirectionEnum'
    'PointToPointRipTypeDef.set_PointOne' = 'Object'
    'PointToPointRipTypeDef.set_PointTwo' = 'Object'
    'PointToPointRipTypeDef.set_GapSide' = 'PartFeatureExtentDirectionEnum'
    'LoftedFlangeFeature.set_Definition' = 'LoftedFlangeDefinition'
    'LoftedFlangeDefinition.set_ProfileOne' = 'Path'
    'LoftedFlangeDefinition.set_ProfileTwo' = 'Path'
    'LoftedFlangeFeatures.CreateLoftedFlangeDefinition' = 'Path,Path'
    'LoftedFlangeDefinition.SetOutputType' = 'LoftedFlangeOutputTypeEnum,Object?'
    'LoftedFlangeDefinition.set_AffectedBodies' = 'ObjectCollection'
}
foreach ($entry in $sheetSignatures.GetEnumerator()) {
    $owner,$member = $entry.Key.Split('.')
    $method = $api.GetType("Inventor.$owner",$true).GetMethod($member)
    $params = $method.GetParameters() | ForEach-Object { $_.ParameterType.Name + $(if ($_.IsOptional) { '?' } else { '' }) }
    if (($params -join ',') -cne $entry.Value) { throw "Feature signature mismatch $($entry.Key)" }
}
$sheetCodes = @{
    ValueTypeEnum = @{kStringType=14595}
    ChamferDefinitionTypeEnum = @{kDistance=26881;kDistanceAndAngle=26882;kTwoDistances=26883}
    MoveFaceTypeEnum = @{kFreeMoveType=91395}
    PatternComputeTypeEnum = @{kAdjustToModelCompute=47362}
    SweepTypeEnum = @{kPathSweepType=104449;kPathAndGuidRailSweepType=104450}
    SweepProfileScalingEnum = @{kXYProfileScaling=59393;kNoProfileScaling=59395}
    SweepProfileOrientationEnum = @{kNormalToPath=59649}
    PartFeatureExtentEnum = @{kAngleExtent=20738;kFullSweepExtent=20739}
    BendPartTypeEnum = @{kArcLengthAndAngleBendPart=83457; kRadiusAndAngleBendPart=83458; kRadiusAndArcLengthBendPart=83459}
    MarkTypeEnum = @{kMarkThroughType=122369; kMarkSurfaceType=122370}
    MarkTextTypeEnum = @{kMarkOutkineTextType=122113; kMarkStrokeTextType=122114}
    PartFeatureExtentDirectionEnum = @{kPositiveExtentDirection=20993; kNegativeExtentDirection=20994; kSymmetricExtentDirection=20995}
    CornerTypeEnum = @{kCornerOverlap=76033; kCornerNoOverlap=76034; kCornerReverseOverlap=76035}
    CornerDefinitionTypeEnum = @{kCornerMaxDistance=79105; kCornerFaceEdgeDistance=79106}
    ObjectTypeEnum = @{kVertexObject=67120432; kWorkPointObject=83893504; kSketchPointObject=83896576; kSketchPoint3DObject=83937792}
    LoftedFlangeOutputTypeEnum = @{kDieFormedLoftedFlange=91137; kPressBrakeChordToleranceLoftedFlange=91138; kPressBrakeFacetAngleLoftedFlange=91139; kPressBrakeFacetDistanceLoftedFlange=91140}
    RipTypeEnum = @{kSinglePointRipType=90881; kPointToPointRipType=90882; kFaceExtentsRipType=90883}
}
foreach ($type in $sheetCodes.Keys) {
    foreach ($entry in $sheetCodes[$type].GetEnumerator()) {
        if ([int][enum]::Parse($api.GetType("Inventor.$type",$true),$entry.Key) -ne $entry.Value) { throw "Feature enum mismatch $($entry.Key)" }
    }
}
$oriented=$api.GetType("Inventor.PlanarSketches",$true).GetMethod("AddWithOrientation")
if (($oriented.GetParameters().Name -join ',') -ne 'PlanarEntity,AxisEntity,NaturalAxisDirection,AxisIsX,Origin,UseFaceEdges' -or
    $oriented.ReturnType -ne $api.GetType("Inventor.PlanarSketch",$true) -or
    [int][enum]::Parse($api.GetType("Inventor.UnitsTypeEnum",$true),"kDegreeAngleUnits") -ne 11279) {
    throw 'Unexpected oriented sketch signature or angular unit'
}
foreach ($suffix in '', '3D') {
    $spline=$api.GetType("Inventor.SketchSpline$suffix",$true)
    $pointType=$api.GetType("Inventor.SketchPoint$suffix",$true)
    $handleType=$api.GetType("Inventor.SketchSplineHandle$suffix",$true)
    $directionType=if ($suffix) {$api.GetType("Inventor.UnitVector",$true)} else {$api.GetType("Inventor.UnitVector2d",$true)}
    $typeId=if ($suffix) {83980032} else {83984128}
    $typeEnum=$api.GetType('Inventor.ObjectTypeEnum',$true)
    $fixedType=if ($suffix -eq "3D") {83964416} else {83963904}
    if ([int][enum]::Parse($typeEnum,"kSketchFixedSpline${suffix}Object") -ne $fixedType) { throw "Fixed spline type mismatch" }
    if ([int][enum]::Parse($typeEnum,"kSketchSplineHandle${suffix}Object") -ne $typeId -or
        $handleType.GetMethod('get_StartSketchPoint').ReturnType -ne $pointType -or
        $handleType.GetMethod('get_EndSketchPoint').ReturnType -ne $pointType) {
        throw "Unexpected SketchSplineHandle$suffix type or endpoint"
    }
    if ($spline.GetMethod('GetHandle').ReturnType -ne $handleType -or
        $spline.GetMethod('GetHandle').GetParameters()[0].ParameterType -ne $pointType -or
        $spline.GetMethod('SetHandleStatus').GetParameters()[0].ParameterType -ne $pointType -or
        $spline.GetMethod('SetHandleStatus').GetParameters()[1].ParameterType -ne [bool] -or
        $handleType.GetMethod('get_FitPoint').ReturnType -ne $pointType -or
        $handleType.GetMethod('get_Spline').ReturnType -ne $spline -or
        $handleType.GetMethod('get_Tangent').ReturnType -ne $directionType -or
        $handleType.GetMethod('set_Tangent').GetParameters()[0].ParameterType -ne $directionType -or
        $handleType.GetMethod('get_Weight').ReturnType -ne [double] -or
        $handleType.GetMethod('set_Weight').GetParameters()[0].ParameterType -ne [double]) {
        throw "Unexpected SketchSpline$suffix handle signature"
    }
    $insert=$api.GetType("Inventor.SketchSpline$suffix",$true).GetMethod('InsertFitPoint')
    $params=$insert.GetParameters()
    if ($params[0].ParameterType -ne [object] -or $params[1].ParameterType -ne [int] -or
        $params[1].Name -ne 'TargetIndex' -or $params[2].ParameterType -ne [bool] -or
        $params[2].Name -ne 'InsertBefore' -or $insert.ReturnType -ne $api.GetType("Inventor.SketchPoint$suffix",$true)) {
        throw "Unexpected SketchSpline$suffix.InsertFitPoint signature"
    }
    $link=$api.GetType("Inventor.GeometricConstraints$suffix",$true).GetMethod("AddCoincident")
    if ($link.ReturnType -ne $api.GetType("Inventor.CoincidentConstraint$suffix",$true)) { throw "Unexpected AddCoincident result" }
}
foreach ($kind in 'SketchControlPointSpline','SketchControlPointSpline3D') {
    $insert=$api.GetType("Inventor.$kind",$true).GetMethod("InsertKnot")
    $result=if ($kind.EndsWith('3D')) {[double]} else {[void]}
    if ($insert.GetParameters()[0].ParameterType -ne [double] -or $insert.ReturnType -ne $result) { throw "Unexpected $kind.InsertKnot signature" }
}
# Confirm the native editing routes used by the IPT operations on this release.
$nativeFamilies = 'Boss','Grill','Lip','Rest','SnapFit','Freeform'
$collections = foreach ($family in $nativeFamilies) {
    $feature=$api.GetType("Inventor.${family}Feature",$true)
    $collection=$api.GetType("Inventor.${family}Features",$true)
    if ([Inventor.PartFeatures].GetMethod("get_${family}Features").ReturnType -ne $collection -or
        $collection.GetMethod('get_Item').ReturnType -ne $feature -or
        $feature.GetMethod('GetReferenceKey').GetParameters().Count -ne 2 -or
        $feature.GetMethod('get_Parameters').ReturnType -ne [Inventor.ParametersEnumerator] -or
        $feature.GetMethod('get_Faces').ReturnType -ne [Inventor.Faces] -or
        $feature.GetMethod('get_HealthStatus').ReturnType -ne [Inventor.HealthStatusEnum] -or
        $feature.GetMethod('get_Suppressed').ReturnType -ne [bool]) {
        throw "Unexpected native $family feature interface"
    }
    $collection
}
foreach ($collection in @([Inventor.ContourRollFeatures]) + $collections) {
    $actual=@($collection.GetMethods().Name | Sort-Object)
    $known=@('GetEnumerator','get_Application','get_Count','get_Item','get_Type') | Sort-Object
    if (Compare-Object $actual $known) {
        throw "Re-evaluate the public feature creation path for $($collection.Name)"
    }
}
if ([Inventor.FreeformFeature].GetMethods().Name -match 'ControlPoint|ControlCage|SetVertices') {
    throw 'Re-evaluate the native Freeform control point interface'
}
$redefine=[Inventor.NonParametricBaseFeature].GetMethod('Redefine')
if ($redefine.GetParameters().Count -ne 1 -or $redefine.GetParameters()[0].ParameterType -ne [object]) {
    throw 'Unexpected non-parametric base redefinition API'
}
if ([Inventor.SurfaceBody].GetMethod('IsEntityValid').GetParameters()[1].ParameterType -ne [int]) {
    throw 'Missing SurfaceBody validity check level'
}
if ([Inventor.ContourFlangeFeatures].GetMethod('CreateContourFlangeDefinition').ReturnType -ne [Inventor.ContourFlangeDefinition]) {
    throw 'Contour flange API unavailable'
}
$pattern='\.(call|make|set|set_ref|int|number|flag|get|indexed|obj|text|optional|property_at|put_at|out_numbers(?:::\s*<\d+>)?)\(\s*"(\w+)"'
$count=0
$failures=[Collections.Generic.List[string]]::new()
foreach ($file in Get-ChildItem -LiteralPath (Join-Path $PSScriptRoot 'src') -Recurse -File -Filter '*.rs') {
    $body=Get-Content -LiteralPath $file.FullName -Raw -Encoding UTF8
    foreach ($found in [regex]::Matches($body,$pattern)) {
        $op=$found.Groups[1].Value
        $member=$found.Groups[2].Value
        if ($file.Name -eq 'com.rs' -and $member -in 'CompareMode','Exists','Item','NotAMember') { continue }
        # BOM snapshot keys are serde_json::Value fields, scoped to the decoder.
        if ($file.FullName -eq (Join-Path $PSScriptRoot 'src/modeling/automation/ipart/routes/bom.rs') -and
            $op -ceq 'get' -and $member -cin 'parts_only','structured' -and
            $body.Substring(0,$found.Index) -cmatch '\bv$') { continue }
        # The sheet plan and its test read serde_json::Value fields.
        # Limit each case to the source file, receiver, field and read operation.
        if ($op -ceq 'get' -and $file.FullName -eq (Join-Path $PSScriptRoot 'src/modeling/repair74/stitch.rs') -and (
            ($member -ceq 'piece' -and $body.Substring(0,$found.Index) -cmatch '\brow$') -or
            ($member -ceq 'midpoints_mm' -and $body.Substring(0,$found.Index) -cmatch '\bentry$') -or
            ($member -ceq 'split_edges' -and $body.Substring(0,$found.Index) -cmatch '\b(report|plan)$') -or
            ($member -ceq 'joined_faces' -and $body.Substring(0,$found.Index) -cmatch '\bplan\s*$')
        )) { continue }
        if ($op -ceq 'get' -and $member -ceq 'midpoints_mm' -and
            $file.FullName -eq (Join-Path $PSScriptRoot 'src/modeling/repair74/verify/splits.rs') -and
            $body.Substring(0,$found.Index) -cmatch '\brow\.is_object\(\) && row$') { continue }
        if ($op -ceq 'get' -and $member -ceq 'piece' -and
            $file.FullName -eq (Join-Path $PSScriptRoot 'src/modeling/gap/chain/bridge/multi/sheets.rs') -and
            $body.Substring(0,$found.Index) -cmatch '\.all\(\|e\| e$') { continue }
        # The spline attachment inventory stores the guide as serde_json::Value.
        if ($op -ceq 'get' -and $member -ceq 'guide' -and
            $file.FullName -eq (Join-Path $PSScriptRoot 'src/modeling/nurbs/control_knots/native/shape/solve.rs') -and
            $body.Substring(0,$found.Index) -cmatch 'if let Some\(guide\) = info$') { continue }
        # The mounted layout's nominal metrics are a serde_json::Value.
        if ($op -ceq 'get' -and $member -ceq 'native_profiles' -and
            $file.FullName -eq (Join-Path $PSScriptRoot 'src/modeling/plastic/mount.rs') -and
            $body.Substring(0,$found.Index) -cmatch '\bself\.nominal$') { continue }
        # Segment and angle guards are serde_json::Value. Match only those field reads.
        if ($file.FullName -eq (Join-Path $PSScriptRoot 'src/modeling/volumes/machining/native/edit/live.rs') -and
            $op -ceq 'get' -and (
                ($member -ceq 'user' -and $body.Substring(0,$found.Index) -cmatch '\b(segment|angle)$') -or
                ($member -cin 'axis_key','users','formula' -and $body.Substring(0,$found.Index) -cmatch '\bsegment$')
            )) { continue }
        $prefix=if ($op -match '^(call|make|out_numbers)') {''} elseif ($op -in 'set','set_ref','put_at') {'set_'} else {'get_'}
        if (!$names.Contains($prefix+$member)) {$failures.Add("$($file.Name) $op $member")}
        $count++
    }
}
$main=Get-Content -LiteralPath (Join-Path $PSScriptRoot 'src/main.rs') -Raw -Encoding UTF8
$tests=Get-Content -LiteralPath (Join-Path $PSScriptRoot 'tests/protocol.rs') -Raw -Encoding UTF8
$tools=[regex]::Matches($main,'async fn inventor_(\w+)\(') | ForEach-Object {$_.Groups[1].Value}
foreach ($found in [regex]::Matches($tests,'\.(?:call|ok)\(\s*"(\w+)"')) {
    $name=$found.Groups[1].Value
    if ($name -cnotin $tools) { $failures.Add("Unknown protocol test tool $name") }
}
if ($failures.Count) { throw ($failures -join [Environment]::NewLine) }
[PSCustomObject]@{Assembly=$api.GetName().Version.ToString(); DispatchInterfaces=$ids.Count; ConstraintTypes=$decoders.Count; FeatureInputs=$ideTypes.Count; FeatureFlags=$flags.Count; DispatchNamesChecked=$count; ExplicitContracts=$contracts.Count; Tools=$tools.Count}
