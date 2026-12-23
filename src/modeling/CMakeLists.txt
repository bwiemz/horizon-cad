add_library(hz_modeling STATIC
    src/PrimitiveFactory.cpp
    src/ExactPrimitives.cpp
    src/SeamInsertion.cpp
    src/TrimmedFaceMesher.cpp
    src/MeshEdgeSampler.cpp
    src/ProfileValidator.cpp
    src/Extrude.cpp
    src/ExactProfile.cpp
    src/Revolve.cpp
    src/SolidTessellator.cpp
    src/ExactPredicates.cpp
    src/SurfaceSurfaceIntersection.cpp
    src/BoundaryMesh.cpp
    src/MeshCsg.cpp
    src/FragmentMerge.cpp
    src/SolidSewer.cpp
    src/BooleanOp.cpp
    src/FilletOp.cpp
    src/ChamferOp.cpp
    src/MateGeometry.cpp
    src/FacePlane.cpp
    src/EdgeProjection.cpp
    src/AssemblySolver.cpp
    src/RingStack.cpp
    src/Loft.cpp
    src/Sweep.cpp
    src/Draft.cpp
    src/Shell.cpp
    src/OffsetShell.cpp
    src/Pattern.cpp
    src/Naming.cpp
    src/Faceting.cpp
    src/ExactBuild.cpp
    src/ReferenceGeometry.cpp
    src/InterferenceChecker.cpp
    src/MassProperties.cpp
    src/ExactMass.cpp
    src/exactboolean/Extents.cpp
    src/exactboolean/Operand.cpp
    src/exactboolean/Probe.cpp
    src/exactboolean/Places.cpp
    src/exactboolean/Imprint.cpp
    src/exactboolean/Section.cpp
    src/exactboolean/Split.cpp
    src/IdealMassProperties.cpp
    src/Measure.cpp
    src/DrawingProjection.cpp
    src/SectionView.cpp
    src/DrawingView.cpp
    src/HoleCallout.cpp
    src/DrawingDimension.cpp
    src/GeometricTolerance.cpp
    src/Sheet.cpp
    src/SheetMetal.cpp
    src/SheetMetalSolid.cpp
)

find_package(Eigen3 CONFIG REQUIRED)

target_include_directories(hz_modeling
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_link_libraries(hz_modeling
    PUBLIC
        Horizon::Math
        Horizon::Geometry
        Horizon::Topology
        Horizon::Drafting
    PRIVATE
        Eigen3::Eigen
)

add_library(Horizon::Modeling ALIAS hz_modeling)
