add_library(hz_geometry STATIC
    src/Frame.cpp
    src/surfaces/Surface.cpp
    src/surfaces/AnalyticSurfaces.cpp
    src/curves/Curve2D.cpp
    src/curves/Line2D.cpp
    src/curves/Circle2D.cpp
    src/curves/Arc2D.cpp
    src/curves/Line3D.cpp
    src/curves/NurbsCurve.cpp
    src/curves/NurbsCurveNearest.cpp
    src/curves/AnalyticCurves.cpp
    src/curves/Nurbs2D.cpp
    src/surfaces/NurbsSurface.cpp
    src/surfaces/NurbsSurfaceNearest.cpp
    src/surfaces/SurfaceBuilder.cpp
    src/surfaces/SurfaceRecognition.cpp
    src/Triangulate2D.cpp
    src/Pcurve.cpp
    src/PcurveInStep.cpp
    src/Evaluations.cpp
    src/surfaces/IsoCurve.cpp
    src/surfaces/Outline.cpp
    src/surfaces/OutlineSpline.cpp
    src/surfaces/SignedDistance.cpp
    src/curves/IntersectionCurve.cpp
    src/curves/StretchedIntersection.cpp
    src/intersect/Implicit.cpp
    src/intersect/CurveSurface.cpp
    src/intersect/Apex.cpp
    src/intersect/Bounds.cpp
    src/intersect/CurveSurfaceGeneral.cpp
    src/intersect/TouchingRule.cpp
    src/intersect/CurveCurve.cpp
    src/intersect/CurveCurveGeneral.cpp
    src/intersect/ClosedCurve.cpp
    src/intersect/SurfaceSurface.cpp
    src/intersect/Clip.cpp
    src/intersect/Conic.cpp
    src/intersect/PlaneWith.cpp
    src/intersect/Coaxial.cpp
    src/intersect/Fit.cpp
    src/intersect/General.cpp
    src/intersect/March.cpp
    src/intersect/Nappe.cpp
    src/intersect/SharedRegion.cpp
    src/intersect/Side.cpp
    src/intersect/Singular.cpp
    src/intersect/Touching.cpp
    src/intersect/Subdivide.cpp
)

target_include_directories(hz_geometry
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_link_libraries(hz_geometry
    PUBLIC Horizon::Math
)

add_library(Horizon::Geometry ALIAS hz_geometry)
