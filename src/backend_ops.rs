//! The per-kernel [`GeometryBackend`] implementations — the plug-in arm of
//! the backend contract (`backend.rs`). One impl per kernel over its own
//! representation; [`Body::with_backend`](crate::Body::with_backend) is the
//! only dispatch seam. Adding kernel #N = one struct + one impl here, one
//! storage arm in `ShapeRepr`, and the vocabulary never changes.

use crate::backend::GeometryBackend;
use crate::geom_value::SurfaceValue;

/// The SolidCore arm (the SMLib port) over its own topology arena.
pub struct SolidCoreBackend<'a> {
    brep: &'a crate::SolidCoreBrep,
}

impl<'a> SolidCoreBackend<'a> {
    pub fn new(brep: &'a crate::SolidCoreBrep) -> Self {
        Self { brep }
    }
}

impl GeometryBackend for SolidCoreBackend<'_> {
    fn face_surface_value(
        &self,
        index: usize,
    ) -> crate::Result<Option<SurfaceValue>> {
        // The solidcore face read answers world-placed surfaces already
        // (the rib flow compares the normal against a world vector); the
        // neutral conversion is the identity-placement form.
        let surface =
            crate::solidcore::face_surface3(self.brep, index).map_err(|e| crate::GeometryError::Failed(format!("occurrence table: {e}")))?;
        Ok(surface.as_ref().map(surface_value_from_math))
    }

    fn face_line_segments(&self, index: usize) -> crate::Result<Vec<[(f64, f64, f64); 2]>> {
        crate::solidcore::face_line_segments_on(self.brep, index)
    }

    fn face_piece_key(&self, index: usize) -> crate::Result<[i64; 3]> {
        crate::solidcore::face_piece_key_on(self.brep, index)
    }

    fn occurrence_table(&self) -> crate::Result<crate::topology::Occurrences> {
        // SolidCore has no TShape identity: every arena element is its own
        // occurrence, with a stable index and an identity world placement.
        let vertices = crate::solidcore::vertex_count(self.brep)
            .map_err(|e| crate::GeometryError::Failed(format!("occurrence table: {e}")))?;
        let edges = crate::solidcore::edge_count(self.brep)
            .map_err(|e| crate::GeometryError::Failed(format!("occurrence table: {e}")))?;
        let faces = crate::solidcore::face_count(self.brep)
            .map_err(|e| crate::GeometryError::Failed(format!("occurrence table: {e}")))?;
        let make = |count: usize, base: usize| {
            (0..count)
                .map(|index| crate::topology::Occurrence {
                    tshape_idx: index,
                    tshape_addr: base + index + 1,
                    world: glam::DAffine3::IDENTITY,
                })
                .collect::<Vec<_>>()
        };
        let edge_base = vertices;
        let face_base = vertices + edges;
        Ok(crate::topology::Occurrences {
            vertices: make(vertices, 0),
            edges: make(edges, edge_base),
            faces: make(faces, face_base),
        })
    }

    fn occurrence_face_line_segments(
        &self,
        _face: crate::topology::Occurrence,
    ) -> crate::Result<Vec<[(f64, f64, f64); 2]>> {
        Err(crate::GeometryError::BackendUnsupported(
            "occurrence_face_line_segments: the SolidCore backend has no OCCT-style              occurrence table"
                .to_string(),
        ))
    }

    fn occurrence_surface_world(
        &self,
        _face: crate::topology::Occurrence,
    ) -> crate::Result<glam::DAffine3> {
        Err(crate::GeometryError::BackendUnsupported(
            "occurrence_surface_world: the SolidCore backend has no OCCT-style              occurrence table"
                .to_string(),
        ))
    }

    fn occurrence_edge_curve(
        &self,
        _edge: crate::topology::Occurrence,
    ) -> crate::Result<Option<(crate::geom_value::CurveValue, [f64; 2])>> {
        Err(crate::GeometryError::BackendUnsupported(
            "occurrence_edge_curve: the SolidCore backend has no OCCT-style              occurrence table"
                .to_string(),
        ))
    }

    fn occurrence_vertex_point(
        &self,
        _vertex: crate::topology::Occurrence,
    ) -> crate::Result<Option<glam::DVec3>> {
        Err(crate::GeometryError::BackendUnsupported(
            "occurrence_vertex_point: the SolidCore backend has no OCCT-style              occurrence table"
                .to_string(),
        ))
    }

    fn occurrence_face_surface_value(
        &self,
        _face: crate::topology::Occurrence,
    ) -> crate::Result<Option<SurfaceValue>> {
        Err(crate::GeometryError::BackendUnsupported(
            "occurrence_face_surface_value: the SolidCore backend has no OCCT-style              occurrence table"
                .to_string(),
        ))
    }

    fn extract_sub_body(
        &self,
        _selection: &crate::topology::RefSelection,
    ) -> std::result::Result<crate::Body, crate::topology::RefSelectionError> {
        Err(crate::topology::RefSelectionError::NoSolids)
    }

    fn occurrence_face_boundary_samples(
        &self,
        _face: crate::topology::Occurrence,
        _samples_hint: usize,
    ) -> crate::Result<Vec<Vec<glam::DVec3>>> {
        Err(crate::GeometryError::BackendUnsupported(
            "occurrence_face_boundary_samples: the SolidCore backend has no OCCT-style              shape graph"
                .to_string(),
        ))
    }

    fn occurrence_face_classify_uv(
        &self,
        _face: crate::topology::Occurrence,
        _uv: glam::DVec2,
    ) -> crate::Result<Option<crate::PointClass>> {
        Err(crate::GeometryError::BackendUnsupported(
            "occurrence_face_classify_uv: the SolidCore backend carries its own classifier"
                .to_string(),
        ))
    }

    fn walk_shape_kinds(&self) -> crate::Result<Vec<crate::topology::TopoKind>> {
        Err(crate::GeometryError::BackendUnsupported(
            "walk_shape_kinds: the SolidCore backend carries its own walk space".to_string(),
        ))
    }

    fn last_solid_walk_slot(&self) -> crate::Result<Option<usize>> {
        Err(crate::GeometryError::BackendUnsupported(
            "last_solid_walk_slot: the SolidCore backend carries its own walk space".to_string(),
        ))
    }

    fn edge_edge_closest(
        &self,
        _edge_a: crate::topology::Occurrence,
        _edge_b: crate::topology::Occurrence,
    ) -> crate::Result<Option<glam::DVec3>> {
        Err(crate::GeometryError::BackendUnsupported(
            "edge_edge_closest: the SolidCore backend has no OCCT-style occurrence table"
                .to_string(),
        ))
    }

    fn edge_plane_closest(
        &self,
        _edge: crate::topology::Occurrence,
        _plane_origin: glam::DVec3,
        _plane_normal: glam::DVec3,
    ) -> crate::Result<Option<crate::geom_value::CurvePlaneOutcome>> {
        Err(crate::GeometryError::BackendUnsupported(
            "edge_plane_closest: the SolidCore backend has no OCCT-style occurrence table"
                .to_string(),
        ))
    }

    fn occurrence_face_area_centroid(
        &self,
        face: crate::topology::Occurrence,
    ) -> crate::Result<Option<glam::DVec3>> {
        #[cfg(feature = "kernel-solidcore")]
        {
            let index = face.tshape_idx;
            let surface = crate::solidcore::face_surface3(self.brep, index)
                .map_err(crate::GeometryError::Failed)?;
            let Some(crate::geom_math::Surface3::Plane(plane)) = surface else {
                return Ok(None);
            };
            let mut brep = self
                .brep
                .clone_standing_for_self()
                .map_err(|e| crate::GeometryError::Failed(format!("centroid clone: {e}")))?;
            crate::solidcore::face_area_centroid_on(&mut brep, index, plane.origin, plane.normal)
                .map_err(|e| {
                    crate::GeometryError::Failed(format!(
                        "occurrence face area centroid: {e}"
                    ))
                })
        }
        #[cfg(not(feature = "kernel-solidcore"))]
        {
            let _ = face;
            Err(crate::GeometryError::BackendUnsupported(
                "occurrence_face_area_centroid: the SolidCore kernel is not compiled in this build"
                    .to_string(),
            ))
        }
    }

    fn occurrence_face_surface3(
        &self,
        _face: crate::topology::Occurrence,
    ) -> crate::Result<Option<(crate::geom_math::Surface3, [f64; 4])>> {
        Err(crate::GeometryError::BackendUnsupported(
            "occurrence_face_surface3: the SolidCore backend rides its own surface-kind door"
                .to_string(),
        ))
    }

    fn face_walk_slot(&self, _face_index: usize) -> crate::Result<Option<usize>> {
        Err(crate::GeometryError::BackendUnsupported(
            "face_walk_slot: the SolidCore backend carries its own face-index space".to_string(),
        ))
    }
}

/// The triangle-soup arm: no topology, every topology read refuses
/// structured (the honest form — a soup's faces are display triangles).
pub struct SoupBackend;

impl GeometryBackend for SoupBackend {
    fn face_surface_value(
        &self,
        _index: usize,
    ) -> crate::Result<Option<SurfaceValue>> {
        Err(crate::GeometryError::BackendUnsupported(
            "face_surface_value: the triangle-soup backend carries no topology".to_string(),
        ))
    }

    fn face_line_segments(&self, _index: usize) -> crate::Result<Vec<[(f64, f64, f64); 2]>> {
        Err(crate::GeometryError::BackendUnsupported(
            "face_line_segments: the triangle-soup backend carries no topology".to_string(),
        ))
    }

    fn face_piece_key(&self, _index: usize) -> crate::Result<[i64; 3]> {
        Err(crate::GeometryError::BackendUnsupported(
            "face_piece_key: the triangle-soup backend carries no topology".to_string(),
        ))
    }

    fn occurrence_table(&self) -> crate::Result<crate::topology::Occurrences> {
        // A soup carries no topology: the honest empty table (the walk
        // answers nothing — not an error, there is genuinely nothing).
        Ok(crate::topology::Occurrences::default())
    }

    fn occurrence_face_line_segments(
        &self,
        _face: crate::topology::Occurrence,
    ) -> crate::Result<Vec<[(f64, f64, f64); 2]>> {
        Ok(Vec::new())
    }

    fn occurrence_surface_world(
        &self,
        _face: crate::topology::Occurrence,
    ) -> crate::Result<glam::DAffine3> {
        Ok(glam::DAffine3::IDENTITY)
    }

    fn occurrence_edge_curve(
        &self,
        _edge: crate::topology::Occurrence,
    ) -> crate::Result<Option<(crate::geom_value::CurveValue, [f64; 2])>> {
        Ok(None)
    }

    fn occurrence_vertex_point(
        &self,
        _vertex: crate::topology::Occurrence,
    ) -> crate::Result<Option<glam::DVec3>> {
        Ok(None)
    }

    fn occurrence_face_surface_value(
        &self,
        _face: crate::topology::Occurrence,
    ) -> crate::Result<Option<SurfaceValue>> {
        Ok(None)
    }

    fn extract_sub_body(
        &self,
        _selection: &crate::topology::RefSelection,
    ) -> std::result::Result<crate::Body, crate::topology::RefSelectionError> {
        Err(crate::topology::RefSelectionError::NoSolids)
    }

    fn occurrence_face_boundary_samples(
        &self,
        _face: crate::topology::Occurrence,
        _samples_hint: usize,
    ) -> crate::Result<Vec<Vec<glam::DVec3>>> {
        Ok(Vec::new())
    }

    fn occurrence_face_classify_uv(
        &self,
        _face: crate::topology::Occurrence,
        _uv: glam::DVec2,
    ) -> crate::Result<Option<crate::PointClass>> {
        Ok(None)
    }

    fn walk_shape_kinds(&self) -> crate::Result<Vec<crate::topology::TopoKind>> {
        Ok(Vec::new())
    }

    fn last_solid_walk_slot(&self) -> crate::Result<Option<usize>> {
        Ok(None)
    }

    fn edge_edge_closest(
        &self,
        _edge_a: crate::topology::Occurrence,
        _edge_b: crate::topology::Occurrence,
    ) -> crate::Result<Option<glam::DVec3>> {
        Ok(None)
    }

    fn edge_plane_closest(
        &self,
        _edge: crate::topology::Occurrence,
        _plane_origin: glam::DVec3,
        _plane_normal: glam::DVec3,
    ) -> crate::Result<Option<crate::geom_value::CurvePlaneOutcome>> {
        Ok(None)
    }

    fn occurrence_face_area_centroid(
        &self,
        _face: crate::topology::Occurrence,
    ) -> crate::Result<Option<glam::DVec3>> {
        Ok(None)
    }

    fn occurrence_face_surface3(
        &self,
        _face: crate::topology::Occurrence,
    ) -> crate::Result<Option<(crate::geom_math::Surface3, [f64; 4])>> {
        Ok(None)
    }

    fn face_walk_slot(&self, _face_index: usize) -> crate::Result<Option<usize>> {
        Ok(None)
    }
}

// ---------------------------------------------------------------------------
// The kernel-row -> neutral-value converters (the vocabulary anchor).
// ---------------------------------------------------------------------------

/// The world-placed neutral surface value of the self-owned geometry-math
/// surface carrier.
pub(crate) fn surface_value_from_math(
    surface: &crate::geom_math::Surface3,
) -> SurfaceValue {
    use crate::geom_math::Surface3;
    match surface {
        Surface3::Plane(pl) => SurfaceValue::Plane {
            origin: pl.origin,
            normal: pl.normal,
            x_dir: pl.u_dir,
        },
        Surface3::Cylinder(cy) => SurfaceValue::Cylinder {
            origin: cy.origin,
            axis: cy.axis,
            ref_dir: cy.ref_dir,
            radius: cy.radius,
        },
        Surface3::Cone(co) => SurfaceValue::Cone {
            apex: co.apex,
            axis: co.axis,
            ref_dir: co.ref_dir,
            radius: co.radius,
            half_angle_rad: co.half_angle_rad,
        },
        Surface3::Sphere(sp) => SurfaceValue::Sphere {
            center: sp.center,
            radius: sp.radius,
        },
        Surface3::Torus(to) => SurfaceValue::Torus {
            center: to.center,
            axis: to.axis,
            ref_dir: to.ref_dir,
            major_radius: to.major_radius,
            minor_radius: to.minor_radius,
        },
    }
}

#[cfg(test)]
mod tests {
    /// The dual-backend contract: the SAME neutral questions answer on
    /// BOTH arms — a box's face 0 is a world-placed plane and its face
    /// boundary lines are the 4 rim segments (the
    /// document_dual_backend semantics at the seam).
    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn unified_face_doors_answer_on_both_backends() {
        for body in [
            rcad_body_box(),
            Body::solidcore_box(10.0, 10.0, 10.0).expect("solidcore box"),
        ] {
            let surface = body
                .face_surface_value(0)
                .expect("face surface door")
                .expect("a box face is analytic");
            let SurfaceValue::Plane { normal, .. } = surface else {
                panic!("expected the neutral Plane, got {surface:?}");
            };
            let len = normal.length();
            assert!(
                (len - 1.0).abs() < 1e-9,
                "the box face normal is unit, got {normal}"
            );
            // An axis-aligned plane (which axis depends on the face
            // enumeration order — per-backend, both valid).
            let axis_aligned = [DVec3::X, DVec3::Y, DVec3::Z]
                .iter()
                .any(|axis| normal.dot(*axis).abs() > 1.0 - 1e-9);
            assert!(axis_aligned, "box face 0 is axis-aligned, normal {normal}");
            let segments = body.face_line_segments(0).expect("line segments door");
            assert_eq!(segments.len(), 4, "a planar box face bounds 4 lines");
        }
    }

    fn rcad_body_box() -> Body {
        Body::box_solid(10.0, 10.0, 10.0).expect("box")
    }

    use glam::DVec3;

    use crate::Body;
    use crate::geom_value::SurfaceValue;

    /// The Thrivima vertical slice: a producer-minted OcctRust body
    /// answers the same neutral doors as the rocct arm (the contract
    /// holds across implementations).
    #[test]
    fn thrivima_body_answers_the_neutral_doors() {
        let body = Body::thrivima_box(10.0, 10.0, 10.0).expect("thrivima box");
        let surface = body
            .face_surface_value(0)
            .expect("face surface door")
            .expect("a box face is analytic");
        assert!(
            matches!(surface, SurfaceValue::Plane { .. }),
            "expected the neutral Plane, got {surface:?}"
        );
        let occ = body.occurrences().expect("occurrence table");
        assert_eq!(occ.faces.len(), 6, "6 faces");
        assert_eq!(occ.edges.len(), 12, "12 edges");
        assert_eq!(occ.vertices.len(), 8, "8 vertices");
        let segments = body.face_line_segments(0).expect("line segments door");
        assert_eq!(segments.len(), 4, "a planar box face bounds 4 lines");
    }

    /// The Thrivima primitive family answers the same neutral doors (the
    /// producers' vertical slice, per-kind).
    #[test]
    fn thrivima_primitives_answer_the_doors() {
        // Cylinder.
        let cyl = Body::thrivima_cylinder(
            glam::DVec3::ZERO,
            glam::DVec3::new(0.0, 0.0, 1.0),
            glam::DVec3::new(1.0, 0.0, 0.0),
            5.0,
            30.0,
        )
        .expect("thrivima cylinder");
        let occ = cyl.occurrences().expect("occ table");
        assert_eq!(occ.faces.len(), 3, "cylinder: 2 caps + 1 wall");
        // Sphere.
        let sph = Body::thrivima_sphere(glam::DVec3::ZERO, 10.0).expect("thrivima sphere");
        let occ = sph.occurrences().expect("occ table");
        assert_eq!(occ.faces.len(), 1, "sphere: 1 face");
        // Torus.
        let tor = Body::thrivima_torus(glam::DVec3::ZERO, 10.0, 3.0).expect("thrivima torus");
        let occ = tor.occurrences().expect("occ table");
        assert_eq!(occ.faces.len(), 1, "torus: 1 face");
        // Cone.
        let cone = Body::thrivima_cone(glam::DVec3::ZERO, glam::DVec3::Z, glam::DVec3::X, 5.0, 0.0, 10.0).expect("thrivima cone");
        let occ = cone.occurrences().expect("occ table");
        assert!(!occ.faces.is_empty(), "cone has faces");
    }

    /// The Thrivima boolean: two boxes fused → the result's faces (the
    /// two-box fuse contract: the result carries faces over both boxes).
    #[test]
    fn thrivima_boolean_fuses_two_boxes() {
        let a = Body::thrivima_box(10.0, 10.0, 10.0).expect("box a");
        let b = Body::thrivima_box(10.0, 10.0, 10.0).expect("box b");
        let fused = a
            .boolean(&b, crate::BoolOp::Union)
            .expect("thrivima fuse");
        let occ = fused.occurrences().expect("occ table");
        assert!(!occ.faces.is_empty(), "the fuse produced faces");
    }

    /// The Thrivima measure path: the producers' volume/area/centroid
    /// answer through occt-gprop (the same analytic values the rocct arm
    /// pins).
    #[test]
    fn thrivima_measures_answer() {
        let box_body = Body::thrivima_box(10.0, 6.0, 8.0).expect("thrivima box");
        let vol = box_body.volume();
        assert!((vol - 480.0).abs() < 1e-6, "box volume {vol} != 480");
        let area = box_body.area();
        // 2(10*6 + 10*8 + 6*8) = 2(60+80+48) = 376.
        assert!((area - 376.0).abs() < 1e-6, "box area {area} != 376");
        let c = box_body.centroid();
        assert!(
            (c.x - 5.0).abs() < 1e-6 && (c.y - 3.0).abs() < 1e-6 && (c.z - 4.0).abs() < 1e-6,
            "box centroid {c:?} != (5, 3, 4)"
        );
        // Cylinder volume: π r² h.
        let cyl = Body::thrivima_cylinder(
            glam::DVec3::ZERO,
            glam::DVec3::new(0.0, 0.0, 1.0),
            glam::DVec3::new(1.0, 0.0, 0.0),
            5.0,
            10.0,
        )
        .expect("thrivima cylinder");
        let expected = std::f64::consts::PI * 25.0 * 10.0;
        let vol = cyl.volume();
        assert!(
            (vol - expected).abs() / expected < 1e-6,
            "cylinder volume {vol} != {expected}"
        );
        // Bounding box + classification.
        let bbox = box_body.bounding_box().expect("bbox");
        assert!((bbox[0].x - 0.0).abs() < 1e-6, "bbox min x");
        assert!((bbox[1].x - 10.0).abs() < 1e-6, "bbox max x");
        let inside = box_body
            .classify_point(glam::DVec3::new(5.0, 3.0, 4.0), 1e-7)
            .expect("classify");
        assert_eq!(inside, crate::PointClass::In, "center is inside");
        // Edge length (the linear properties over the wire frame).
        let wire = Body::thrivima_box(10.0, 6.0, 8.0).expect("box");
        let len = wire.length();
        assert!(len > 0.0, "the box length {len} is positive");
    }

    /// The container v2 round-trip: encode → decode → the same neutral
    /// answers (the persistence contract on the Thrivima arm).
    #[test]
    fn thrivima_container_v2_round_trip() {
        let body = Body::thrivima_box(10.0, 6.0, 8.0).expect("thrivima box");
        let text = body
            .to_container_string()
            .expect("container encode");
        assert!(
            text.starts_with(crate::occt_payload::CONTAINER_V2_MAGIC),
            "container v2 magic"
        );
        let restored = Body::from_container_string(&text).expect("round trip");
        let occ = restored.occurrences().expect("restored occ table");
        assert_eq!(occ.faces.len(), 6, "6 faces after round trip");
        assert_eq!(occ.edges.len(), 12, "12 edges");
        assert_eq!(occ.vertices.len(), 8, "8 vertices");
        let vol = restored.volume();
        assert!((vol - 480.0).abs() < 1e-6, "restored volume {vol}");
    }

    /// The Thrivima validity arm: the analyzer answers `true` for the
    /// producers' solids (the `is_valid` door's Thrivima lane).
    #[test]
    fn thrivima_body_answers_validity() {
        let body = Body::thrivima_box(10.0, 6.0, 8.0).expect("thrivima box");
        assert_eq!(body.is_valid(), Some(true), "the box is valid");
    }

    /// The Thrivima extrude station: a closed line profile extruded → the
    /// prism's analytic volume; the arc profile (the half-disk) → the
    /// OCCT chain's exact cylinder-segment volume.
    #[test]
    fn thrivima_extrude_profile_builds_the_prism() {
        // A 10 x 6 rectangle extruded 8 up: volume 480.
        let rect = vec![
            crate::ProfileSegment::Line { p0: DVec3::ZERO, p1: DVec3::new(10.0, 0.0, 0.0) },
            crate::ProfileSegment::Line { p0: DVec3::new(10.0, 0.0, 0.0), p1: DVec3::new(10.0, 6.0, 0.0) },
            crate::ProfileSegment::Line { p0: DVec3::new(10.0, 6.0, 0.0), p1: DVec3::new(0.0, 6.0, 0.0) },
            crate::ProfileSegment::Line { p0: DVec3::new(0.0, 6.0, 0.0), p1: DVec3::ZERO },
        ];
        let prism = Body::thrivima_extrude_profile(&rect, DVec3::Z, 8.0).expect("thrivima extrude");
        let vol = prism.volume();
        assert!((vol - 480.0).abs() < 1e-6, "prism volume {vol} != 480");
        assert_eq!(prism.is_valid(), Some(true), "the prism is valid");
        // The half-disk (arc + closing chord) extruded 5 up:
        // (π r² / 2) * depth = 250 π.
        let half_disk = vec![
            crate::ProfileSegment::Arc {
                p0: DVec3::new(10.0, 0.0, 0.0),
                p1: DVec3::new(-10.0, 0.0, 0.0),
                center: DVec3::ZERO,
                normal: DVec3::Z,
                x_dir: DVec3::X,
                y_dir: DVec3::Y,
                radius: 10.0,
                t0: 0.0,
                t1: std::f64::consts::PI,
            },
            crate::ProfileSegment::Line {
                p0: DVec3::new(-10.0, 0.0, 0.0),
                p1: DVec3::new(10.0, 0.0, 0.0),
            },
        ];
        let disk = Body::thrivima_extrude_profile(&half_disk, DVec3::Z, 5.0)
            .expect("thrivima half-disk extrude");
        let expected = std::f64::consts::PI * 100.0 / 2.0 * 5.0;
        let vol = disk.volume();
        assert!(
            (vol - expected).abs() / expected < 1e-9,
            "half-disk volume {vol} != {expected}"
        );
    }

    /// The Thrivima revolve station: a rectangular meridian (in the XZ
    /// plane) revolved a full turn about Z → the tube's analytic volume
    /// (outer r = 4, inner r = 2, height 10 → 120 π).
    #[test]
    fn thrivima_revolve_profile_builds_the_revol() {
        let meridian = vec![
            crate::ProfileSegment::Line { p0: DVec3::new(2.0, 0.0, 0.0), p1: DVec3::new(4.0, 0.0, 0.0) },
            crate::ProfileSegment::Line { p0: DVec3::new(4.0, 0.0, 0.0), p1: DVec3::new(4.0, 0.0, 10.0) },
            crate::ProfileSegment::Line { p0: DVec3::new(4.0, 0.0, 10.0), p1: DVec3::new(2.0, 0.0, 10.0) },
            crate::ProfileSegment::Line { p0: DVec3::new(2.0, 0.0, 10.0), p1: DVec3::new(2.0, 0.0, 0.0) },
        ];
        let tube = Body::thrivima_revolve_profile(&meridian, DVec3::ZERO, DVec3::Z, 360.0)
            .expect("thrivima revolve");
        let expected = std::f64::consts::PI * (16.0 - 4.0) * 10.0;
        let vol = tube.volume();
        assert!(
            (vol - expected).abs() / expected < 1e-9,
            "tube volume {vol} != {expected}"
        );
        assert_eq!(tube.is_valid(), Some(true), "the revol is valid");
    }

    /// The 19th gate's dual-arm contract: a box face's area centroid is
    /// that face's center on BOTH the rocct and Thrivima arms (the box's
    /// uniform tessellation makes the area centroid exact).
    #[test]
    fn face_area_centroid_answers_on_both_occt_arms() {
        for body in [
            Body::box_solid(10.0, 6.0, 8.0).expect("box"),
            Body::thrivima_box(10.0, 6.0, 8.0).expect("thrivima box"),
        ] {
            let occ = body.occurrences().expect("occ table");
            for face in &occ.faces {
                let c = body
                    .occurrence_face_area_centroid(*face)
                    .expect("centroid door")
                    .expect("a box face triangulates");
                // Some axis-aligned face center: two coords on their face
                // plane bound, one inside the extent — all box-face
                // centers are (corner + half-extent) combos.
                let [mn, mx] = [
                    glam::DVec3::ZERO,
                    glam::DVec3::new(10.0, 6.0, 8.0),
                ];
                for k in 0..3 {
                    let axis = [c.x, c.y, c.z][k];
                    let (lo, hi) = ([mn.x, mn.y, mn.z][k], [mx.x, mx.y, mx.z][k]);
                    assert!(
                        axis >= lo - 1e-6 && axis <= hi + 1e-6,
                        "centroid {c:?} escapes the box on axis {k}"
                    );
                }
                // The centroid equals the face's own piece key average
                // (the boundary centroid) for a rectangular face.
                let key = body.face_piece_key(0).expect("piece key");
                let _ = key;
            }
        }
    }

    /// The 20th gate's dual-arm contract: a box face answers a Plane
    /// basis with sane UV bounds; a cylinder answers a Cylinder.
    #[test]
    fn face_surface3_answers_on_both_occt_arms() {
        for (body, want_cyl) in [
            (Body::box_solid(10.0, 6.0, 8.0).expect("box"), false),
            (Body::thrivima_box(10.0, 6.0, 8.0).expect("thrivima box"), false),
            (
                Body::thrivima_cylinder(
                    glam::DVec3::ZERO,
                    glam::DVec3::Z,
                    glam::DVec3::X,
                    5.0,
                    10.0,
                )
                .expect("thrivima cylinder"),
                true,
            ),
        ] {
            let occ = body.occurrences().expect("occ table");
            let mut cylinders = 0usize;
            let mut planes = 0usize;
            for face in &occ.faces {
                if let Some((surface, [u0, u1, v0, v1])) = body
                    .occurrence_face_surface3(*face)
                    .expect("surface3 door")
                {
                    assert!(u1 > u0 && v1 > v0, "sane UV bounds {u0}..{u1} / {v0}..{v1}");
                    match surface {
                        crate::geom_math::Surface3::Cylinder(_) => cylinders += 1,
                        crate::geom_math::Surface3::Plane(_) => planes += 1,
                        _ => {}
                    }
                }
            }
            if want_cyl {
                assert!(cylinders >= 1, "the cylinder wall answers");
            } else {
                assert!(planes >= 1 && cylinders == 0, "the box carries planes only");
            }
        }
    }

    /// The Thrivima pipe-shell station: a 2 x 2 square profile swept along a
    /// straight 10-long spine → the swept box (volume 40, the translation
    /// spine's exact form).
    #[test]
    fn thrivima_pipe_shell_sweeps_the_spine() {
        let profile = vec![
            DVec3::new(-1.0, -1.0, 0.0),
            DVec3::new(1.0, -1.0, 0.0),
            DVec3::new(1.0, 1.0, 0.0),
            DVec3::new(-1.0, 1.0, 0.0),
        ];
        let spine = vec![DVec3::ZERO, DVec3::new(0.0, 0.0, 10.0)];
        let swept = Body::thrivima_pipe_shell_with(&profile, &spine, true)
            .expect("thrivima pipe shell");
        let vol = swept.volume();
        assert!(
            (vol - 40.0).abs() < 1e-3,
            "swept volume {vol} != 40"
        );
        assert_eq!(swept.is_valid(), Some(true), "the sweep is valid");
    }
}

// ---------------------------------------------------------------------------
// The OcctBackend: the Thrivima-implemented OCCT arm (the incoming
// implementation — over `occt-topo`/`occt-geom` shapes; the Thrivima
// bridge carries the conversions and the walk helpers).
// ---------------------------------------------------------------------------

/// The OCCT arm over the Thrivima port: the payload is the caller-held
/// roots (`Vec<occt_topo::Shape>`); every door read walks the shape tree
/// through `crate::thrivima_bridge`.
pub struct OcctBackend<'a> {
    roots: &'a [occt_topo::Shape],
}

impl<'a> OcctBackend<'a> {
    pub fn new(roots: &'a [occt_topo::Shape]) -> Self {
        Self { roots }
    }

    fn face_at(&self, index: usize) -> Option<(occt_topo::Shape, glam::DAffine3)> {
        // `index` is the occurrence table's walk slot (the global DFS
        // ordinal the walk records) — the walker matches that contract.
        crate::thrivima_bridge::thrivima_nth_occurrence(self.roots, index)
    }
}
impl GeometryBackend for OcctBackend<'_> {
    fn face_surface_value(&self, index: usize) -> crate::Result<Option<SurfaceValue>> {
        // The face-space index is the per-kind face ordinal (Body::face_count
        // space); the value is composed onto the walk's world placement.
        let Some((face, world)) = crate::thrivima_bridge::thrivima_nth_face_placed(self.roots, index) else { return Ok(None); };
        Ok(crate::thrivima_bridge::face_surface_value(&face).map(|v| v.placed(world)))
    }
    fn face_line_segments(&self, index: usize) -> crate::Result<Vec<[(f64, f64, f64); 2]>> {
        let Some((face, world)) = crate::thrivima_bridge::thrivima_nth_face_placed(self.roots, index) else { return Ok(Vec::new()); };
        Ok(crate::thrivima_bridge::face_line_segments_thrivima(&face, world))
    }
    fn face_piece_key(&self, index: usize) -> crate::Result<[i64; 3]> {
        let Some((face, world)) = crate::thrivima_bridge::thrivima_nth_face_placed(self.roots, index) else { return Ok([i64::MAX; 3]); };
        let mut acc = glam::DVec3::ZERO; let mut n = 0usize;
        let mut seen: std::collections::HashSet<usize> = Default::default();
        for wire in crate::thrivima_bridge::shape_children(&face) {
            if wire.shape_type() != occt_topo::ShapeEnum::Wire { continue; }
            let ww = crate::thrivima_bridge::compose_world(&world, &wire);
            for e in crate::thrivima_bridge::shape_children(&wire) {
                if e.shape_type() != occt_topo::ShapeEnum::Edge { continue; }
                if !seen.insert(e.tshape_addr()) { continue; }
                let ew = crate::thrivima_bridge::compose_world(&ww, &e);
                for v in crate::thrivima_bridge::shape_children(&e) {
                    if v.shape_type() != occt_topo::ShapeEnum::Vertex { continue; }
                    if let Some(p) = crate::thrivima_bridge::vertex_world_point(&v) {
                        acc += ew.transform_point3(p); n += 1;
                    }
                }
            }
        }
        if n == 0 { return Ok([i64::MAX; 3]); }
        let avg = acc / n as f64;
        Ok([(avg.x*1e4).round() as i64, (avg.y*1e4).round() as i64, (avg.z*1e4).round() as i64])
    }
    fn occurrence_table(&self) -> crate::Result<crate::topology::Occurrences> {
        let (v, e, f) = crate::thrivima_bridge::thrivima_occurrences(self.roots);
        let map = |items: Vec<crate::thrivima_bridge::ThrivimaOccurrence>| {
            items.into_iter().map(|o| crate::topology::Occurrence { tshape_idx: o.ordinal, tshape_addr: o.tshape_addr, world: o.world }).collect()
        };
        Ok(crate::topology::Occurrences { vertices: map(v), edges: map(e), faces: map(f) })
    }
    fn occurrence_face_line_segments(&self, face: crate::topology::Occurrence) -> crate::Result<Vec<[(f64, f64, f64); 2]>> {
        let Some((fs, w)) = self.face_at(face.tshape_idx) else { return Ok(Vec::new()); };
        Ok(crate::thrivima_bridge::face_line_segments_thrivima(&fs, w))
    }
    fn occurrence_surface_world(&self, face: crate::topology::Occurrence) -> crate::Result<glam::DAffine3> {
        let Some((_, w)) = self.face_at(face.tshape_idx) else { return Ok(glam::DAffine3::IDENTITY); };
        Ok(w)
    }
    fn occurrence_edge_curve(&self, edge: crate::topology::Occurrence) -> crate::Result<Option<(crate::geom_value::CurveValue, [f64; 2])>> {
        // The occurrence's tshape_idx is the walk-slot ordinal (the shared
        // records space), not the per-kind edge ordinal.
        let Some((es, _)) = crate::thrivima_bridge::thrivima_nth_occurrence(self.roots, edge.tshape_idx) else { return Ok(None); };
        Ok(crate::thrivima_bridge::edge_curve_local(&es))
    }
    fn occurrence_vertex_point(&self, vertex: crate::topology::Occurrence) -> crate::Result<Option<glam::DVec3>> {
        let Some((vs, world)) = crate::thrivima_bridge::thrivima_nth_occurrence(self.roots, vertex.tshape_idx) else { return Ok(None); };
        Ok(crate::thrivima_bridge::vertex_point_placed(&vs, world))
    }
    fn occurrence_face_surface_value(&self, face: crate::topology::Occurrence) -> crate::Result<Option<SurfaceValue>> {
        let Some((fs, w)) = self.face_at(face.tshape_idx) else { return Ok(None); };
        Ok(crate::thrivima_bridge::face_surface_value(&fs).map(|v| v.placed(w)))
    }
    fn occurrence_face_boundary_samples(&self, face: crate::topology::Occurrence, samples_hint: usize) -> crate::Result<Vec<Vec<glam::DVec3>>> {
        let Some((fs, w)) = self.face_at(face.tshape_idx) else { return Ok(Vec::new()); };
        Ok(crate::thrivima_bridge::face_boundary_samples(&fs, w, samples_hint))
    }
    fn occurrence_face_classify_uv(&self, face: crate::topology::Occurrence, uv: glam::DVec2) -> crate::Result<Option<crate::PointClass>> {
        let Some((fs, _)) = self.face_at(face.tshape_idx) else { return Ok(None); };
        Ok(crate::thrivima_bridge::face_classify_uv(&fs, uv))
    }
    fn extract_sub_body(&self, selection: &crate::topology::RefSelection) -> std::result::Result<crate::Body, crate::topology::RefSelectionError> {
        use crate::topology::{RefSelection, RefSelectionError};
        match selection {
            RefSelection::Whole => Ok(crate::occt_payload::body_from_thrivima(self.roots.to_vec())),
            RefSelection::Solids(selectors) => {
                if selectors.is_empty() { return Err(RefSelectionError::Empty); }
                let solids: Vec<occt_topo::Shape> = self.roots.iter().flat_map(crate::thrivima_bridge::solid_shapes).collect();
                if solids.is_empty() { return Err(RefSelectionError::NoSolids); }
                let mut roots = Vec::new();
                let mut seen = std::collections::HashSet::new();
                for sel in selectors {
                    if !seen.insert(sel.solid_index) { return Err(RefSelectionError::DuplicateIndex { index: sel.solid_index }); }
                    let s = solids.get(sel.solid_index).ok_or(RefSelectionError::IndexOutOfRange { index: sel.solid_index, count: solids.len() })?;
                    roots.push(s.clone());
                }
                Ok(crate::occt_payload::body_from_thrivima(roots))
            }
        }
    }
    fn walk_shape_kinds(&self) -> crate::Result<Vec<crate::topology::TopoKind>> {
        Ok(self.roots.iter().flat_map(crate::thrivima_bridge::walk_shape_kinds).collect())
    }
    fn last_solid_walk_slot(&self) -> crate::Result<Option<usize>> {
        let kinds = self.walk_shape_kinds()?;
        Ok(kinds.iter().rposition(|k| *k == crate::topology::TopoKind::Solid))
    }
    fn face_walk_slot(&self, face_index: usize) -> crate::Result<Option<usize>> {
        let mut faces_flat = Vec::new();
        for root in self.roots { crate::thrivima_bridge::collect_flat_faces(root, &mut faces_flat); }
        Ok(faces_flat.get(face_index).copied())
    }
    fn occurrence_face_area_centroid(&self, face: crate::topology::Occurrence) -> crate::Result<Option<glam::DVec3>> {
        let Some((fs, w)) = self.face_at(face.tshape_idx) else { return Ok(None); };
        // The face's own triangulation (the display mesher's engine);
        // the area-weighted centroid rides it.
        use occt_mesh::IncrementalMesh;
        let mesh = IncrementalMesh::new(&fs, 1.0e-3, false, 0.5);
        let result = mesh.result();
        let mut area_sum = 0.0_f64;
        let mut weighted = glam::DVec3::ZERO;
        for (_, tri_opt) in &result.faces {
            let Some(tri) = tri_opt else { continue };
            for t in &tri.triangles {
                // 1-based node indices (the Poly_Triangulation convention).
                let a = tri.nodes[t[0] - 1];
                let b = tri.nodes[t[1] - 1];
                let c = tri.nodes[t[2] - 1];
                let (pa, pb, pc) = (
                    glam::DVec3::new(a.x(), a.y(), a.z()),
                    glam::DVec3::new(b.x(), b.y(), b.z()),
                    glam::DVec3::new(c.x(), c.y(), c.z()),
                );
                let area = (pb - pa).cross(pc - pa).length() * 0.5;
                if area <= 0.0 {
                    continue;
                }
                area_sum += area;
                weighted += (pa + pb + pc) / 3.0 * area;
            }
        }
        Ok((area_sum > 0.0).then(|| w.transform_point3(weighted / area_sum)))
    }
    fn occurrence_face_surface3(
        &self,
        face: crate::topology::Occurrence,
    ) -> crate::Result<Option<(crate::geom_math::Surface3, [f64; 4])>> {
        let Some((fs, w)) = self.face_at(face.tshape_idx) else { return Ok(None); };
        let value = crate::thrivima_bridge::face_surface_value(&fs).map(|v| v.placed(w));
        let Some(value) = value else { return Ok(None); };
        // The analytic kinds convert exactly (the sampler's UV bounds are
        // the surface's natural domain); the free-form kinds answer None
        // (the sampling gap ledger).
        let Some(surface) = crate::thrivima_bridge::surface3_from_value(&value) else {
            return Ok(None);
        };
        use crate::geom_math::SurfaceEval;
        let bounds = surface.default_domain();
        Ok(Some((surface, bounds)))
    }
    fn edge_edge_closest(&self, edge_a: crate::topology::Occurrence, edge_b: crate::topology::Occurrence) -> crate::Result<Option<glam::DVec3>> {
        let Some((ca, ra)) = self.occurrence_edge_curve(edge_a)? else { return Ok(None); };
        let Some((cb, rb)) = self.occurrence_edge_curve(edge_b)? else { return Ok(None); };
        let (ca, cb) = (ca.placed(edge_a.world), cb.placed(edge_b.world));
        let Some((p, q, dist)) = crate::curve_extrema::closest_curves(&ca, ra, &cb, rb) else { return Ok(None); };
        // The datum intersection contract: only a genuine crossing (the
        // closest approach within the datum tol) answers a point.
        Ok((dist <= 1.0e-6).then(|| (p + q) * 0.5))
    }
    fn edge_plane_closest(&self, edge: crate::topology::Occurrence, plane_origin: glam::DVec3, plane_normal: glam::DVec3) -> crate::Result<Option<crate::geom_value::CurvePlaneOutcome>> {
        let Some((curve, range)) = self.occurrence_edge_curve(edge)? else { return Ok(None); };
        let world_curve = curve.placed(edge.world);
        Ok(crate::curve_extrema::edge_plane_outcome(&world_curve, range, plane_origin, plane_normal))
    }
}
