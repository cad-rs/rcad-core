//! The Thrivima bridge: the `occt-*`-side conversions and the walk helpers
//! the Thrivima backend arm builds on. The payload model is Thrivima's own
//! (Arc TShapes + real Locations — no pool table); every read here converts
//! into the neutral vocabulary ([`crate::geom_value`]) at the seam.

use glam::{DVec3, DAffine3};

use occt_topo::ShapeEnum;

use crate::geom_value::{CurveValue, SurfaceValue};

// ---------------------------------------------------------------------------
// The gp accessors → DVec3 (each gp type carries x()/y()/z()).
// ---------------------------------------------------------------------------

fn pnt3(p: &occt_gp::Pnt) -> DVec3 {
    DVec3::new(p.x(), p.y(), p.z())
}

fn dir3(d: &occt_gp::Dir) -> DVec3 {
    DVec3::new(d.x(), d.y(), d.z())
}

fn ax3_frame(a: &occt_gp::Ax3) -> (DVec3, DVec3, DVec3, DVec3) {
    // (origin, normal/Z, x/U, y/V) — the Ax3's own accessors.
    (
        pnt3(a.location()),
        dir3(a.direction()),
        dir3(a.x_direction()),
        dir3(a.y_direction()),
    )
}

fn ax2_frame(a: &occt_gp::Ax2) -> (DVec3, DVec3, DVec3, DVec3) {
    (
        pnt3(a.location()),
        dir3(a.direction()),
        dir3(a.x_direction()),
        dir3(a.y_direction()),
    )
}

// ---------------------------------------------------------------------------
// occt-geom → neutral value conversions (the Thrivima-side vocabulary anchor;
// the rocct-side twins live in backend_ops.rs).
// ---------------------------------------------------------------------------

/// The world-placed neutral surface value of a Thrivima surface.
pub fn surface_value_from_occt(surface: &occt_geom::Surface) -> SurfaceValue {
    use occt_geom::Surface as S;
    match surface {
        S::Plane(pl) => {
            let (origin, normal, x_dir, _) = ax3_frame(pl.position());
            SurfaceValue::Plane { origin, normal, x_dir }
        }
        S::Cylinder(c) => {
            let (origin, axis, ref_dir, _) = ax3_frame(c.position());
            SurfaceValue::Cylinder { origin, axis, ref_dir, radius: c.radius() }
        }
        S::Cone(c) => {
            let (apex_frame_o, axis, ref_dir, _) = ax3_frame(c.position());
            // The neutral Cone carries the apex: the Thrivima cone is
            // (Ax3, radius, semi-angle) — the apex sits at origin -
            // radius/tan(half_angle) along the axis.
            let half = c.semi_angle();
            let radius = c.ref_radius();
            let apex = apex_frame_o - axis * (radius / half.tan());
            SurfaceValue::Cone { apex, axis, ref_dir, radius, half_angle_rad: half }
        }
        S::Sphere(s) => {
            let (origin, _, _, _) = ax3_frame(s.position());
            SurfaceValue::Sphere { center: origin, radius: s.radius() }
        }
        S::Torus(t) => {
            let (center, axis, ref_dir, _) = ax3_frame(t.position());
            SurfaceValue::Torus {
                center,
                axis,
                ref_dir,
                major_radius: t.major_radius(),
                minor_radius: t.minor_radius(),
            }
        }
        _ => SurfaceValue::Other,
    }
}

/// The LOCAL neutral curve value of a Thrivima curve (the caller composes
/// the world — the analytic carriers are frame-relative, same as the
/// rocct-side form).
pub fn curve_value_from_occt(curve: &occt_geom::Curve) -> CurveValue {
    use occt_geom::Curve as C;
    match curve {
        C::Line(l) => CurveValue::Line {
            origin: pnt3(l.position().location()),
            direction: dir3(l.position().direction()),
        },
        C::Circle(c) => {
            let (center, normal, x_dir, _) = ax2_frame(c.position());
            CurveValue::Circle { center, normal, x_dir, radius: c.radius() }
        }
        C::Ellipse(e) => {
            let (center, normal, major_dir, _) = ax2_frame(e.position());
            CurveValue::Ellipse {
                center,
                normal,
                major_dir,
                major_radius: e.major_radius(),
                minor_radius: e.minor_radius(),
            }
        }
        C::Hyperbola(h) => {
            let (center, normal, major_dir, _) = ax2_frame(h.position());
            CurveValue::Hyperbola {
                center,
                normal,
                major_dir,
                semi_major: h.major_radius(),
                semi_minor: h.minor_radius(),
            }
        }
        C::Parabola(p) => {
            let (vertex, normal, axis_dir, _) = ax2_frame(p.position());
            // Thrivima carries the focal length; the repo's Parabola form
            // carries focal_param = 2 × focal.
            CurveValue::Parabola {
                vertex,
                normal,
                axis_dir,
                focal_param: 2.0 * p.focal(),
            }
        }
        C::BSpline(_) => CurveValue::Bspline,
        C::Bezier(_) => CurveValue::Bezier,
        C::Trimmed(_) => CurveValue::Trimmed,
        C::Offset(_) => CurveValue::Other,
    }
}

// ---------------------------------------------------------------------------
// The Thrivima shape-tree walk helpers (the read path primitives the
// backend arm builds on). The model: Shape = Arc<TShape> + Location +
// Orientation; children live on the TShape.
// ---------------------------------------------------------------------------

/// The kind of a Thrivima shape (the neutral kind vocabulary).
pub fn shape_kind(s: &occt_topo::Shape) -> crate::topology::TopoKind {
    use occt_topo::ShapeEnum;
    match s.shape_type() {
        ShapeEnum::Vertex => crate::topology::TopoKind::Vertex,
        ShapeEnum::Edge => crate::topology::TopoKind::Edge,
        ShapeEnum::Wire => crate::topology::TopoKind::Wire,
        ShapeEnum::Face => crate::topology::TopoKind::Face,
        ShapeEnum::Shell => crate::topology::TopoKind::Shell,
        ShapeEnum::Solid => crate::topology::TopoKind::Solid,
        ShapeEnum::CompSolid => crate::topology::TopoKind::CompSolid,
        ShapeEnum::Compound => crate::topology::TopoKind::Compound,
        // The null-shape sentinel kind (a null Shape's shape_type()); the
        // walk skips these before the kind query ever fires.
        ShapeEnum::Shape => crate::topology::TopoKind::Compound,
    }
}

/// The composed world placement of a Thrivima shape occurrence: the
/// location transformation matrix (identity for a directly-placed shape).
pub fn shape_world(s: &occt_topo::Shape) -> DAffine3 {
    let t = s.location().transformation();
    // The 3x3 rotation/scale part + the translation column (col 4 rows
    // 1-3); row 4 is the affine row [0 0 0 1].
    let mut cols = [[0.0f64; 3]; 3];
    for r in 1..=3i32 {
        for c in 1..=3i32 {
            cols[(c - 1) as usize][(r - 1) as usize] = t.value(r, c).unwrap_or(0.0);
        }
    }
    let translation = DVec3::new(
        t.value(1, 4).unwrap_or(0.0),
        t.value(2, 4).unwrap_or(0.0),
        t.value(3, 4).unwrap_or(0.0),
    );
    DAffine3::from_mat3_translation(
        glam::DMat3::from_cols_array_2d(&cols),
        translation,
    )
}

/// The direct children of a Thrivima shape (the TShape's children snapshot
/// composed with the parent's orientation/location — the TopoDS_Iterator
/// cumOri/cumLoc rule).
pub fn shape_children(s: &occt_topo::Shape) -> Vec<occt_topo::Shape> {
    s.tshape()
        .map(|t| t.children().iter().cloned().collect())
        .unwrap_or_default()
}

/// The vertex occurrence's world-placed point.
pub fn vertex_world_point(s: &occt_topo::Shape) -> Option<DVec3> {
    let vd = s.tshape()?.vertex_data()?;
    Some(shape_world(s).transform_point3(pnt3(&vd.pnt)))
}

/// The vertex occurrence's world point under an explicit composed
/// placement (the walk-window form: the occurrence door passes the walk's
/// composed world — the shape's own location is already inside it).
pub fn vertex_point_placed(s: &occt_topo::Shape, world: DAffine3) -> Option<DVec3> {
    let vd = s.tshape()?.vertex_data()?;
    Some(world.transform_point3(pnt3(&vd.pnt)))
}

/// The edge occurrence's LOCAL curve in the neutral form plus its range:
/// the 3D-curve row of the edge's representation list (the first
/// `Curve3D` entry); when the edge carries no direct 3D row (a cylinder's
/// rim lives only as pcurves on its faces), the pcurve row synthesizes
/// through the brepadaptor's curve-on-surface composition (the
/// BRepAdaptor_Curve semantics — the analytic kinds come back exact).
pub fn edge_curve_local(
    s: &occt_topo::Shape,
) -> Option<(CurveValue, [f64; 2])> {
    let ed = s.tshape()?.edge_data()?;
    for rep in &ed.curves {
        if let occt_topo::brep::CurveRepresentation::Curve3D { g, curve } = rep {
            let range = [g.first, g.last];
            let value = match curve {
                Some(c) => curve_value_from_occt(c),
                None => continue,
            };
            return Some((value, range));
        }
    }
    for rep in &ed.curves {
        let (g, pcurve, surface) = match rep {
            occt_topo::brep::CurveRepresentation::CurveOnSurface {
                g, pcurve, surface, ..
            } => (g, pcurve, surface),
            occt_topo::brep::CurveRepresentation::CurveOnClosedSurface {
                g, pcurve, surface, ..
            } => (g, pcurve, surface),
            _ => continue,
        };
        let Some(surface) = surface else { continue };
        let value = pcurve_on_surface_value(pcurve, surface);
        if let Some(value) = value {
            return Some((value, [g.first, g.last]));
        }
    }
    None
}

/// The 3D value of a pcurve-on-surface row: the brepadaptor composition
/// (the 2D curve evaluated over the surface — the analytic Line/Circle
/// kinds extract exactly, the rest fall back to the sampled BSpline form
/// through the sampled-interpolation bridge).
fn pcurve_on_surface_value(
    pcurve: &std::sync::Arc<occt_geom::geom2d::Curve2d>,
    surface: &std::sync::Arc<occt_geom::Surface>,
) -> Option<CurveValue> {
    use occt_brepadaptor::{Curve2dAdaptor, CurveOnSurface, SurfaceAdaptor};
    let c2 = occt_geom::adaptor2d::Geom2dAdaptorCurve::new(pcurve).ok()?;
    let sa = occt_geom::adaptor_surface::GeomAdaptorSurface::new(surface).ok()?;
    let composed = CurveOnSurface::new(Curve2dAdaptor::from(c2), SurfaceAdaptor::from(sa)).ok()?;
    match composed.get_type() {
        occt_geom::adaptor::CurveType::Line => {
            let lin = composed.line().ok()?;
            Some(CurveValue::Line {
                origin: pnt3(lin.location()),
                direction: dir3(lin.direction()),
            })
        }
        occt_geom::adaptor::CurveType::Circle => {
            let circ = composed.circle().ok()?;
            let (center, normal, x_dir, _) = ax2_frame(circ.position());
            Some(CurveValue::Circle {
                center,
                normal,
                x_dir,
                radius: circ.radius(),
            })
        }
        _ => None,
    }
}

/// The face's analytic surface in its OWN face frame: the surface row
/// composed with the face data's own `TFace.location` (the surface-to-face
/// placement). The caller composes the walk's world placement
/// (`shape_world`) — the face shape's own location is part of that
/// composed world, never applied twice here.
pub fn face_surface_value(s: &occt_topo::Shape) -> Option<SurfaceValue> {
    let fd = s.tshape()?.face_data()?;
    let surface = fd.surface.as_ref()?;
    let value = surface_value_from_occt(surface);
    // The face's own surface location (TFace.location): the surface
    // frame relative to the face; the occurrence/walk placement is the
    // caller's compose.
    let surf_trsf = fd.location.transformation();
    let mut cols = [[0.0f64; 3]; 3];
    for r in 1..=3i32 {
        for c in 1..=3i32 {
            cols[(c - 1) as usize][(r - 1) as usize] = surf_trsf.value(r, c).unwrap_or(0.0);
        }
    }
    let surf_loc = DAffine3::from_mat3_translation(
        glam::DMat3::from_cols_array_2d(&cols),
        DVec3::new(
            surf_trsf.value(1, 4).unwrap_or(0.0),
            surf_trsf.value(2, 4).unwrap_or(0.0),
            surf_trsf.value(3, 4).unwrap_or(0.0),
        ),
    );
    let w = surf_loc;
    Some(match value {
        SurfaceValue::Plane { origin, normal, x_dir } => SurfaceValue::Plane {
            origin: w.transform_point3(origin),
            normal: w.transform_vector3(normal).normalize_or_zero(),
            x_dir: w.transform_vector3(x_dir).normalize_or_zero(),
        },
        SurfaceValue::Cylinder { origin, axis, ref_dir, radius } => SurfaceValue::Cylinder {
            origin: w.transform_point3(origin),
            axis: w.transform_vector3(axis).normalize_or_zero(),
            ref_dir: w.transform_vector3(ref_dir).normalize_or_zero(),
            radius,
        },
        SurfaceValue::Cone { apex, axis, ref_dir, radius, half_angle_rad } => SurfaceValue::Cone {
            apex: w.transform_point3(apex),
            axis: w.transform_vector3(axis).normalize_or_zero(),
            ref_dir: w.transform_vector3(ref_dir).normalize_or_zero(),
            radius,
            half_angle_rad,
        },
        SurfaceValue::Sphere { center, radius } => SurfaceValue::Sphere {
            center: w.transform_point3(center),
            radius,
        },
        SurfaceValue::Torus { center, axis, ref_dir, major_radius, minor_radius } => {
            SurfaceValue::Torus {
                center: w.transform_point3(center),
                axis: w.transform_vector3(axis).normalize_or_zero(),
                ref_dir: w.transform_vector3(ref_dir).normalize_or_zero(),
                major_radius,
                minor_radius,
            }
        }
        other => other,
    })
}

/// The LINE-edge world segments of one Thrivima face occurrence.
pub fn face_line_segments_thrivima(
    face: &occt_topo::Shape,
    face_world: DAffine3,
) -> Vec<[(f64, f64, f64); 2]> {
    let mut out = Vec::new();
    let mut seen: std::collections::HashSet<usize> = std::collections::HashSet::new();
    for wire in shape_children(face) {
        if wire.shape_type() != occt_topo::ShapeEnum::Wire {
            continue;
        }
        let wire_world = compose(&face_world, &wire);
        for e in shape_children(&wire) {
            if e.shape_type() != occt_topo::ShapeEnum::Edge {
                continue;
            }
            if !seen.insert(e.tshape_addr()) {
                continue;
            }
            let Some((CurveValue::Line { origin, direction }, range)) =
                edge_curve_local(&e)
            else {
                continue;
            };
            let world = compose(&wire_world, &e);
            let p0 = world.transform_point3(origin + direction * range[0]);
            let p1 = world.transform_point3(origin + direction * range[1]);
            out.push([(p0.x, p0.y, p0.z), (p1.x, p1.y, p1.z)]);
        }
    }
    out
}

fn compose(parent: &DAffine3, child: &occt_topo::Shape) -> DAffine3 {
    // parent_world × child_location (the TopoDS_Iterator cumLoc rule).
    let t = child.location().transformation();
    let mut cols = [[0.0f64; 3]; 3];
    for r in 1..=3i32 {
        for c in 1..=3i32 {
            cols[(c - 1) as usize][(r - 1) as usize] = t.value(r, c).unwrap_or(0.0);
        }
    }
    let translation = DVec3::new(
        t.value(1, 4).unwrap_or(0.0),
        t.value(2, 4).unwrap_or(0.0),
        t.value(3, 4).unwrap_or(0.0),
    );
    let child_loc = DAffine3::from_mat3_translation(
        glam::DMat3::from_cols_array_2d(&cols),
        translation,
    );
    *parent * child_loc
}

// ---------------------------------------------------------------------------
// The Thrivima backend arm: the payload is `Vec<occt_topo::Shape>` (the
// caller-held roots); every door read walks the shape tree through the
// helpers above. The occurrence semantics mirror the OCCT-form table
// (identity = TShape + world placement, dedup across the result, located
// instances distinct).
// ---------------------------------------------------------------------------

/// One occurrence in the Thrivima walk table: the DFS ordinal plus the
/// composed world placement (the neutral record — the `tshape_idx` slot
/// is the walk-table ordinal, distinct from the rocct pool's numbering).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThrivimaOccurrence {
    pub ordinal: usize,
    /// The shared TShape address (the located-instance identity).
    pub tshape_addr: usize,
    pub world: DAffine3,
}

/// The DFS occurrence walk over the Thrivima roots: pre-order, deduped by
/// TShape identity + world placement bits (the IsSame rule — orientation
/// absent from identity, located instances distinct), retired-slot
/// semantics not applicable (Thrivima has no pool retirement).
/// The world-placement identity key (the bits of the composed affine —
/// the occurrence dedup's location half).
fn world_key(world: &DAffine3) -> [u64; 12] {
    let mut out = [0u64; 12];
    for (i, v) in world.to_cols_array().iter().enumerate() {
        out[i] = v.to_bits();
    }
    out
}

/// One placed occurrence of the Thrivima walk: the shape handle, the
/// composed world placement, the composed orientation sign (+1 Forward,
/// -1 Reversed) and the global walk ordinal (the same numbering as
/// [`ThrivimaOccurrence::ordinal`]).
#[derive(Debug, Clone)]
pub struct ThrivimaPlacedOccurrence {
    pub ordinal: usize,
    pub shape: occt_topo::Shape,
    pub world: DAffine3,
    pub orientation_sign: f64,
}

/// The placed occurrence walk: the same DFS + (TShape, world) dedup
/// ordering as [`thrivima_occurrences`], carrying the shape handle and the
/// composed orientation sign alongside the world placement (the
/// tessellation pipeline's face/edge read).
pub fn thrivima_placed_occurrences(
    roots: &[occt_topo::Shape],
) -> (
    Vec<ThrivimaPlacedOccurrence>,
    Vec<ThrivimaPlacedOccurrence>,
    Vec<ThrivimaPlacedOccurrence>,
) {
    use occt_topo::ShapeEnum;
    let mut vertices = Vec::new();
    let mut edges = Vec::new();
    let mut faces = Vec::new();
    let mut seen: std::collections::HashSet<(usize, [u64; 12])> = Default::default();
    #[allow(clippy::too_many_arguments)]
    fn walk(
        s: &occt_topo::Shape,
        parent: DAffine3,
        parent_orient: occt_topo::Orientation,
        ordinal: &mut usize,
        seen: &mut std::collections::HashSet<(usize, [u64; 12])>,
        vertices: &mut Vec<ThrivimaPlacedOccurrence>,
        edges: &mut Vec<ThrivimaPlacedOccurrence>,
        faces: &mut Vec<ThrivimaPlacedOccurrence>,
    ) {
        let world = compose(&parent, s);
        let key = (s.tshape_addr(), world_key(&world));
        if !seen.insert(key) {
            return;
        }
        let orient = parent_orient.compose(s.orientation());
        let sign = if orient == occt_topo::Orientation::Reversed {
            -1.0
        } else {
            1.0
        };
        let record = |ordinal: &mut usize| ThrivimaPlacedOccurrence {
            ordinal: *ordinal,
            shape: s.clone(),
            world,
            orientation_sign: sign,
        };
        match s.shape_type() {
            ShapeEnum::Compound | ShapeEnum::CompSolid | ShapeEnum::Solid | ShapeEnum::Shell => {
                for c in shape_children(s) {
                    walk(&c, world, orient, ordinal, seen, vertices, edges, faces);
                }
            }
            ShapeEnum::Face => {
                faces.push(record(ordinal));
                *ordinal += 1;
                for w in shape_children(s) {
                    walk(&w, world, orient, ordinal, seen, vertices, edges, faces);
                }
            }
            ShapeEnum::Wire => {
                for e in shape_children(s) {
                    walk(&e, world, orient, ordinal, seen, vertices, edges, faces);
                }
            }
            ShapeEnum::Edge => {
                edges.push(record(ordinal));
                *ordinal += 1;
                for v in shape_children(s) {
                    walk(&v, world, orient, ordinal, seen, vertices, edges, faces);
                }
            }
            ShapeEnum::Vertex => {
                vertices.push(record(ordinal));
                *ordinal += 1;
            }
            _ => {}
        }
    }
    let mut ordinal = 0usize;
    for root in roots {
        walk(
            root,
            DAffine3::IDENTITY,
            occt_topo::Orientation::Forward,
            &mut ordinal,
            &mut seen,
            &mut vertices,
            &mut edges,
            &mut faces,
        );
    }
    (vertices, edges, faces)
}

pub fn thrivima_occurrences(roots: &[occt_topo::Shape]) -> (Vec<ThrivimaOccurrence>, Vec<ThrivimaOccurrence>, Vec<ThrivimaOccurrence>) {
    let mut vertices = Vec::new();
    let mut edges = Vec::new();
    let mut faces = Vec::new();
    let mut seen: std::collections::HashSet<(usize, [u64; 12])> = Default::default();
    fn walk(
        s: &occt_topo::Shape,
        parent: DAffine3,
        ordinal: &mut usize,
        seen: &mut std::collections::HashSet<(usize, [u64; 12])>,
        vertices: &mut Vec<ThrivimaOccurrence>,
        edges: &mut Vec<ThrivimaOccurrence>,
        faces: &mut Vec<ThrivimaOccurrence>,
    ) {
        use occt_topo::ShapeEnum;
        let world = compose(&parent, s);
        let key = (s.tshape_addr(), world_key(&world));
        if !seen.insert(key) {
            return;
        }
        let record = |ordinal: &mut usize| {
            let occ = ThrivimaOccurrence { ordinal: *ordinal, tshape_addr: s.tshape_addr(), world };
            *ordinal += 1;
            occ
        };
        match s.shape_type() {
            ShapeEnum::Compound | ShapeEnum::CompSolid => {
                for c in shape_children(s) {
                    walk(&c, world, ordinal, seen, vertices, edges, faces);
                }
            }
            ShapeEnum::Solid => {
                for sh in shape_children(s) {
                    walk(&sh, world, ordinal, seen, vertices, edges, faces);
                }
            }
            ShapeEnum::Shell => {
                for f in shape_children(s) {
                    walk(&f, world, ordinal, seen, vertices, edges, faces);
                }
            }
            ShapeEnum::Face => {
                faces.push(record(ordinal));
                for w in shape_children(s) {
                    walk(&w, world, ordinal, seen, vertices, edges, faces);
                }
            }
            ShapeEnum::Wire => {
                for e in shape_children(s) {
                    walk(&e, world, ordinal, seen, vertices, edges, faces);
                }
            }
            ShapeEnum::Edge => {
                edges.push(record(ordinal));
                for v in shape_children(s) {
                    walk(&v, world, ordinal, seen, vertices, edges, faces);
                }
            }
            ShapeEnum::Vertex => {
                vertices.push(record(ordinal));
            }
            _ => {}
        }
    }
    let mut ordinal = 0usize;
    for root in roots {
        // walk composes the root's own location itself.
        walk(root, DAffine3::IDENTITY, &mut ordinal, &mut seen, &mut vertices, &mut edges, &mut faces);
    }
    (vertices, edges, faces)
}

/// The occurrence at the walk slot `index` (the same DFS + dedup +
/// record order as [`thrivima_occurrences`], whose `tshape_idx` IS this
/// global walk ordinal): the shape and its composed world placement.
/// `None` past the walk's end.
pub fn thrivima_nth_occurrence(
    roots: &[occt_topo::Shape],
    index: usize,
) -> Option<(occt_topo::Shape, DAffine3)> {
    let mut seen: std::collections::HashSet<(usize, [u64; 12])> = Default::default();
    let mut ordinal = 0usize;
    fn walk(
        s: &occt_topo::Shape,
        parent: DAffine3,
        seen: &mut std::collections::HashSet<(usize, [u64; 12])>,
        ordinal: &mut usize,
        index: usize,
    ) -> Option<(occt_topo::Shape, DAffine3)> {
        let world = compose(&parent, s);
        let key = (s.tshape_addr(), {
            let mut out = [0u64; 12];
            for (i, v) in world.to_cols_array().iter().enumerate() {
                out[i] = v.to_bits();
            }
            out
        });
        if !seen.insert(key) {
            return None;
        }
        use occt_topo::ShapeEnum;
        let records = matches!(
            s.shape_type(),
            ShapeEnum::Face | ShapeEnum::Edge | ShapeEnum::Vertex
        );
        let found = records && *ordinal == index;
        if records {
            *ordinal += 1;
        }
        if found {
            return Some((s.clone(), world));
        }
        for c in shape_children(s) {
            if let Some(hit) = walk(&c, world, seen, ordinal, index) {
                return Some(hit);
            }
        }
        None
    }
    for root in roots {
        if let Some(hit) = walk(root, DAffine3::IDENTITY, &mut seen, &mut ordinal, index) {
            return Some(hit);
        }
    }
    None
}

/// The occurrence at the walk slot `index`, located by the ORIGINAL
/// `TopLoc_Location` chain (parent location × child location) instead of a
/// reconstructed affine. A dress-up builder identifies a sub-shape by its
/// `Location` datum identity, so an affine-derived location (a fresh
/// `Datum3D`) does not compare equal even when the transformation matches;
/// this form keeps the datum Arcs from the shape tree.
pub fn thrivima_nth_occurrence_located(
    roots: &[occt_topo::Shape],
    index: usize,
) -> Option<occt_topo::Shape> {
    // The dedup key is the SAME as `thrivima_nth_occurrence`'s (TShape +
    // composed world affine), so the ordinal matches the occurrence table
    // even when two placements share a transformation; the returned shape
    // keeps the original Location chain for the builder's identity check.
    let mut seen: std::collections::HashSet<(usize, [u64; 12])> = Default::default();
    let mut ordinal = 0usize;
    fn walk(
        s: &occt_topo::Shape,
        parent: &DAffine3,
        parent_loc: &occt_topo::Location,
        seen: &mut std::collections::HashSet<(usize, [u64; 12])>,
        ordinal: &mut usize,
        index: usize,
    ) -> Option<occt_topo::Shape> {
        let world = compose(parent, s);
        let at = parent_loc.multiplied(&s.location());
        let mut bits = [0u64; 12];
        for (i, v) in world.to_cols_array().iter().enumerate() {
            bits[i] = v.to_bits();
        }
        if !seen.insert((s.tshape_addr(), bits)) {
            return None;
        }
        use occt_topo::ShapeEnum;
        let records = matches!(
            s.shape_type(),
            ShapeEnum::Face | ShapeEnum::Edge | ShapeEnum::Vertex
        );
        let found = records && *ordinal == index;
        if records {
            *ordinal += 1;
        }
        if found {
            return Some(s.located(at));
        }
        for c in shape_children(s) {
            if let Some(hit) = walk(&c, &world, &at, seen, ordinal, index) {
                return Some(hit);
            }
        }
        None
    }
    for root in roots {
        if let Some(hit) = walk(
            root,
            &DAffine3::IDENTITY,
            &occt_topo::Location::default(),
            &mut seen,
            &mut ordinal,
            index,
        ) {
            return Some(hit);
        }
    }
    None
}

/// The world placement composed with a child shape (the public form the
/// backend arm uses).
pub fn compose_world(parent: &DAffine3, child: &occt_topo::Shape) -> DAffine3 {
    compose(parent, child)
}

/// The direct solids under a root (the extract door's selection space).
pub fn solid_shapes(root: &occt_topo::Shape) -> Vec<occt_topo::Shape> {
    use occt_topo::ShapeEnum;
    let mut out = Vec::new();
    if root.shape_type() == ShapeEnum::Solid {
        out.push(root.clone());
    }
    for c in shape_children(root) {
        out.extend(solid_shapes(&c));
    }
    out
}

/// The kinds of every walk slot under a root (DFS, deduped by handle).
pub fn walk_shape_kinds(root: &occt_topo::Shape) -> Vec<crate::topology::TopoKind> {
    let mut out = Vec::new();
    let mut seen: std::collections::HashSet<usize> = Default::default();
    fn walk(s: &occt_topo::Shape, seen: &mut std::collections::HashSet<usize>, out: &mut Vec<crate::topology::TopoKind>) {
        if !seen.insert(s.tshape_addr()) {
            return;
        }
        out.push(shape_kind(s));
        for c in shape_children(s) {
            walk(&c, seen, out);
        }
    }
    walk(root, &mut seen, &mut out);
    out
}

/// The kinds with their walk-table ordinals (the structured walk).
pub fn walk_shape_kinds_structured(root: &occt_topo::Shape) -> Vec<(usize, crate::topology::TopoKind)> {
    let mut out = Vec::new();
    let mut seen: std::collections::HashSet<usize> = Default::default();
    fn walk(s: &occt_topo::Shape, ordinal: &mut usize, seen: &mut std::collections::HashSet<usize>, out: &mut Vec<(usize, crate::topology::TopoKind)>) {
        let slot = *ordinal;
        *ordinal += 1;
        if !seen.insert(s.tshape_addr()) {
            return;
        }
        out.push((slot, shape_kind(s)));
        for c in shape_children(s) {
            walk(&c, ordinal, seen, out);
        }
    }
    let mut ordinal = 0usize;
    walk(root, &mut ordinal, &mut seen, &mut out);
    out
}

/// The flattened (solid -> shell -> face) walk's face walk slots (the
/// display pick enumeration).
pub fn collect_flat_faces(root: &occt_topo::Shape, out: &mut Vec<usize>) {
    let kinds = walk_shape_kinds_structured(root);
    for (slot, kind) in kinds {
        if kind == crate::topology::TopoKind::Solid
            || kind == crate::topology::TopoKind::Shell
        {
            continue;
        }
        if kind == crate::topology::TopoKind::Face {
            out.push(slot);
        }
    }
}

/// The `ordinal`-th edge occurrence of the Thrivima walk (the edge read's
/// shape): the per-kind ordinal resolves through the occurrence table to
/// its walk slot, then the walk-slot walker.
pub fn thrivima_nth_edge(roots: &[occt_topo::Shape], ordinal: usize) -> Option<occt_topo::Shape> {
    let (_, edges, _) = thrivima_occurrences(roots);
    let eo = edges.get(ordinal)?;
    thrivima_nth_occurrence(roots, eo.ordinal).map(|(s, _)| s)
}

/// The `ordinal`-th vertex occurrence of the Thrivima walk.
pub fn thrivima_nth_vertex(roots: &[occt_topo::Shape], ordinal: usize) -> Option<occt_topo::Shape> {
    let (vertices, _, _) = thrivima_occurrences(roots);
    let vo = vertices.get(ordinal)?;
    thrivima_nth_occurrence(roots, vo.ordinal).map(|(s, _)| s)
}

/// The composed orientation sign (+1 Forward, -1 Reversed) of every face
/// occurrence, in the same order as [`thrivima_occurrences`]'s face list:
/// the orientation composition mirrors the occurrence walk (DFS + the
/// (TShape, world) dedup), composing parent × child orientations.
pub fn thrivima_face_orientation_signs(roots: &[occt_topo::Shape]) -> Vec<f64> {
    let mut out = Vec::new();
    let mut seen: std::collections::HashSet<(usize, [u64; 12])> = Default::default();
    fn walk(
        s: &occt_topo::Shape,
        parent: DAffine3,
        parent_orient: occt_topo::Orientation,
        seen: &mut std::collections::HashSet<(usize, [u64; 12])>,
        out: &mut Vec<f64>,
    ) {
        let world = compose(&parent, s);
        let key = (s.tshape_addr(), world_key(&world));
        if !seen.insert(key) {
            return;
        }
        let orient = parent_orient.compose(s.orientation());
        if s.shape_type() == occt_topo::ShapeEnum::Face {
            out.push(if orient == occt_topo::Orientation::Reversed {
                -1.0
            } else {
                1.0
            });
        }
        for c in shape_children(s) {
            walk(&c, world, orient, seen, out);
        }
    }
    for root in roots {
        walk(
            root,
            DAffine3::IDENTITY,
            occt_topo::Orientation::Forward,
            &mut seen,
            &mut out,
        );
    }
    out
}

/// The `ordinal`-th face occurrence of the Thrivima walk (the sub-shape
/// adoption walk's face form — mirrors [`thrivima_nth_edge`]).
pub fn thrivima_nth_face(roots: &[occt_topo::Shape], ordinal: usize) -> Option<occt_topo::Shape> {
    let (_, _, faces) = thrivima_occurrences(roots);
    let fo = faces.get(ordinal)?;
    thrivima_nth_occurrence(roots, fo.ordinal).map(|(s, _)| s)
}

/// The `ordinal`-th face occurrence as `(shape, composed world)` — the
/// face-space doors' read (the per-kind face ordinal: `Body::face_count`
/// space; the world is the walk-composed placement).
pub fn thrivima_nth_face_placed(
    roots: &[occt_topo::Shape],
    ordinal: usize,
) -> Option<(occt_topo::Shape, DAffine3)> {
    let (_, _, faces) = thrivima_occurrences(roots);
    let fo = faces.get(ordinal)?;
    thrivima_nth_occurrence(roots, fo.ordinal)
}

/// The `ordinal`-th WIRE of the Thrivima walk (the sub-shape adoption's
/// wire form): a DFS over the shape tree collecting wire shapes in walk
/// order, deduplicated per (tshape, world) like the occurrence walk.
pub fn thrivima_nth_wire(roots: &[occt_topo::Shape], ordinal: usize) -> Option<occt_topo::Shape> {
    thrivima_nth_kind(roots, ShapeEnum::Wire, ordinal)
}

/// The `ordinal`-th SHELL of the Thrivima walk (the sub-shape adoption's
/// shell form — the `Shells()` door's one-shell-per-solid answer).
pub fn thrivima_nth_shell(roots: &[occt_topo::Shape], ordinal: usize) -> Option<occt_topo::Shape> {
    thrivima_nth_kind(roots, ShapeEnum::Shell, ordinal)
}

/// The `ordinal`-th shape of `kind` in the walk order (the generic
/// collector behind the wire/shell forms).
pub fn thrivima_nth_kind(
    roots: &[occt_topo::Shape],
    kind: ShapeEnum,
    ordinal: usize,
) -> Option<occt_topo::Shape> {
    thrivima_nth_kind_placed(roots, kind, ordinal).map(|(s, _)| s)
}

/// The `ordinal`-th shape of `kind` in the walk with its composed world
/// placement (the sub-shape adoption's placed form).
pub fn thrivima_nth_kind_placed(
    roots: &[occt_topo::Shape],
    kind: ShapeEnum,
    ordinal: usize,
) -> Option<(occt_topo::Shape, DAffine3)> {
    fn collect(
        s: &occt_topo::Shape,
        world: glam::DAffine3,
        kind: ShapeEnum,
        seen: &mut std::collections::HashSet<(usize, [u64; 12])>,
        out: &mut Vec<(occt_topo::Shape, glam::DAffine3)>,
    ) {
        let world = compose(&world, s);
        let key = (s.tshape_addr(), world_key(&world));
        if !seen.insert(key) {
            return;
        }
        if s.shape_type() == kind {
            out.push((s.clone(), world));
        }
        for c in shape_children(s) {
            collect(&c, world, kind, seen, out);
        }
    }
    let mut seen = Default::default();
    let mut out = Vec::new();
    for root in roots {
        collect(root, glam::DAffine3::IDENTITY, kind, &mut seen, &mut out);
    }
    out.get(ordinal).cloned()
}

/// The Location carrying an affine placement (the moved-by form).
pub fn location_of_affine(world: DAffine3) -> occt_topo::Location {
    let m = world.matrix3;
    let mut trsf = occt_gp::Trsf::default();
    let _ = trsf.set_values(
        m.x_axis.x, m.y_axis.x, m.z_axis.x, world.translation.x,
        m.x_axis.y, m.y_axis.y, m.z_axis.y, world.translation.y,
        m.x_axis.z, m.y_axis.z, m.z_axis.z, world.translation.z,
    );
    occt_topo::Location::from_datum(&occt_topo::Datum3D::new(trsf))
}

/// The face occurrence's boundary curves sampled in WORLD space (one
/// entry per boundary edge, outer wire first — the Thrivima-side form of
/// the boundary sampling door; the analytic sampling reuses the neutral
/// CurveValue::point_at forms).
pub fn face_boundary_samples(
    face: &occt_topo::Shape,
    face_world: DAffine3,
    samples_hint: usize,
) -> Vec<Vec<glam::DVec3>> {
    let n = samples_hint.max(2);
    let mut out = Vec::new();
    let mut seen: std::collections::HashSet<usize> = Default::default();
    let fd = face.tshape().and_then(|t| t.face_data());
    let face_surface = fd.as_ref().and_then(|d| d.surface.clone());
    let surf_world = match &fd {
        Some(d) => face_world * trsf_affine(&d.location.transformation()),
        None => face_world,
    };
    for wire in shape_children(face) {
        if wire.shape_type() != occt_topo::ShapeEnum::Wire {
            continue;
        }
        let wire_world = compose(&face_world, &wire);
        for e in shape_children(&wire) {
            if e.shape_type() != occt_topo::ShapeEnum::Edge {
                continue;
            }
            if !seen.insert(e.tshape_addr()) {
                continue;
            }
            let Some((curve, range)) = edge_curve_local(&e) else {
                continue;
            };
            let world = compose(&wire_world, &e);
            let (a0, a1) = (range[0], range[1]);
            match curve {
                CurveValue::Line { origin, direction } => {
                    let mut pts = Vec::with_capacity(2);
                    pts.push(world.transform_point3(origin + direction * a0));
                    pts.push(world.transform_point3(origin + direction * a1));
                    out.push(pts);
                }
                _ => {
                    let mut pts = Vec::with_capacity(n + 1);
                    let mut ok = true;
                    for k in 0..=n {
                        let t = a0 + (a1 - a0) * k as f64 / n as f64;
                        match curve.point_at(t) {
                            Some(p) => pts.push(world.transform_point3(p)),
                            None => {
                                ok = false;
                                break;
                            }
                        }
                    }
                    if ok && pts.len() == n + 1 {
                        out.push(pts);
                    } else if let Some(local) =
                        sample_edge_by_pcurve(&e, face_surface.as_ref(), n)
                    {
                        // The 3D curve row is a non-evaluatable kind (e.g. a
                        // BSpline carrier): sample the edge's pcurve on the
                        // face surface instead.
                        let pts: Vec<glam::DVec3> = local
                            .into_iter()
                            .map(|p| surf_world.transform_point3(p))
                            .collect();
                        out.push(pts);
                    }
                }
            }
        }
    }
    out
}

/// The affine form of a Thrivima location transformation.
pub(crate) fn trsf_affine(t: &occt_gp::Trsf) -> DAffine3 {
    let mut cols = [[0.0f64; 3]; 3];
    for r in 1..=3i32 {
        for c in 1..=3i32 {
            cols[(c - 1) as usize][(r - 1) as usize] = t.value(r, c).unwrap_or(0.0);
        }
    }
    DAffine3::from_mat3_translation(
        glam::DMat3::from_cols_array_2d(&cols),
        DVec3::new(
            t.value(1, 4).unwrap_or(0.0),
            t.value(2, 4).unwrap_or(0.0),
            t.value(3, 4).unwrap_or(0.0),
        ),
    )
}

/// Sample one edge's boundary points through its pcurve on the face
/// surface (`n + 1` points in the face's local surface frame).
fn sample_edge_by_pcurve(
    e: &occt_topo::Shape,
    face_surface: Option<&std::sync::Arc<occt_geom::Surface>>,
    n: usize,
) -> Option<Vec<DVec3>> {
    let ed = e.tshape()?.edge_data()?;
    for rep in &ed.curves {
        let (g, pcurve, surface) = match rep {
            occt_topo::brep::CurveRepresentation::CurveOnSurface {
                g, pcurve, surface, ..
            } => (g, pcurve, surface),
            occt_topo::brep::CurveRepresentation::CurveOnClosedSurface {
                g, pcurve, surface, ..
            } => (g, pcurve, surface),
            _ => continue,
        };
        if let (Some(fs), Some(s)) = (face_surface, surface) {
            if !std::sync::Arc::ptr_eq(fs, s) {
                continue;
            }
        }
        let Some(surface) = surface.as_ref() else {
            continue;
        };
        let Ok(adaptor) = occt_geom::adaptor2d::Geom2dAdaptorCurve::new(pcurve) else {
            continue;
        };
        let mut pts = Vec::with_capacity(n + 1);
        let mut ok = true;
        for k in 0..=n {
            let t = g.first + (g.last - g.first) * (k as f64 / n as f64);
            let Ok(p2) = adaptor.d0(t) else {
                ok = false;
                break;
            };
            match occt_geom::GeomSurface::value(surface.as_ref(), p2.x(), p2.y()) {
                Ok(p3) => pts.push(DVec3::new(p3.x(), p3.y(), p3.z())),
                Err(_) => {
                    ok = false;
                    break;
                }
            }
        }
        if ok && pts.len() == n + 1 {
            return Some(pts);
        }
    }
    None
}

/// The neutral surface value in the shared geometry language's
/// [`geom_math::Surface3`] form (the analytic kinds carry exactly; the
/// free-form/unsupported kinds answer `None` — the sampling gap ledger).
pub fn surface3_from_value(value: &SurfaceValue) -> Option<crate::geom_math::Surface3> {
    use crate::geom_math::{CylindricalSurface, Plane, SphericalSurface, Surface3};
    match value {
        SurfaceValue::Plane {
            origin,
            normal,
            x_dir,
        } => {
            let x = x_dir.normalize_or_zero();
            Some(Surface3::Plane(Plane {
                origin: *origin,
                normal: normal.normalize_or_zero(),
                u_dir: x,
                v_dir: normal.normalize_or_zero().cross(x),
            }))
        }
        SurfaceValue::Cylinder {
            origin,
            axis,
            ref_dir,
            radius,
        } => Some(Surface3::Cylinder(CylindricalSurface {
            origin: *origin,
            axis: axis.normalize_or_zero(),
            radius: *radius,
            ref_dir: ref_dir.normalize_or_zero(),
            y_dir: None,
        })),
        SurfaceValue::Sphere { center, radius } => Some(Surface3::Sphere(SphericalSurface {
            center: *center,
            axis: glam::DVec3::Z,
            radius: *radius,
            ref_dir: glam::DVec3::X,
            y_dir: None,
        })),
        SurfaceValue::Torus {
            center,
            axis,
            ref_dir,
            major_radius,
            minor_radius,
        } => Some(Surface3::Torus(crate::geom_math::ToroidalSurface {
            center: *center,
            axis: axis.normalize_or_zero(),
            ref_dir: ref_dir.normalize_or_zero(),
            major_radius: *major_radius,
            minor_radius: *minor_radius,
            y_dir: None,
        })),
        SurfaceValue::Cone { .. } => None,
        SurfaceValue::Other => None,
    }
}

/// Every TShape address in the Thrivima walk (the passthrough gate's
/// identity set — the TShape+location dedupe collapsed to addresses).
pub fn walk_all_tshape_addrs(root: &occt_topo::Shape) -> std::collections::HashSet<u64> {
    let mut seen = std::collections::HashSet::new();
    fn walk(s: &occt_topo::Shape, seen: &mut std::collections::HashSet<u64>) {
        seen.insert(s.tshape_addr() as u64);
        for c in shape_children(s) {
            walk(&c, seen);
        }
    }
    walk(root, &mut seen);
    seen
}

/// The count of one kind in the Thrivima walk (the per-kind census).
pub fn thrivima_count_kind(roots: &[occt_topo::Shape], kind: crate::topology::TopoKind) -> usize {
    thrivima_occurrences_kind_count(roots, kind)
}

// ---------------------------------------------------------------------------
// The neutral profile → Thrivima wire construction (the profile features'
// Thrivima arm: the wire the face/prism/revol/pipe-shell engines sweep).
// ---------------------------------------------------------------------------

/// A closed polygon wire through `pts` (`close` adds the wrap segment) —
/// the pipe-shell profile/spine lowering (the `MakePolygon` form).
pub fn polygon_wire(pts: &[DVec3], close: bool) -> crate::Result<occt_topo::Wire> {
    if pts.len() < 2 {
        return Err(crate::GeometryError::Invalid(
            "a polygon wire needs at least two points".into(),
        ));
    }
    let gp: Vec<occt_gp::Pnt> = pts.iter().map(|p| occt_gp::Pnt::new(p.x, p.y, p.z)).collect();
    let mp = occt_brepbuilder::MakePolygon::from_points(&gp, close)
        .map_err(|e| crate::GeometryError::Failed(format!("polygon wire: {e}")))?;
    mp.wire()
        .map(|w| w.clone())
        .map_err(|e| crate::GeometryError::Failed(format!("polygon wire: {e}")))
}

/// The planar profile wire (line + circular-arc segments) in the Thrivima
/// form — the mirror of `profile_features::extrude_profile_solid`'s wire
/// conventions: a clockwise-authored arc carries its sense in the circle's
/// axis (normal + y_dir flip, the range re-increasing) and every closed
/// single-arc profile is one closed circular edge. Spline segments lower to
/// OCCT BSpline edges (the curve's control points, weights and knots are
/// carried over).
pub fn wire_from_profile(profile: &[crate::profile_features::ProfileSegment]) -> crate::Result<occt_topo::Wire> {
    wire_from_profile_impl(profile, true)
}

/// The open-chain wire form (no closed-profile segment-count gate): used by
/// `Body::wire_body` for loft/section wires and display chains.
pub fn wire_from_profile_open(profile: &[crate::profile_features::ProfileSegment]) -> crate::Result<occt_topo::Wire> {
    wire_from_profile_impl(profile, false)
}

fn wire_from_profile_impl(
    profile: &[crate::profile_features::ProfileSegment],
    require_closed_profile: bool,
) -> crate::Result<occt_topo::Wire> {
    use crate::profile_features::ProfileSegment;
    let n = profile.len();
    if n == 0 {
        return Err(crate::GeometryError::Invalid(
            "profile needs at least one segment".into(),
        ));
    }
    let closed_arc_profile = n == 1
        && matches!(profile[0], ProfileSegment::Arc { .. })
        && (profile[0].p1() - profile[0].p0()).length() <= 1e-7 * profile[0].p0().length().max(1.0);
    let closed_two_segment = n == 2
        && (profile[0].p1() - profile[1].p0()).length() <= 1e-4
        && (profile[1].p1() - profile[0].p0()).length() <= 1e-4;
    if require_closed_profile && n < 3 && !closed_arc_profile && !closed_two_segment {
        return Err(crate::GeometryError::Invalid(
            "profile needs >= 3 segments (or a closed arc / closed two-segment loop)".into(),
        ));
    }
    let mut edges: Vec<occt_topo::Edge> = Vec::with_capacity(n);
    for seg in profile {
        let edge = match seg {
            ProfileSegment::Line { p0, p1 } => {
                let mk = occt_brepbuilder::MakeEdge::from_points(
                    &occt_gp::Pnt::new(p0.x, p0.y, p0.z),
                    &occt_gp::Pnt::new(p1.x, p1.y, p1.z),
                )
                .map_err(|e| crate::GeometryError::Failed(format!("profile line edge: {e}")))?;
                mk.edge()
                    .map_err(|e| crate::GeometryError::Failed(format!("profile line edge: {e}")))?
                    .clone()
            }
            ProfileSegment::Arc {
                center,
                normal,
                x_dir,
                y_dir: _,
                radius,
                t0,
                t1,
                ..
            } => {
                // The clockwise-authored arc mirrors the OCCT arm's
                // normalization: flip the axis sense (normal + y_dir) and
                // negate the parameters so the range increases
                // (point'(t) = center + r(cos t * x - sin t * y)).
                let (normal, t0, t1) = if *t1 < *t0 {
                    (-*normal, -*t0, -*t1)
                } else {
                    (*normal, *t0, *t1)
                };
                let axes = occt_gp::Ax2::new(
                    occt_gp::Pnt::new(center.x, center.y, center.z),
                    occt_gp::Dir::new(normal.x, normal.y, normal.z)
                        .map_err(|e| crate::GeometryError::Failed(format!("profile arc axis: {e}")))?,
                    occt_gp::Dir::new(x_dir.x, x_dir.y, x_dir.z)
                        .map_err(|e| crate::GeometryError::Failed(format!("profile arc axis: {e}")))?,
                )
                .map_err(|e| crate::GeometryError::Failed(format!("profile arc axis: {e}")))?;
                let circ = occt_gp::Circ::new(axes, *radius)
                    .map_err(|e| crate::GeometryError::Failed(format!("profile arc circle: {e}")))?;
                let hc = occt_brepbuilder::MakeEdge::circle(&circ);
                let mk = occt_brepbuilder::MakeEdge::curve_params(&hc, t0, t1)
                    .map_err(|e| crate::GeometryError::Failed(format!("profile arc edge: {e}")))?;
                mk.edge()
                    .map_err(|e| crate::GeometryError::Failed(format!("profile arc edge: {e}")))?
                    .clone()
            }
            ProfileSegment::Spline { curve } => {
                let mut knots: Vec<f64> = Vec::new();
                let mut mults: Vec<i32> = Vec::new();
                for &k in &curve.knots {
                    if let (Some(last), Some(mult)) = (knots.last_mut(), mults.last_mut()) {
                        if (*last - k).abs() <= 1e-12 {
                            *mult += 1;
                            continue;
                        }
                    }
                    knots.push(k);
                    mults.push(1);
                }
                let weights = if curve.weights.len() == curve.control_points.len() {
                    curve.weights.clone()
                } else {
                    vec![1.0; curve.control_points.len()]
                };
                let bc = occt_geom::BSplineCurve::new_rational(
                    curve
                        .control_points
                        .iter()
                        .map(|p| occt_gp::Pnt::new(p.x, p.y, p.z))
                        .collect(),
                    weights,
                    knots,
                    mults,
                    curve.degree as i32,
                    curve.is_periodic,
                    true,
                )
                .map_err(|e| crate::GeometryError::Failed(format!("profile spline curve: {e}")))?;
                use crate::geom_math::CurveEval as _;
                let range = curve.default_domain();
                let q0 = curve.point_at(range[0]);
                let q1 = curve.point_at(range[1]);
                let hc: occt_geom::HCurve =
                    std::sync::Arc::new(occt_geom::Curve::BSpline(bc));
                let builder = occt_topo::Builder;
                let tol = 1.0e-7;
                let edge = builder.make_edge(Some(hc), tol);
                let v0 = builder.make_vertex(&occt_gp::Pnt::new(q0.x, q0.y, q0.z), tol);
                let v1 = builder.make_vertex(&occt_gp::Pnt::new(q1.x, q1.y, q1.z), tol);
                for (v, orient) in [
                    (&v0, occt_topo::Orientation::Forward),
                    (&v1, occt_topo::Orientation::Reversed),
                ] {
                    let ov = v.clone().oriented(orient);
                    builder
                        .add(edge.as_shape(), ov.as_shape())
                        .map_err(|e| crate::GeometryError::Failed(format!("profile spline edge: {e}")))?;
                }
                edge
            }
        };
        edges.push(edge);
    }
    if edges.len() == 1 {
        // The closed single-arc profile: the wire IS the closed edge.
        let mk = occt_brepbuilder::MakeWire::from_edges(&edges)
            .map_err(|e| crate::GeometryError::Failed(format!("profile wire: {e}")))?;
        return mk
            .wire()
            .map(|w| w.clone())
            .map_err(|e| crate::GeometryError::Failed(format!("profile wire: {e}")));
    }
    let mut mk = occt_brepbuilder::MakeWire::new();
    for e in &edges {
        mk.add_edge(e)
            .map_err(|e| crate::GeometryError::Failed(format!("profile wire: {e}")))?;
    }
    if !mk.is_done() {
        return Err(crate::GeometryError::Failed(
            "profile wire: the segments do not chain into a wire".into(),
        ));
    }
    mk.wire()
        .map(|w| w.clone())
        .map_err(|e| crate::GeometryError::Failed(format!("profile wire: {e}")))
}

fn thrivima_occurrences_kind_count(roots: &[occt_topo::Shape], kind: crate::topology::TopoKind) -> usize {
    let (vertices, edges, faces) = thrivima_occurrences(roots);
    match kind {
        crate::topology::TopoKind::Vertex => vertices.len(),
        crate::topology::TopoKind::Edge => edges.len(),
        crate::topology::TopoKind::Face => faces.len(),
        // Shells and solids need the walk kinds (not in the occurrence
        // table — the table covers V/E/F only). Walk each root.
        _ => roots
            .iter()
            .flat_map(walk_shape_kinds)
            .filter(|k| *k == kind)
            .count(),
    }
}



/// The face's UV classification against its boundary loops in the
/// surface's own parameter space (the OCCT `BRepTopAdaptor_FClass2d`
/// read): the edge pcurves on THIS face sampled into (u, v) segments,
/// an even-odd ray parity, an On-proximity gate, and the periodic-u
/// recadre. Cylinders only (the kernel arm's classifier scope).
pub fn face_classify_uv(
    fs: &occt_topo::Shape,
    uv: glam::DVec2,
) -> Option<crate::PointClass> {
    use occt_topo::brep::CurveRepresentation;
    let fd = fs.tshape()?.face_data()?;
    let face_surface = fd.surface.as_ref()?;
    // The kernel arm's classifier scope: cylinder faces only.
    match surface_value_from_occt(face_surface) {
        SurfaceValue::Cylinder { .. } => {}
        _ => return None,
    }
    let mut segs: Vec<[(f64, f64); 2]> = Vec::new();
    // The seam edge recurs in the boundary walk (once per adjacent wire
    // occurrence) — count each edge occurrence ONCE (the same dedup the
    // boundary sampler applies).
    let mut seen: std::collections::HashSet<usize> = Default::default();
    let n = 24usize;
    for wire in shape_children(fs) {
        if wire.shape_type() != occt_topo::ShapeEnum::Wire {
            continue;
        }
        for e in shape_children(&wire) {
            if e.shape_type() != occt_topo::ShapeEnum::Edge {
                continue;
            }
            if !seen.insert(e.tshape_addr()) {
                continue;
            }
            let Some(ed) = e.tshape().and_then(|t| t.edge_data()) else {
                continue;
            };
            for rep in &ed.curves {
                match rep {
                    CurveRepresentation::CurveOnSurface {
                        g, pcurve, surface, ..
                    } => {
                        if !surface
                            .as_ref()
                            .is_some_and(|s| std::sync::Arc::ptr_eq(s, face_surface))
                        {
                            continue;
                        }
                        sample_pcurve_2d(pcurve, g.first, g.last, n, &mut segs);
                    }
                    CurveRepresentation::CurveOnClosedSurface {
                        g,
                        pcurve,
                        pcurve2,
                        surface,
                        ..
                    } => {
                        if !surface
                            .as_ref()
                            .is_some_and(|s| std::sync::Arc::ptr_eq(s, face_surface))
                        {
                            continue;
                        }
                        sample_pcurve_2d(pcurve, g.first, g.last, n, &mut segs);
                        sample_pcurve_2d(pcurve2, g.first, g.last, n, &mut segs);
                    }
                    _ => {}
                }
            }
        }
    }
    if segs.is_empty() {
        return None;
    }
    // The u-range of the face's boundary (the periodic recadre: shift the
    // query u by whole turns into the loop's parameter window).
    let mut u_min = f64::INFINITY;
    let mut u_max = f64::NEG_INFINITY;
    for seg in &segs {
        for p in seg {
            u_min = u_min.min(p.0);
            u_max = u_max.max(p.0);
        }
    }
    let tau = std::f64::consts::TAU;
    let mut q = uv;
    while q.x < u_min - 1.0e-9 && q.x + tau <= u_max + 1.0e-9 {
        q.x += tau;
    }
    while q.x > u_max + 1.0e-9 && q.x - tau >= u_min - 1.0e-9 {
        q.x -= tau;
    }
    let eps = (fd.tolerance * 10.0).max(1.0e-7);
    let mut crossings = 0usize;
    for seg in &segs {
        let a = glam::DVec2::from(seg[0]);
        let b = glam::DVec2::from(seg[1]);
        let ab = b - a;
        let len2 = ab.length_squared();
        let t = if len2 > 0.0 {
            ((q - a).dot(ab) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let d = (q - (a + ab * t)).length();
        if d <= eps {
            return Some(crate::PointClass::On);
        }
        if (seg[0].1 > q.y) != (seg[1].1 > q.y) {
            let x_int =
                seg[0].0 + (q.y - seg[0].1) * (seg[1].0 - seg[0].0) / (seg[1].1 - seg[0].1);
            if x_int > q.x {
                crossings += 1;
            }
        }
    }
    Some(if crossings % 2 == 1 {
        crate::PointClass::In
    } else {
        crate::PointClass::Out
    })
}

/// The trimmed pcurve of one edge on a face (the `Modification::new_curve2d`
/// answer shared by the affine and offset lanes).
pub fn trimmed_curve2d_on_face(
    e: &occt_topo::Edge,
    f: &occt_topo::Face,
) -> occt_brepbuilder2::Result<Option<(Option<occt_geom::geom2d::HCurve2d>, f64)>> {
    let tol = occt_topo::brep::tool::tolerance_edge(e);
    let (base, fp, lp, _) = occt_topo::brep::tool::curve_on_surface(e, f);
    let Some(base) = base else { return Ok(None) };
    let trimmed: occt_geom::geom2d::HCurve2d = std::sync::Arc::new(
        occt_geom::geom2d::Curve2d::Trimmed(occt_geom::geom2d::TrimmedCurve2d::new(
            base, fp, lp, true, true,
        )?),
    );
    Ok(Some((Some(trimmed), tol)))
}

/// Sample a 2D pcurve over `[first, last]` into parameter-space segments.
fn sample_pcurve_2d(
    pcurve: &std::sync::Arc<occt_geom::geom2d::Curve2d>,
    first: f64,
    last: f64,
    n: usize,
    segs: &mut Vec<[(f64, f64); 2]>,
) {
    let Ok(adaptor) = occt_geom::adaptor2d::Geom2dAdaptorCurve::new(pcurve) else {
        return;
    };
    let mut prev: Option<(f64, f64)> = None;
    for k in 0..=n {
        let t = first + (last - first) * (k as f64 / n as f64);
        let Ok(p) = adaptor.d0(t) else { continue };
        let cur = (p.x(), p.y());
        if let Some(pr) = prev {
            if (cur.0 - pr.0).abs() > 1.0e-14 || (cur.1 - pr.1).abs() > 1.0e-14 {
                segs.push([pr, cur]);
            }
        }
        prev = Some(cur);
    }
}
